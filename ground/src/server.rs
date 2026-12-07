//! Dashboard server: static files, a WebSocket stream of JSON updates and a
//! small HTTP API (`GET /api/status`, `POST /api/command`).
//!
//! WebSocket protocol (all messages JSON objects with a `type` field):
//!
//! * server -> client: `hello`, `state`, `event`, `truth`, `uplink`, `link`
//!   (AOS/LOS), `stats` (4 Hz), `command` (command record changed),
//!   `command_error` (a command from this client was refused);
//! * client -> server: `{"type":"command","opcode":"LAUNCH",
//!   "target_altitude_m":20,"hover_duration_s":10}`.
//!
//! On connect the server sends `hello`, the telemetry backlog (last
//! [`crate::station::BACKLOG_SECONDS`]), the latest stats and every command
//! record, then live updates.

use std::net::SocketAddr;
use std::path::{Path, PathBuf};
use std::sync::Arc;

use axum::extract::ws::{Message as WsMessage, WebSocket, WebSocketUpgrade};
use axum::extract::State;
use axum::http::StatusCode;
use axum::response::{Html, IntoResponse, Response};
use axum::routing::{get, post};
use axum::{Json, Router};
use serde::{Deserialize, Serialize};
use tokio::sync::broadcast::error::RecvError;
use tower_http::services::{ServeDir, ServeFile};

use crate::command::{CommandError, CommandRequest};
use crate::station::{Outbound, StationHandle};

/// Client -> server WebSocket messages.
#[derive(Debug, Deserialize)]
#[serde(tag = "type", rename_all = "snake_case")]
enum ClientMessage {
    Command(CommandRequest),
}

#[derive(Debug, Serialize)]
struct CommandErrorMessage<'a> {
    #[serde(rename = "type")]
    kind: &'static str,
    opcode: &'a str,
    #[serde(flatten)]
    error: &'a CommandError,
    message: String,
}

/// Builds the router. `web_dir` is the built dashboard (`ground/web/dist`).
pub fn router(handle: StationHandle, web_dir: Option<&Path>) -> Router {
    let api = Router::new()
        .route("/ws", get(ws_handler))
        .route("/api/status", get(status))
        .route("/api/command", post(command))
        .with_state(handle);
    match web_dir.filter(|d| d.join("index.html").is_file()) {
        Some(dir) => {
            let index = dir.join("index.html");
            api.fallback_service(ServeDir::new(dir).fallback(ServeFile::new(index)))
        }
        None => api.fallback(no_dashboard),
    }
}

/// Serves the router on `addr` until the future is dropped.
pub async fn serve(listener: tokio::net::TcpListener, app: Router) -> std::io::Result<()> {
    axum::serve(listener, app).await
}

/// Binds the dashboard listener.
pub async fn bind(addr: SocketAddr) -> std::io::Result<tokio::net::TcpListener> {
    tokio::net::TcpListener::bind(addr).await
}

/// Default location of the built dashboard, relative to the crate.
pub fn default_web_dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
        .join("web")
        .join("dist")
}

async fn no_dashboard() -> Html<&'static str> {
    Html(
        "<!doctype html><title>hs-ground</title><h1>hs-ground</h1>\
         <p>The dashboard is not built. Run <code>npm ci &amp;&amp; npm run build</code> in \
         <code>ground/web</code>, or pass <code>--web-dir</code>. \
         The WebSocket is at <code>/ws</code>, status at \
         <a href=\"/api/status\">/api/status</a>.</p>",
    )
}

async fn status(State(h): State<StationHandle>) -> Response {
    let body = {
        let Ok(s) = h.shared.lock() else {
            return StatusCode::INTERNAL_SERVER_ERROR.into_response();
        };
        let parse = |v: &Option<Arc<str>>| {
            v.as_deref()
                .and_then(|j| serde_json::from_str::<serde_json::Value>(j).ok())
        };
        serde_json::json!({
            "hello": parse(&s.hello),
            "stats": parse(&s.stats),
            "commands": s.commands,
        })
    };
    Json(body).into_response()
}

async fn command(State(h): State<StationHandle>, Json(req): Json<CommandRequest>) -> Response {
    match h.command(req, true).await {
        Ok(record) => Json(record).into_response(),
        Err(e) => {
            let code = match e {
                CommandError::BadArgument(_) => StatusCode::BAD_REQUEST,
                CommandError::NoTelemetry | CommandError::UplinkDisabled => StatusCode::CONFLICT,
            };
            (code, Json(e)).into_response()
        }
    }
}

async fn ws_handler(ws: WebSocketUpgrade, State(h): State<StationHandle>) -> Response {
    ws.on_upgrade(move |socket| client(socket, h))
}

async fn send_text(socket: &mut WebSocket, text: &str) -> bool {
    socket
        .send(WsMessage::Text(text.to_owned().into()))
        .await
        .is_ok()
}

async fn client(mut socket: WebSocket, h: StationHandle) {
    // Subscribe before taking the snapshot so nothing falls in between.
    let mut rx = h.output.subscribe();
    let snapshot: Vec<Arc<str>> = {
        let Ok(s) = h.shared.lock() else { return };
        let mut v: Vec<Arc<str>> = s.hello.iter().cloned().collect();
        v.extend(s.backlog.iter().map(|(_, j)| j.clone()));
        v.extend(s.stats.iter().cloned());
        v.extend(s.commands.iter().filter_map(|c| {
            serde_json::to_string(&Outbound::Command(c))
                .ok()
                .map(Arc::from)
        }));
        v
    };
    for m in snapshot {
        if !send_text(&mut socket, &m).await {
            return;
        }
    }
    loop {
        tokio::select! {
            msg = rx.recv() => match msg {
                Ok(json) => {
                    if !send_text(&mut socket, &json).await {
                        return;
                    }
                }
                Err(RecvError::Lagged(n)) => {
                    tracing::warn!("dashboard client lagged, skipped {n} messages");
                }
                Err(RecvError::Closed) => return,
            },
            incoming = socket.recv() => match incoming {
                Some(Ok(WsMessage::Text(t))) => {
                    let reply = handle_client_message(&h, t.as_str()).await;
                    if let Some(r) = reply {
                        if !send_text(&mut socket, &r).await {
                            return;
                        }
                    }
                }
                Some(Ok(WsMessage::Close(_))) | None | Some(Err(_)) => return,
                Some(Ok(_)) => {}
            },
        }
    }
}

async fn handle_client_message(h: &StationHandle, text: &str) -> Option<String> {
    let msg: ClientMessage = match serde_json::from_str(text) {
        Ok(m) => m,
        Err(e) => {
            let err = CommandError::BadArgument(e.to_string());
            return serde_json::to_string(&CommandErrorMessage {
                kind: "command_error",
                opcode: "?",
                message: err.to_string(),
                error: &err,
            })
            .ok();
        }
    };
    match msg {
        ClientMessage::Command(req) => match h.command(req, false).await {
            // Tell this client which cmd_seq its command got; every client
            // then sees its progress as `command` messages.
            Ok(record) => {
                let mut v = serde_json::to_value(&record).ok()?;
                v.as_object_mut()?
                    .insert("type".into(), "command_sent".into());
                Some(v.to_string())
            }
            Err(e) => serde_json::to_string(&CommandErrorMessage {
                kind: "command_error",
                opcode: req.opcode.name(),
                message: e.to_string(),
                error: &e,
            })
            .ok(),
        },
    }
}
