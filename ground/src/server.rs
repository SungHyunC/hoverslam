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
//!
//! Commanding endpoints (`/ws`, `POST /api/command`) check the `Origin`
//! header: a browser page may only connect if it was served by this station
//! (Origin host equals the Host header) or its origin was allowed explicitly
//! (`--allow-origin`). Otherwise any web page the operator has open could
//! send commands to `ws://localhost:47280/ws` (cross-site WebSocket
//! hijacking). Requests without an Origin (the CLI, curl) are not browser
//! page requests and are allowed.

use std::net::SocketAddr;
use std::path::{Path, PathBuf};
use std::sync::Arc;

use axum::extract::ws::{Message as WsMessage, WebSocket, WebSocketUpgrade};
use axum::extract::State;
use axum::http::{header, HeaderMap, StatusCode};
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

/// Shared state of the HTTP handlers.
#[derive(Debug, Clone)]
struct AppState {
    handle: StationHandle,
    allowed_origins: Arc<[String]>,
}

/// Whether a request may command the vehicle, judged by its `Origin`.
///
/// Allowed: no Origin (not a browser page), an Origin whose `host[:port]`
/// equals the `Host` header (the dashboard served by this station), or an
/// Origin listed in `allowed` (for example the Vite dev server).
pub fn origin_allowed(headers: &HeaderMap, allowed: &[String]) -> bool {
    let Some(origin) = headers.get(header::ORIGIN) else {
        return true;
    };
    let Ok(origin) = origin.to_str() else {
        return false;
    };
    let origin = origin.trim_end_matches('/');
    if allowed
        .iter()
        .any(|a| a.trim_end_matches('/').eq_ignore_ascii_case(origin))
    {
        return true;
    }
    let authority = origin
        .strip_prefix("http://")
        .or_else(|| origin.strip_prefix("https://"));
    let host = headers.get(header::HOST).and_then(|h| h.to_str().ok());
    matches!((authority, host), (Some(a), Some(h)) if a.eq_ignore_ascii_case(h))
}

/// Builds the router. `web_dir` is the built dashboard (`ground/web/dist`);
/// `allowed_origins` are extra browser origins that may send commands
/// (exact `scheme://host[:port]`).
pub fn router(handle: StationHandle, web_dir: Option<&Path>, allowed_origins: &[String]) -> Router {
    let state = AppState {
        handle,
        allowed_origins: allowed_origins.into(),
    };
    let api = Router::new()
        .route("/ws", get(ws_handler))
        .route("/api/status", get(status))
        .route("/api/command", post(command))
        .with_state(state);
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

async fn status(State(st): State<AppState>) -> Response {
    let h = &st.handle;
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

async fn command(
    State(st): State<AppState>,
    headers: HeaderMap,
    Json(req): Json<CommandRequest>,
) -> Response {
    if !origin_allowed(&headers, &st.allowed_origins) {
        return forbidden(&headers);
    }
    match st.handle.command(req, true).await {
        Ok(record) => Json(record).into_response(),
        Err(e) => {
            let code = match e {
                CommandError::BadArgument(_) => StatusCode::BAD_REQUEST,
                CommandError::NoTelemetry
                | CommandError::UplinkDisabled
                | CommandError::Busy(_) => StatusCode::CONFLICT,
            };
            (code, Json(e)).into_response()
        }
    }
}

fn forbidden(headers: &HeaderMap) -> Response {
    tracing::warn!(
        "refused request from origin {:?} (use --allow-origin to permit it)",
        headers.get(header::ORIGIN)
    );
    (StatusCode::FORBIDDEN, "origin not allowed").into_response()
}

async fn ws_handler(
    ws: WebSocketUpgrade,
    headers: HeaderMap,
    State(st): State<AppState>,
) -> Response {
    if !origin_allowed(&headers, &st.allowed_origins) {
        return forbidden(&headers);
    }
    let h = st.handle;
    ws.on_upgrade(move |socket| client(socket, h))
}

async fn send_text(socket: &mut WebSocket, text: &str) -> bool {
    socket
        .send(WsMessage::Text(text.to_owned().into()))
        .await
        .is_ok()
}

/// Every command record and the latest stats, as sent on connect. A client
/// that lagged gets them again: telemetry it missed is only a gap in the
/// plots, but a missed final `command` record would leave a command shown as
/// PENDING for good.
fn command_snapshot(h: &StationHandle) -> Vec<Arc<str>> {
    let Ok(s) = h.shared.lock() else {
        return Vec::new();
    };
    let mut v: Vec<Arc<str>> = s.stats.iter().cloned().collect();
    v.extend(s.commands.iter().filter_map(|c| {
        serde_json::to_string(&Outbound::Command(c))
            .ok()
            .map(Arc::from)
    }));
    v
}

async fn client(mut socket: WebSocket, h: StationHandle) {
    // Subscribe before taking the snapshot so nothing falls in between. The
    // client therefore sees some messages twice (in the snapshot and live);
    // the dashboard expects that and drops states, events and pending
    // command records it already has.
    let mut rx = h.output.subscribe();
    let snapshot: Vec<Arc<str>> = {
        let Ok(s) = h.shared.lock() else { return };
        let mut v: Vec<Arc<str>> = s.hello.iter().cloned().collect();
        v.extend(s.backlog.iter().map(|(_, j)| j.clone()));
        v
    };
    for m in snapshot.into_iter().chain(command_snapshot(&h)) {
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
                    tracing::warn!(
                        "dashboard client lagged, skipped {n} messages; resending command state"
                    );
                    for m in command_snapshot(&h) {
                        if !send_text(&mut socket, &m).await {
                            return;
                        }
                    }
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

#[cfg(test)]
mod tests {
    use super::*;

    fn headers(origin: Option<&str>, host: &str) -> HeaderMap {
        let mut h = HeaderMap::new();
        h.insert(header::HOST, host.parse().unwrap());
        if let Some(o) = origin {
            h.insert(header::ORIGIN, o.parse().unwrap());
        }
        h
    }

    #[test]
    fn same_origin_and_non_browser_are_allowed() {
        assert!(origin_allowed(&headers(None, "127.0.0.1:47280"), &[]));
        assert!(origin_allowed(
            &headers(Some("http://localhost:47280"), "localhost:47280"),
            &[]
        ));
        assert!(origin_allowed(
            &headers(Some("http://LOCALHOST:47280"), "localhost:47280"),
            &[]
        ));
    }

    #[test]
    fn cross_site_is_refused() {
        let h = |o| headers(Some(o), "localhost:47280");
        assert!(!origin_allowed(&h("http://evil.example"), &[]));
        assert!(!origin_allowed(&h("http://localhost:5173"), &[]));
        assert!(!origin_allowed(
            &h("http://localhost:47280.evil.example"),
            &[]
        ));
        assert!(!origin_allowed(&h("null"), &[]));
        assert!(!origin_allowed(&h("file://"), &[]));
    }

    #[test]
    fn explicit_allow_list() {
        let allow = vec!["http://localhost:5173/".to_owned()];
        let h = headers(Some("http://localhost:5173"), "localhost:47280");
        assert!(origin_allowed(&h, &allow));
        let h = headers(Some("http://localhost:5174"), "localhost:47280");
        assert!(!origin_allowed(&h, &allow));
    }
}
