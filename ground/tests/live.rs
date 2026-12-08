//! End to end over UDP loopback: fake vehicle <-> station core <-> dashboard
//! WebSocket. Covers ack, nack, retry after dropped uplinks and timeout.

use std::net::SocketAddr;
use std::sync::Arc;
use std::time::Duration;

use futures_util::{SinkExt, StreamExt};
use hs_ground::command::{CommandRequest, CommandStatus, RetryPolicy};
use hs_ground::fake::{self, FakeVehicle, Impairments};
use hs_ground::server;
use hs_ground::station::{self, CoreConfig, StationHandle, StationMode};
use hs_ground::telemetry::Source;
use hs_msgs::CommandOpcode;
use serde_json::Value;
use tokio::net::UdpSocket;
use tokio_tungstenite::tungstenite::Message;

struct Setup {
    handle: StationHandle,
    http: SocketAddr,
}

async fn setup(drop_commands: u32, policy: RetryPolicy) -> Setup {
    setup_with(
        Impairments {
            drop_commands,
            ..Default::default()
        },
        policy,
    )
    .await
}

async fn setup_with(imp: Impairments, policy: RetryPolicy) -> Setup {
    let telemetry = Arc::new(UdpSocket::bind("127.0.0.1:0").await.unwrap());
    let fake_sock = UdpSocket::bind("127.0.0.1:0").await.unwrap();
    let fake_addr = fake_sock.local_addr().unwrap();
    let telemetry_addr = telemetry.local_addr().unwrap();
    let uplink = Arc::new(UdpSocket::bind("127.0.0.1:0").await.unwrap());

    let mut cfg = CoreConfig::new(StationMode::Live);
    cfg.uplink = Some((uplink, fake_addr));
    cfg.policy = policy;
    let (handle, _core) = station::spawn_core(cfg);
    station::spawn_receiver(telemetry, Source::Telemetry, handle.clone());
    station::spawn_ticker(handle.clone());
    tokio::spawn(fake::run(
        fake_sock,
        telemetry_addr,
        FakeVehicle::new(1, Vec::new()),
        imp,
        Some(Duration::from_secs(30)),
    ));
    let listener = server::bind("127.0.0.1:0".parse().unwrap()).await.unwrap();
    let http = listener.local_addr().unwrap();
    tokio::spawn(server::serve(
        listener,
        server::router(
            handle.clone(),
            None,
            server::Access::new(None, &["http://allowed.example:5173".to_owned()], &[]),
        ),
    ));
    Setup { handle, http }
}

/// Waits until the vehicle is out of BOOT (IDLE) and telemetry flows.
async fn wait_idle(h: &StationHandle) {
    let mut rx = h.output.subscribe();
    let deadline = tokio::time::Instant::now() + Duration::from_secs(5);
    loop {
        let m = tokio::time::timeout_at(deadline, rx.recv())
            .await
            .expect("no IDLE telemetry within 5 s")
            .unwrap();
        if m.contains(r#""type":"state""#) && m.contains(r#""mode":"IDLE""#) {
            return;
        }
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn ack_nack_and_launch() {
    let s = setup(0, RetryPolicy::default()).await;
    wait_idle(&s.handle).await;

    let r = s
        .handle
        .command(CommandRequest::simple(CommandOpcode::Disarm), true)
        .await
        .unwrap();
    assert_eq!(r.status, CommandStatus::Nacked);
    assert_eq!(r.nack_reason.as_deref(), Some("INVALID_IN_MODE"));
    assert_eq!(r.cmd_seq, 1, "session starts at last_cmd_seq + 1");

    let r = s
        .handle
        .command(CommandRequest::simple(CommandOpcode::Arm), true)
        .await
        .unwrap();
    assert_eq!(
        (r.status, r.cmd_seq, r.transmissions),
        (CommandStatus::Acked, 2, 1)
    );
    assert!(r.latency_ms.unwrap() < 200.0, "{r:?}");

    let r = s
        .handle
        .command(CommandRequest::launch(20.0, 10.0), true)
        .await
        .unwrap();
    assert_eq!(r.status, CommandStatus::Acked);

    // Refused locally, never sent.
    let e = s
        .handle
        .command(CommandRequest::launch(99.0, 10.0), true)
        .await
        .unwrap_err();
    assert!(matches!(
        e,
        hs_ground::command::CommandError::BadArgument(_)
    ));

    // Telemetry shows the climb.
    let mut rx = s.handle.output.subscribe();
    let deadline = tokio::time::Instant::now() + Duration::from_secs(10);
    loop {
        let m = tokio::time::timeout_at(deadline, rx.recv())
            .await
            .unwrap()
            .unwrap();
        if m.contains(r#""type":"state""#) {
            let v: Value = serde_json::from_str(&m).unwrap();
            let alt = v["altitude_m"].as_f64().unwrap();
            let com_z = v["position_m"][2].as_f64().unwrap();
            // Base altitude, ICD section 1: CoM height minus 3 m (near upright).
            assert!((com_z - alt - 3.0).abs() < 0.01, "alt {alt} com {com_z}");
            if alt > 3.0 {
                assert_eq!(v["mode"], "ASCENT");
                break;
            }
        }
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn retry_recovers_dropped_uplink() {
    let policy = RetryPolicy {
        ack_timeout: Duration::from_millis(150),
        max_retransmissions: 3,
    };
    let s = setup(2, policy).await;
    wait_idle(&s.handle).await;
    let r = s
        .handle
        .command(CommandRequest::simple(CommandOpcode::Arm), true)
        .await
        .unwrap();
    assert_eq!(r.status, CommandStatus::Acked);
    assert_eq!(r.transmissions, 3, "two dropped, third acked");
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn timeout_after_all_retries() {
    let policy = RetryPolicy {
        ack_timeout: Duration::from_millis(100),
        max_retransmissions: 3,
    };
    let s = setup(100, policy).await;
    wait_idle(&s.handle).await;
    let r = s
        .handle
        .command(CommandRequest::simple(CommandOpcode::Noop), true)
        .await
        .unwrap();
    assert_eq!(r.status, CommandStatus::TimedOut);
    assert_eq!(r.transmissions, 4);
    assert!(!r.confirmed_by_telemetry);
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn dashboard_websocket_commands() {
    let s = setup(0, RetryPolicy::default()).await;
    wait_idle(&s.handle).await;
    let (mut ws, _) = tokio_tungstenite::connect_async(format!("ws://{}/ws", s.http))
        .await
        .unwrap();
    ws.send(Message::text(r#"{"type":"command","opcode":"ARM"}"#))
        .await
        .unwrap();
    let mut saw = (false, false, false, false); // hello, state, sent, acked
    let deadline = tokio::time::Instant::now() + Duration::from_secs(5);
    while !(saw.0 && saw.1 && saw.2 && saw.3) {
        let f = tokio::time::timeout_at(deadline, ws.next())
            .await
            .expect("timed out")
            .unwrap()
            .unwrap();
        let Message::Text(t) = f else { continue };
        let v: Value = serde_json::from_str(t.as_str()).unwrap();
        match v["type"].as_str().unwrap() {
            "hello" => {
                assert_eq!(v["mode"], "live");
                saw.0 = true;
            }
            "state" => saw.1 = true,
            "command_sent" => {
                assert_eq!(v["opcode"], "ARM");
                saw.2 = true;
            }
            "command" if v["status"] == "ACKED" => saw.3 = true,
            _ => {}
        }
    }
    // A refused command comes back as command_error to this client.
    ws.send(Message::text(
        r#"{"type":"command","opcode":"LAUNCH","target_altitude_m":0}"#,
    ))
    .await
    .unwrap();
    loop {
        let f = tokio::time::timeout_at(deadline, ws.next())
            .await
            .unwrap()
            .unwrap()
            .unwrap();
        let Message::Text(t) = f else { continue };
        let v: Value = serde_json::from_str(t.as_str()).unwrap();
        if v["type"] == "command_error" {
            assert_eq!(v["error"], "BAD_ARGUMENT");
            break;
        }
    }
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn monitor_mode_refuses_uplink() {
    let (handle, _core) = station::spawn_core(CoreConfig::new(StationMode::Replay));
    let e = handle
        .command(CommandRequest::simple(CommandOpcode::Arm), true)
        .await
        .unwrap_err();
    assert_eq!(e, hs_ground::command::CommandError::UplinkDisabled);
}

/// fsw executes ARM but the ack is lost on the downlink: the retransmission
/// is re-acked (same cmd_seq is fsw's last processed), so ground reports
/// ACKED after two transmissions and the command ran once.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn lost_ack_is_recovered_by_retransmission() {
    let policy = RetryPolicy {
        ack_timeout: Duration::from_millis(150),
        max_retransmissions: 3,
    };
    let s = setup_with(
        Impairments {
            drop_acks: 1,
            ..Default::default()
        },
        policy,
    )
    .await;
    wait_idle(&s.handle).await;
    let arm = tokio::spawn({
        let h = s.handle.clone();
        async move {
            h.command(CommandRequest::simple(CommandOpcode::Arm), true)
                .await
        }
    });
    // While ARM is outstanding, another command is refused, not queued
    // behind it on the link.
    tokio::time::sleep(Duration::from_millis(30)).await;
    let busy = s
        .handle
        .command(CommandRequest::launch(20.0, 10.0), true)
        .await
        .unwrap_err();
    assert!(
        matches!(busy, hs_ground::command::CommandError::Busy(_)),
        "{busy:?}"
    );
    let r = arm.await.unwrap().unwrap();
    assert_eq!(
        (r.status, r.transmissions),
        (CommandStatus::Acked, 2),
        "{r:?}"
    );
    // Executed exactly once: LAUNCH from ARMED is accepted now.
    let r = s
        .handle
        .command(CommandRequest::launch(20.0, 10.0), true)
        .await
        .unwrap();
    assert_eq!(r.status, CommandStatus::Acked);
}

/// ABORT pre-empts an outstanding command; the pre-empted one is reported
/// SUPERSEDED (or its late answer), never STALE_SEQUENCE.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn abort_preempts_outstanding_command() {
    // End to end: ABORT is accepted while another command may still be
    // outstanding (the deterministic pre-emption case is unit tested in
    // command.rs, abort_preempts_outstanding_command).
    let policy = RetryPolicy {
        ack_timeout: Duration::from_millis(400),
        max_retransmissions: 3,
    };
    let s = setup(0, policy).await;
    wait_idle(&s.handle).await;
    s.handle
        .command(CommandRequest::simple(CommandOpcode::Arm), true)
        .await
        .unwrap();
    let launch = s
        .handle
        .command(CommandRequest::launch(20.0, 10.0), true)
        .await
        .unwrap();
    assert_eq!(launch.status, CommandStatus::Acked);
    // NOOP is outstanding for at most one fsw cycle; send ABORT right after
    // it without waiting.
    let noop = s
        .handle
        .command(CommandRequest::simple(CommandOpcode::Noop), false)
        .await
        .unwrap();
    let abort = s
        .handle
        .command(CommandRequest::simple(CommandOpcode::Abort), true)
        .await
        .unwrap();
    assert_eq!(abort.cmd_seq, noop.cmd_seq + 1);
    assert_eq!(abort.status, CommandStatus::Acked, "{abort:?}");
    let records = s.handle.shared.lock().unwrap().commands.clone();
    let n = records.iter().find(|r| r.cmd_seq == noop.cmd_seq).unwrap();
    assert!(
        matches!(n.status, CommandStatus::Superseded | CommandStatus::Acked),
        "{n:?}"
    );
}

async fn ws_connect(http: SocketAddr, origin: Option<&str>) -> Result<(), u16> {
    use tokio_tungstenite::tungstenite::client::IntoClientRequest;
    let mut req = format!("ws://{http}/ws").into_client_request().unwrap();
    if let Some(o) = origin {
        req.headers_mut().insert("Origin", o.parse().unwrap());
    }
    match tokio_tungstenite::connect_async(req).await {
        Ok(_) => Ok(()),
        Err(tokio_tungstenite::tungstenite::Error::Http(resp)) => Err(resp.status().as_u16()),
        Err(e) => panic!("{e}"),
    }
}

/// Cross-site WebSocket hijacking: a page from another origin must not get
/// a command channel to the vehicle.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn websocket_checks_origin() {
    let s = setup(0, RetryPolicy::default()).await;
    let own = format!("http://{}", s.http);
    assert_eq!(
        ws_connect(s.http, Some("http://evil.example")).await,
        Err(403)
    );
    assert_eq!(
        ws_connect(s.http, Some("http://localhost:5173")).await,
        Err(403)
    );
    assert_eq!(ws_connect(s.http, Some(&own)).await, Ok(()), "same origin");
    assert_eq!(
        ws_connect(s.http, Some("http://allowed.example:5173")).await,
        Ok(()),
        "--allow-origin"
    );
    assert_eq!(ws_connect(s.http, None).await, Ok(()), "CLI, no Origin");
}

/// Shutdown finalizes the recording while other input senders (receivers,
/// server) are still alive, as on Ctrl-C.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn shutdown_flushes_recording() {
    use hs_ground::recording::{RecordReader, RecordWriter};
    let path = std::env::temp_dir().join(format!(
        "hs-ground-shutdown-{}-{}.hsrec",
        std::process::id(),
        std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .unwrap()
            .as_nanos()
    ));
    let mut cfg = CoreConfig::new(StationMode::Monitor);
    cfg.recorder = Some(RecordWriter::create(&path).unwrap());
    let (handle, core) = station::spawn_core(cfg);
    let extra_sender = handle.clone(); // like a receiver task still running
    for i in 0..50u16 {
        let bytes = hs_msgs::TelemetryState::default()
            .encode(&hs_msgs::PacketMeta {
                seq_count: i,
                ..Default::default()
            })
            .to_vec();
        handle
            .input
            .send(station::Input::Datagram {
                source: Source::Telemetry,
                rx: Duration::from_millis(u64::from(i) * 20),
                bytes,
            })
            .await
            .unwrap();
    }
    // Nothing forces a flush yet (BufWriter, no 1 s tick). The timeouts only
    // catch a hang: finish() ends with fsync, which can take seconds while the
    // rest of the test suite builds and writes in parallel, so a tight bound
    // here made the test flaky without testing anything.
    const HANG: Duration = Duration::from_secs(60);
    tokio::time::timeout(HANG, handle.shutdown())
        .await
        .expect("shutdown acknowledged");
    tokio::time::timeout(HANG, core)
        .await
        .expect("core stopped although senders are alive")
        .unwrap();
    let records = RecordReader::open(&path).unwrap().read_all().unwrap();
    assert_eq!(records.len(), 50);
    drop(extra_sender);
    std::fs::remove_file(&path).ok();
}

/// One raw HTTP/1.1 request; returns the status code and the response head.
async fn http_raw(
    http: SocketAddr,
    method: &str,
    path: &str,
    host: &str,
    origin: Option<&str>,
    body: &str,
) -> (u16, String) {
    use tokio::io::{AsyncReadExt, AsyncWriteExt};
    let mut s = tokio::net::TcpStream::connect(http).await.unwrap();
    let origin = origin
        .map(|o| format!("Origin: {o}\r\n"))
        .unwrap_or_default();
    let req = format!(
        "{method} {path} HTTP/1.1\r\nHost: {host}\r\n{origin}Content-Type: application/json\r\n\
         Content-Length: {}\r\nConnection: close\r\n\r\n{body}",
        body.len()
    );
    s.write_all(req.as_bytes()).await.unwrap();
    let mut out = Vec::new();
    s.read_to_end(&mut out).await.unwrap();
    let text = String::from_utf8_lossy(&out).into_owned();
    let code = text
        .split_whitespace()
        .nth(1)
        .and_then(|c| c.parse().ok())
        .unwrap_or(0);
    let head = text.split("\r\n\r\n").next().unwrap_or_default().to_owned();
    (code, head)
}

/// DNS rebinding: a page from http://evil.test:48580 whose name now points at
/// 127.0.0.1 sends a matching Origin and Host. The Host allow-list refuses it
/// on every route before anything else runs.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn dns_rebinding_host_is_refused_everywhere() {
    let s = setup(0, RetryPolicy::default()).await;
    wait_idle(&s.handle).await;
    let evil = "evil.test:48580";
    let evil_origin = "http://evil.test:48580";
    let origin = Some(evil_origin);
    let land = r#"{"opcode":"LAND_AT","pad_id":2}"#;
    for (method, path, body) in [
        ("POST", "/api/command", land),
        ("POST", "/api/nav-ack", "{}"),
        ("GET", "/api/status", ""),
        ("GET", "/", ""),
        ("GET", "/assets/index.js", ""),
    ] {
        let (code, _) = http_raw(s.http, method, path, evil, origin, body).await;
        assert_eq!(code, 403, "{method} {path}");
    }
    // The WebSocket upgrade with the same Host and Origin.
    {
        use tokio_tungstenite::tungstenite::client::IntoClientRequest;
        let mut req = format!("ws://{}/ws", s.http).into_client_request().unwrap();
        req.headers_mut().insert("Host", evil.parse().unwrap());
        req.headers_mut()
            .insert("Origin", evil_origin.parse().unwrap());
        match tokio_tungstenite::connect_async(req).await {
            Err(tokio_tungstenite::tungstenite::Error::Http(resp)) => {
                assert_eq!(resp.status().as_u16(), 403);
            }
            other => panic!("expected 403, got {:?}", other.map(|_| ())),
        }
    }
    // Nothing was uplinked.
    assert!(s.handle.shared.lock().unwrap().commands.is_empty());
    // The same requests by a loopback name pass the Host check; pages and the
    // API are revalidated on every load.
    let own = format!("{}", s.http);
    let (code, head) = http_raw(s.http, "GET", "/", &own, None, "").await;
    assert_eq!(code, 200);
    assert!(
        head.to_ascii_lowercase()
            .contains("cache-control: no-cache"),
        "{head}"
    );
    let (code, _) = http_raw(s.http, "GET", "/api/status", "localhost:1", None, "").await;
    assert_eq!(code, 200);
}

/// index.html and the SPA fallback are revalidated on every load, so a
/// browser never keeps running an older station's dashboard; hashed build
/// assets are immutable; a missing asset (answered with index.html) is not.
#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn cache_control_on_static_files() {
    let dir = std::env::temp_dir().join(format!("hs-ground-web-{}", std::process::id()));
    std::fs::create_dir_all(dir.join("assets")).unwrap();
    std::fs::write(dir.join("index.html"), "<!doctype html><title>t</title>").unwrap();
    std::fs::write(dir.join("assets/index-abc123.js"), "console.log(1)").unwrap();
    let (handle, _core) = station::spawn_core(CoreConfig::new(StationMode::Monitor));
    let listener = server::bind("127.0.0.1:0".parse().unwrap()).await.unwrap();
    let http = listener.local_addr().unwrap();
    tokio::spawn(server::serve(
        listener,
        server::router(handle, Some(&dir), server::Access::default()),
    ));
    let host = http.to_string();
    let cc = |head: &str| {
        head.lines()
            .find_map(|l| {
                let (k, v) = l.split_once(':')?;
                k.eq_ignore_ascii_case("cache-control")
                    .then(|| v.trim().to_owned())
            })
            .unwrap_or_default()
    };
    for path in ["/", "/index.html", "/some/route", "/assets/missing.js"] {
        let (code, head) = http_raw(http, "GET", path, &host, None, "").await;
        assert_eq!(code, 200, "{path}");
        assert_eq!(cc(&head), "no-cache", "{path}");
    }
    let (code, head) = http_raw(http, "GET", "/assets/index-abc123.js", &host, None, "").await;
    assert_eq!(code, 200);
    assert_eq!(cc(&head), "public, max-age=31536000, immutable");
    let _ = std::fs::remove_dir_all(&dir);
}
