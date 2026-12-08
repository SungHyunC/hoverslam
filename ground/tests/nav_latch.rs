//! The NAV_INVALID latch lives in the station: an unacknowledged episode
//! survives a reconnect, a reload long after the telemetry backlog moved on,
//! and an fsw restart (MET reset); only `POST /api/nav-ack` clears it, and
//! that is written to the command history.

use std::net::SocketAddr;
use std::time::Duration;

use futures_util::StreamExt;
use hs_ground::server;
use hs_ground::station::{self, CoreConfig, Input, StationHandle, StationMode, BACKLOG_SECONDS};
use hs_ground::telemetry::Source;
use hs_msgs::{NavStatus, PacketMeta, TelemetryState};
use serde_json::Value;

/// Feeds 50 Hz states from `met0` for `secs`, INVALID where `invalid(met)`.
async fn feed(
    h: &StationHandle,
    seq: &mut u16,
    rx0: f64,
    met0: f64,
    secs: f64,
    invalid: impl Fn(f64) -> bool,
) {
    let n = (secs * 50.0).round() as u32;
    for i in 0..n {
        let met = met0 + f64::from(i) * 0.02;
        let state = TelemetryState {
            nav_status: if invalid(met) {
                NavStatus::Invalid
            } else {
                NavStatus::Nominal
            }
            .into(),
            ..Default::default()
        };
        let meta = PacketMeta {
            seq_count: *seq,
            tick: (met * 1000.0).round() as u64,
            met_us: (met * 1e6).round() as u64,
        };
        *seq = (*seq + 1) & 0x3FFF;
        h.input
            .send(Input::Datagram {
                source: Source::Telemetry,
                rx: Duration::from_secs_f64(rx0 + f64::from(i) * 0.02),
                bytes: state.encode(&meta).to_vec(),
            })
            .await
            .unwrap();
    }
    // Wait until the core has ingested the last one.
    let last = rx0 + f64::from(n - 1) * 0.02 - 1e-9;
    let deadline = tokio::time::Instant::now() + Duration::from_secs(10);
    while h
        .shared
        .lock()
        .unwrap()
        .backlog
        .back()
        .is_none_or(|(t, _)| *t < last)
    {
        assert!(
            tokio::time::Instant::now() < deadline,
            "core did not catch up"
        );
        tokio::time::sleep(Duration::from_millis(5)).await;
    }
}

/// The hello a newly connecting (or reloading) dashboard gets.
async fn hello(http: SocketAddr) -> Value {
    let (mut ws, _) = tokio_tungstenite::connect_async(format!("ws://{http}/ws"))
        .await
        .unwrap();
    let first = ws.next().await.unwrap().unwrap();
    let v: Value = serde_json::from_str(first.to_text().unwrap()).unwrap();
    assert_eq!(v["type"], "hello");
    v
}

async fn post_ack(http: SocketAddr, origin: &str) -> (u16, String) {
    use tokio::io::{AsyncReadExt, AsyncWriteExt};
    let mut s = tokio::net::TcpStream::connect(http).await.unwrap();
    let body = r#"{"by":"test"}"#;
    let req = format!(
        "POST /api/nav-ack HTTP/1.1\r\nHost: {http}\r\nOrigin: {origin}\r\n\
         Content-Type: application/json\r\nContent-Length: {}\r\nConnection: close\r\n\r\n{body}",
        body.len()
    );
    s.write_all(req.as_bytes()).await.unwrap();
    let mut out = String::new();
    s.read_to_string(&mut out).await.unwrap();
    let code = out
        .split_whitespace()
        .nth(1)
        .and_then(|c| c.parse().ok())
        .unwrap_or(0);
    let body = out.split("\r\n\r\n").nth(1).unwrap_or_default().to_owned();
    (code, body)
}

#[tokio::test(flavor = "multi_thread", worker_threads = 2)]
async fn unacknowledged_episode_survives_reload_and_met_reset() {
    let history = std::env::temp_dir().join(format!(
        "hs-ground-navack-{}-{}.jsonl",
        std::process::id(),
        std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .unwrap()
            .as_nanos()
    ));
    let mut cfg = CoreConfig::new(StationMode::Live);
    cfg.history = Some(std::io::BufWriter::new(
        std::fs::File::create(&history).unwrap(),
    ));
    let (h, _core) = station::spawn_core(cfg);
    let listener = server::bind("127.0.0.1:0".parse().unwrap()).await.unwrap();
    let http = listener.local_addr().unwrap();
    tokio::spawn(server::serve(
        listener,
        server::router(h.clone(), None, server::Access::default()),
    ));

    // INVALID from MET 3 to 6 s, then healthy for longer than the backlog.
    let mut seq = 0;
    feed(&h, &mut seq, 0.0, 0.0, 10.0, |m| (3.0..6.0).contains(&m)).await;
    let ep = |v: &Value| v["nav_episodes"].as_array().unwrap().clone();
    let first = hello(http).await;
    assert_eq!(ep(&first).len(), 1, "{first}");
    let e = &ep(&first)[0];
    assert_eq!(
        (e["start_met_s"].as_f64(), e["end_met_s"].as_f64()),
        (Some(3.0), Some(6.0))
    );

    let long = BACKLOG_SECONDS + 30.0;
    feed(&h, &mut seq, 10.0, 10.0, long, |_| false).await;
    // A reload long after: the backlog no longer has a single INVALID state,
    // but the hello still carries the episode.
    let later = hello(http).await;
    assert_eq!(ep(&later), ep(&first), "reload after {long} s");

    // fsw restarts under the station (MET starts over).
    feed(&h, &mut seq, 10.0 + long, 0.0, 5.0, |_| false).await;
    let after_reset = hello(http).await;
    assert_eq!(ep(&after_reset), ep(&first), "after a MET reset");

    // A page from another origin cannot acknowledge it.
    assert_eq!(post_ack(http, "http://evil.example").await.0, 403);
    assert_eq!(ep(&hello(http).await).len(), 1);

    // The dashboard's acknowledge clears it for everyone, live and later.
    let (mut ws, _) = tokio_tungstenite::connect_async(format!("ws://{http}/ws"))
        .await
        .unwrap();
    let (code, body) = post_ack(http, &format!("http://{http}")).await;
    assert_eq!((code, body.as_str()), (200, "[]"));
    let deadline = tokio::time::Instant::now() + Duration::from_secs(5);
    loop {
        let m = tokio::time::timeout_at(deadline, ws.next())
            .await
            .expect("no nav_episodes message")
            .unwrap()
            .unwrap();
        let v: Value = serde_json::from_str(m.to_text().unwrap()).unwrap();
        if v["type"] == "nav_episodes" && v["episodes"].as_array().unwrap().is_empty() {
            break;
        }
    }
    assert!(ep(&hello(http).await).is_empty());

    // The acknowledgement is in the command history.
    h.shutdown().await;
    let text = std::fs::read_to_string(&history).unwrap();
    let line: Value = serde_json::from_str(text.lines().last().unwrap()).unwrap();
    assert_eq!(line["type"], "nav_ack");
    assert_eq!(line["by"], "test");
    assert_eq!(line["episodes"][0]["start_met_s"], 3.0);
    let _ = std::fs::remove_file(&history);
}
