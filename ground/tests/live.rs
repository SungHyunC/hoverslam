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
        Impairments {
            drop_commands,
            ..Default::default()
        },
        Some(Duration::from_secs(30)),
    ));
    let listener = server::bind("127.0.0.1:0".parse().unwrap()).await.unwrap();
    let http = listener.local_addr().unwrap();
    tokio::spawn(server::serve(
        listener,
        server::router(handle.clone(), None),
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
    assert_eq!(r.nack_reason, Some("INVALID_IN_MODE"));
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
            if v["position_m"][2].as_f64().unwrap() > 6.0 {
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
