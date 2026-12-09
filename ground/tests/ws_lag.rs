//! A dashboard client that falls behind the broadcast channel still learns
//! the final state of every command (review of PR #2: a lagged client missed
//! the final `command` record and showed PENDING for good).

use std::sync::{Arc, Mutex};
use std::time::Duration;

use futures_util::StreamExt;
use hs_ground::command::{CommandRecord, CommandStatus};
use hs_ground::server;
use hs_ground::station::{Outbound, Shared, StationHandle};
use serde_json::Value;
use tokio::sync::{broadcast, mpsc};

fn record(status: CommandStatus) -> CommandRecord {
    CommandRecord {
        cmd_seq: 7,
        opcode: "ARM",
        target_altitude_m: 0.0,
        hover_duration_s: 0.0,
        pad_id: 0,
        status,
        transmissions: 1,
        submitted_s: 1.0,
        completed_s: None,
        latency_ms: None,
        nack_reason: None,
        nack_detail: None,
        ack_met_s: None,
        confirmed_by_telemetry: false,
    }
}

/// Next JSON message, `None` after 2 s of silence or on close.
async fn next<S>(ws: &mut S) -> Option<Value>
where
    S: futures_util::Stream<
            Item = Result<
                tokio_tungstenite::tungstenite::Message,
                tokio_tungstenite::tungstenite::Error,
            >,
        > + Unpin,
{
    let m = tokio::time::timeout(Duration::from_secs(2), ws.next())
        .await
        .ok()??
        .ok()?;
    serde_json::from_str(m.to_text().ok()?).ok()
}

// Current-thread runtime: the burst below runs without yielding, so the
// server's client task deterministically lags behind the 4-slot channel.
#[tokio::test]
async fn lagged_client_gets_command_state_again() {
    let (input, _input_rx) = mpsc::channel(1);
    let (output, _) = broadcast::channel::<Arc<str>>(4);
    let shared = Arc::new(Mutex::new(Shared::default()));
    shared
        .lock()
        .unwrap()
        .commands
        .push(record(CommandStatus::Pending));
    let handle = StationHandle {
        input,
        output: output.clone(),
        shared: shared.clone(),
        start: tokio::time::Instant::now(),
    };
    let listener = server::bind("127.0.0.1:0".parse().unwrap()).await.unwrap();
    let http = listener.local_addr().unwrap();
    tokio::spawn(server::serve(
        listener,
        server::router(handle, None, server::Access::default()),
    ));

    let (mut ws, _) = tokio_tungstenite::connect_async(format!("ws://{http}/ws"))
        .await
        .unwrap();
    // Connect snapshot: the pending command.
    let first = next(&mut ws).await.expect("snapshot");
    assert_eq!(first["type"], "command");
    assert_eq!(first["status"], "PENDING");

    // The command completes, then a burst of telemetry overruns the channel
    // before the client task gets to run.
    let acked = record(CommandStatus::Acked);
    shared.lock().unwrap().commands[0] = acked.clone();
    output
        .send(
            serde_json::to_string(&Outbound::Command(&acked))
                .unwrap()
                .into(),
        )
        .unwrap();
    for i in 0..20 {
        output
            .send(format!(r#"{{"type":"noise","i":{i}}}"#).into())
            .unwrap();
    }

    let mut saw_acked = false;
    while let Some(m) = next(&mut ws).await {
        if m["type"] == "command" && m["cmd_seq"] == 7 && m["status"] == "ACKED" {
            saw_acked = true;
            break;
        }
    }
    assert!(
        saw_acked,
        "the lagged client never learned that #7 was acked"
    );
}
