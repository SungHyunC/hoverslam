//! Lockstep protocol against a mock flight-software client on loopback UDP.
//!
//! Every test uses its own `port_base`, so they can run in parallel.
//!
//! The assertions are on protocol outcomes, not on wall-clock timing: tests
//! that are not about retransmission give fsw a 2 s answer deadline (so a
//! stalled CI runner cannot trigger a retransmission), and the
//! retransmission tests only assert what must happen however slow the host
//! is (at least the forced retransmissions, identical bytes, the final
//! outcome).

use std::net::{Ipv4Addr, SocketAddrV4, UdpSocket};
use std::thread::JoinHandle;
use std::time::{Duration, Instant};

use hs_msgs::{
    decode_any, ActuatorCommand, AnyPacket, FlightMode, FswHelloAck, FswShutdownAck,
    HandshakeStatus, Message, PacingMode, PacketMeta, ShutdownReason, MAX_DATAGRAM_SIZE,
    PROTOCOL_VERSION, SCHEMA_HASH,
};
use hs_sensorlog::{SensorLogHeader, SensorLogReader, SensorLogWriter};
use hs_sim::config::VehicleConfig;
use hs_sim::control::ScriptedProfile;
use hs_sim::lockstep::{
    encode_command, HandshakeError, LinkConfig, LockstepLink, Pacing, AFAP_MAX_RETRANSMITS,
};
use hs_sim::runner::{run, EndReason, RunOptions, SensorSink};
use hs_sim::scenario::{Scenario, ScriptStep};

/// How the mock fsw misbehaves.
#[derive(Debug, Clone, Default)]
struct MockBehavior {
    status: Option<HandshakeStatus>,
    /// Ignore the first transmission of the frame with this tick.
    drop_first_frame_at: Option<u64>,
    /// Stop answering from this tick on.
    die_at: Option<u64>,
    /// Before the real answer to this tick, send a command for a wrong tick and garbage.
    noise_at: Option<u64>,
    /// Ignore this many SimHellos before answering.
    ignore_hellos: u32,
}

/// What the mock fsw saw.
#[derive(Debug, Default)]
struct MockLog {
    hellos: u32,
    hello_pacing: Option<PacingMode>,
    hello_seed: u64,
    frames: Vec<(u64, u16)>,
    /// Bytes of every SensorFrame answered, as received.
    frame_bytes: Vec<Vec<u8>>,
    retransmit_identical: Option<bool>,
    shutdown: Option<(ShutdownReason, u64)>,
}

/// Deterministic fsw stand-in: engine on at 0.5 s, 0.75 throttle until 2 s, then off.
fn mock_command(tick: u64) -> ActuatorCommand {
    let on = (500..2000).contains(&tick);
    ActuatorCommand {
        engine_on: on,
        throttle: if on { 0.75 } else { 0.0 },
        gimbal_angle_cmd_rad: [0.0, if on { 0.01 } else { 0.0 }],
        mode: if on {
            FlightMode::Ascent
        } else {
            FlightMode::Idle
        },
    }
}

/// The same profile as a scenario script, for the standalone comparison.
fn mock_script() -> Vec<ScriptStep> {
    vec![
        ScriptStep {
            t_s: 0.5,
            engine_on: true,
            throttle: 0.75,
            gimbal_rad: [0.0, 0.01],
        },
        ScriptStep {
            t_s: 2.0,
            engine_on: false,
            throttle: 0.0,
            gimbal_rad: [0.0, 0.0],
        },
    ]
}

fn spawn_mock(port_base: u16, b: MockBehavior) -> JoinHandle<MockLog> {
    let sock = UdpSocket::bind(SocketAddrV4::new(Ipv4Addr::LOCALHOST, port_base)).unwrap();
    let sim = SocketAddrV4::new(Ipv4Addr::LOCALHOST, port_base + 1);
    sock.set_read_timeout(Some(Duration::from_secs(10)))
        .unwrap();
    std::thread::spawn(move || {
        let mut log = MockLog::default();
        let mut buf = [0u8; MAX_DATAGRAM_SIZE];
        let mut seq = 0u16;
        let mut dropped_once = false;
        let mut dropped_bytes: Option<Vec<u8>> = None;
        let mut ignored = 0;
        let mut ack_seq = 0u16;
        loop {
            let Ok((n, _)) = sock.recv_from(&mut buf) else {
                return log;
            };
            let bytes = &buf[..n];
            let (pkt, meta) = decode_any(bytes).expect("sim sends valid packets");
            match pkt {
                AnyPacket::SimHello(h) => {
                    log.hellos += 1;
                    log.hello_pacing = Some(h.pacing);
                    log.hello_seed = h.seed;
                    if ignored < b.ignore_hellos {
                        ignored += 1;
                        continue;
                    }
                    let ack = FswHelloAck {
                        protocol_version: PROTOCOL_VERSION,
                        schema_hash: SCHEMA_HASH,
                        status: b.status.unwrap_or(HandshakeStatus::Ok),
                    };
                    let m = PacketMeta {
                        seq_count: ack_seq,
                        tick: 0,
                        met_us: 0,
                    };
                    ack_seq += 1;
                    sock.send_to(&ack.encode(&m), sim).unwrap();
                }
                AnyPacket::SensorFrame(_) => {
                    let tick = meta.tick;
                    if b.die_at.is_some_and(|d| tick >= d) {
                        continue;
                    }
                    if b.drop_first_frame_at == Some(tick) && !dropped_once {
                        dropped_once = true;
                        dropped_bytes = Some(bytes.to_vec());
                        continue;
                    }
                    if let Some(first) = dropped_bytes.take() {
                        log.retransmit_identical = Some(first == bytes);
                    }
                    log.frames.push((tick, meta.seq_count));
                    log.frame_bytes.push(bytes.to_vec());
                    if b.noise_at == Some(tick) {
                        let wrong = encode_command(&mock_command(tick), seq, tick + 10);
                        sock.send_to(&wrong, sim).unwrap();
                        sock.send_to(&[0xFF; 50], sim).unwrap();
                    }
                    let cmd = encode_command(&mock_command(tick), seq, tick);
                    seq = (seq + 1) & 0x3FFF;
                    sock.send_to(&cmd, sim).unwrap();
                }
                AnyPacket::SimShutdown(s) => {
                    log.shutdown = Some((s.reason, s.final_tick));
                    let ack = FswShutdownAck {
                        cycles_completed: log.frames.len() as u64,
                        exec_time_max_us: 42,
                        overruns: 0,
                    };
                    let m = PacketMeta {
                        seq_count: 0,
                        tick: s.final_tick,
                        met_us: 0,
                    };
                    sock.send_to(&ack.encode(&m), sim).unwrap();
                    return log;
                }
                other => panic!("unexpected packet {}", other.name()),
            }
        }
    })
}

/// Answer deadline for tests that are not about retransmission.
const PATIENT: Duration = Duration::from_secs(2);

fn fast_link(port_base: u16, pacing: Pacing, command_timeout: Duration) -> LinkConfig {
    let mut c = LinkConfig::new(port_base, pacing, 77);
    c.handshake_timeout = Duration::from_secs(5);
    c.command_timeout = command_timeout;
    c
}

fn short_scenario(duration_s: f64) -> Scenario {
    Scenario::parse(&format!(
        "[scenario]\nname = \"lockstep\"\nduration_s = {duration_s}\n"
    ))
    .unwrap()
}

/// Lockstep run against the mock; returns (end, csv, link, mock log).
fn lockstep_run(
    port_base: u16,
    behavior: MockBehavior,
    pacing: Pacing,
    duration_s: f64,
    command_timeout: Duration,
) -> (EndReason, Vec<u8>, LockstepLink, MockLog) {
    let mock = spawn_mock(port_base, behavior);
    let mut link =
        LockstepLink::connect(fast_link(port_base, pacing, command_timeout)).expect("handshake");
    let v = VehicleConfig::baseline();
    let s = short_scenario(duration_s);
    let mut csv = Vec::new();
    let out = run(
        &v,
        &s,
        &mut link,
        RunOptions {
            seed: 77,
            pacing: Pacing::Afap,
            truth_log: Some(&mut csv),
            truth_udp: None,
            stop: None,
            sensor_log: None,
            render_log: None,
        },
    );
    let report = link.shutdown(out.end.shutdown_reason(), out.sim.tick());
    let log = mock.join().unwrap();
    if log.shutdown.is_some() {
        let r = report.expect("mock acked the shutdown");
        assert_eq!(r.exec_time_max_us, 42);
    }
    (out.end, csv, link, log)
}

#[test]
fn full_run_exchanges_one_command_per_frame() {
    let (end, _, link, log) =
        lockstep_run(52_100, MockBehavior::default(), Pacing::Afap, 3.0, PATIENT);
    assert_eq!(end, EndReason::DurationReached);
    // Frames at ticks 0, 10, ..., 2990: the run ends at tick 3000 before sending frame 3000.
    assert_eq!(log.frames.len(), 300);
    for (i, &(tick, seq)) in log.frames.iter().enumerate() {
        assert_eq!(tick, i as u64 * 10);
        assert_eq!(u64::from(seq), i as u64, "sequence count per new frame");
    }
    assert_eq!(log.hello_pacing, Some(PacingMode::AsFastAsPossible));
    assert_eq!(log.hello_seed, 77);
    assert_eq!(log.shutdown, Some((ShutdownReason::Complete, 3000)));
    let st = link.stats;
    assert_eq!(st.frames_sent, 300);
    assert_eq!(st.commands_received, 300);
    assert_eq!(st.retransmissions, 0);
    assert_eq!(st.dropped_packets + st.decode_errors, 0);
}

#[test]
fn lockstep_run_is_bit_identical_to_the_same_commands_standalone() {
    let (_, lockstep_csv, _, _) =
        lockstep_run(52_200, MockBehavior::default(), Pacing::Afap, 3.0, PATIENT);
    let v = VehicleConfig::baseline();
    let s = short_scenario(3.0);
    let mut script = ScriptedProfile::new(&mock_script());
    let mut csv = Vec::new();
    run(
        &v,
        &s,
        &mut script,
        RunOptions {
            seed: 77,
            pacing: Pacing::Afap,
            truth_log: Some(&mut csv),
            truth_udp: None,
            stop: None,
            sensor_log: None,
            render_log: None,
        },
    );
    // The mode column differs (the script reports ASCENT/IDLE the same way), so compare all of it.
    assert!(
        lockstep_csv == csv,
        "lockstep and standalone trajectories differ"
    );
}

#[test]
fn sensor_log_holds_exactly_the_bytes_fsw_received() {
    let port_base = 52_250;
    let mock = spawn_mock(port_base, MockBehavior::default());
    let mut link =
        LockstepLink::connect(fast_link(port_base, Pacing::Afap, PATIENT)).expect("handshake");
    let header = SensorLogHeader {
        protocol_version: PROTOCOL_VERSION,
        schema_hash: SCHEMA_HASH,
        vehicle_hash: 1,
        site_hash: 2,
        seed: 77,
        physics_rate_hz: 1000,
        fsw_rate_divider: 10,
        scenario_hash: 3,
    };
    let mut writer = SensorLogWriter::new(Vec::new(), &header).unwrap();
    let out = run(
        &VehicleConfig::baseline(),
        &short_scenario(1.0),
        &mut link,
        RunOptions {
            seed: 77,
            pacing: Pacing::Afap,
            truth_log: None,
            truth_udp: None,
            stop: None,
            sensor_log: Some(&mut writer as &mut dyn SensorSink),
            render_log: None,
        },
    );
    link.shutdown(out.end.shutdown_reason(), out.sim.tick());
    let log = mock.join().unwrap();
    let bytes = writer.finish().unwrap();
    let mut reader = SensorLogReader::new(&bytes[..]).unwrap();
    assert_eq!(reader.header(), header);
    let mut recorded = Vec::new();
    while let Some(p) = reader.next_packet().unwrap() {
        recorded.push(p);
    }
    assert_eq!(recorded.len(), 100);
    assert!(
        recorded == log.frame_bytes,
        "logged frames differ from the sent ones"
    );
}

#[test]
fn realtime_pacing_gives_the_same_trajectory_as_afap() {
    let t0 = Instant::now();
    let (_, rt, _, log) = lockstep_run(
        52_300,
        MockBehavior::default(),
        Pacing::Realtime,
        1.0,
        PATIENT,
    );
    let wall = t0.elapsed();
    let (_, afap, _, _) = lockstep_run(52_310, MockBehavior::default(), Pacing::Afap, 1.0, PATIENT);
    assert!(rt == afap, "pacing changed the trajectory");
    assert_eq!(log.hello_pacing, Some(PacingMode::Realtime));
    // Pacing never lets 1 s of simulated time pass in less than ~1 s of wall
    // time (frame 990 is not sent before 0.99 s). No upper bound: a slow host
    // may only make it later, which is not a protocol failure.
    assert!(
        wall >= Duration::from_millis(980),
        "realtime run too fast: {wall:?}"
    );
}

#[test]
fn lost_frame_is_retransmitted_identically() {
    let b = MockBehavior {
        drop_first_frame_at: Some(100),
        ..Default::default()
    };
    let (end, _, link, log) =
        lockstep_run(52_400, b, Pacing::Afap, 0.5, Duration::from_millis(200));
    assert_eq!(end, EndReason::DurationReached);
    assert!(link.stats.retransmissions >= 1, "{:?}", link.stats);
    assert_eq!(log.retransmit_identical, Some(true));
    // Every frame 0..490 was answered once the retransmission got through.
    let mut ticks: Vec<u64> = log.frames.iter().map(|&(t, _)| t).collect();
    ticks.dedup();
    assert_eq!(ticks, (0..50).map(|i| i * 10).collect::<Vec<u64>>());
    assert_eq!(link.stats.commands_received, 50);
}

#[test]
fn wrong_tick_and_garbage_are_dropped() {
    let b = MockBehavior {
        noise_at: Some(200),
        ..Default::default()
    };
    let (end, _, link, _) = lockstep_run(52_500, b, Pacing::Afap, 0.5, PATIENT);
    assert_eq!(end, EndReason::DurationReached);
    assert_eq!(link.stats.dropped_packets, 1);
    assert_eq!(link.stats.decode_errors, 1);
    assert_eq!(link.stats.commands_received, 50);
}

#[test]
fn silent_fsw_in_afap_is_a_host_stall_after_retransmissions() {
    let b = MockBehavior {
        die_at: Some(300),
        ..Default::default()
    };
    let t0 = Instant::now();
    let (end, _, link, log) = lockstep_run(52_600, b, Pacing::Afap, 5.0, Duration::from_millis(20));
    // afap has no deadline: an unanswered frame is the host's (or a dead fsw's), not the flight's.
    let EndReason::HostStall { tick, waited_ms } = end else {
        panic!("{end:?}");
    };
    assert_eq!(tick, 300);
    assert!(waited_ms >= 2000, "{waited_ms}");
    assert_eq!(end.exit_code(), 1);
    // The dead fsw forces all the afap retransmissions of frame 300 (a slow host
    // may add retransmissions of earlier frames, which fsw then answered).
    assert!(
        link.stats.retransmissions >= u64::from(AFAP_MAX_RETRANSMITS),
        "{:?}",
        link.stats
    );
    assert_eq!(link.stats.commands_received, 30);
    // At least 100 transmissions x 20 ms passed before giving up: as fast as
    // possible, fsw may hold a cycle while its planner finishes (about 2 s).
    assert!(t0.elapsed() >= Duration::from_millis(2000));
    assert_eq!(log.shutdown, Some((ShutdownReason::SimError, 300)));
}

#[test]
fn silent_fsw_in_realtime_times_out_after_retransmissions() {
    let b = MockBehavior {
        die_at: Some(30),
        ..Default::default()
    };
    let (end, _, link, log) =
        lockstep_run(52_650, b, Pacing::Realtime, 5.0, Duration::from_millis(20));
    assert_eq!(end, EndReason::FswTimeout { tick: 30 });
    assert_eq!(end.exit_code(), 4);
    assert!(link.stats.retransmissions >= 5, "{:?}", link.stats);
    assert_eq!(link.stats.commands_received, 3);
    assert_eq!(log.shutdown, Some((ShutdownReason::FswTimeout, 30)));
}

#[test]
fn hello_is_repeated_until_acked() {
    let b = MockBehavior {
        ignore_hellos: 2,
        ..Default::default()
    };
    let (end, _, link, log) = lockstep_run(52_700, b, Pacing::Afap, 0.1, PATIENT);
    assert_eq!(end, EndReason::DurationReached);
    // Two ignored hellos force at least two repeats; a slow mock may see more.
    assert!(log.hellos >= 3, "{}", log.hellos);
    assert!(link.stats.hellos_sent >= 3, "{:?}", link.stats);
}

#[test]
fn refused_handshake_is_an_interface_mismatch() {
    let b = MockBehavior {
        status: Some(HandshakeStatus::SchemaMismatch),
        ..Default::default()
    };
    let mock = spawn_mock(52_800, b);
    let err = LockstepLink::connect(fast_link(52_800, Pacing::Afap, PATIENT)).unwrap_err();
    assert!(
        matches!(err, HandshakeError::Mismatch(ref m) if m.contains("SchemaMismatch")),
        "{err}"
    );
    drop(mock); // the mock thread ends on its own read timeout
}

#[test]
fn absent_fsw_is_a_handshake_timeout() {
    let mut cfg = fast_link(52_900, Pacing::Afap, PATIENT);
    cfg.handshake_timeout = Duration::from_millis(350);
    let t0 = Instant::now();
    let err = LockstepLink::connect(cfg).unwrap_err();
    assert!(matches!(err, HandshakeError::Timeout(_)), "{err}");
    let dt = t0.elapsed();
    assert!(
        dt >= Duration::from_millis(350) && dt < Duration::from_secs(2),
        "{dt:?}"
    );
}

#[test]
fn command_layout_matches_message_size() {
    let bytes = encode_command(&mock_command(0), 0, 0);
    assert_eq!(bytes.len(), ActuatorCommand::PACKET_SIZE);
}

#[test]
fn stop_flag_ends_the_handshake_early() {
    use std::sync::atomic::AtomicBool;
    use std::sync::Arc;
    let stop = Arc::new(AtomicBool::new(false));
    let mut cfg = fast_link(53_000, Pacing::Afap, PATIENT);
    cfg.handshake_timeout = Duration::from_secs(10);
    cfg.stop = Some(Arc::clone(&stop));
    let setter = {
        let stop = Arc::clone(&stop);
        std::thread::spawn(move || {
            std::thread::sleep(Duration::from_millis(150));
            stop.store(true, std::sync::atomic::Ordering::Relaxed);
        })
    };
    let t0 = Instant::now();
    let err = LockstepLink::connect(cfg).unwrap_err();
    setter.join().unwrap();
    assert!(matches!(err, HandshakeError::Stopped), "{err}");
    // One hello interval after the flag at most, far below the 10 s timeout.
    assert!(t0.elapsed() < Duration::from_secs(2), "{:?}", t0.elapsed());
}

#[test]
fn port_base_too_high_is_an_error_not_an_overflow() {
    let cfg = fast_link(hs_sim::MAX_PORT_BASE + 1, Pacing::Afap, PATIENT);
    let err = LockstepLink::connect(cfg).unwrap_err();
    assert!(
        matches!(err, HandshakeError::Io(ref e) if e.kind() == std::io::ErrorKind::InvalidInput),
        "{err}"
    );
    assert!(hs_sim::lockstep::TruthSender::new(u16::MAX).is_err());
    assert!(hs_sim::lockstep::TruthSender::new(hs_sim::MAX_PORT_BASE).is_ok());
}
