//! Minimal stand-in for `hs-fsw` on the lockstep link, for trying and timing
//! the simulator's lockstep mode without the C++ flight software.
//!
//! It answers the handshake, then every `SensorFrame(n)` with an
//! `ActuatorCommand(n)` from an open-loop profile (engine on at 2 s with
//! 0.5 throttle, slightly below hover thrust, so the vehicle stays on the
//! pad), and acks `SimShutdown`.
//!
//! ```text
//! cargo run --release -p hs-sim --example mock_fsw -- 47100 &
//! cargo run --release -p hs-sim -- --pacing afap --duration-s 30
//! ```

use std::net::{Ipv4Addr, SocketAddrV4, UdpSocket};
use std::time::{Duration, Instant};

use hs_msgs::{
    decode_any, ActuatorCommand, AnyPacket, FlightMode, FswHelloAck, FswShutdownAck,
    HandshakeStatus, PacketMeta, MAX_DATAGRAM_SIZE, PROTOCOL_VERSION, SCHEMA_HASH,
};

fn main() -> std::io::Result<()> {
    let port_base: u16 = std::env::args()
        .nth(1)
        .map(|s| s.parse().expect("port base must be a number"))
        .unwrap_or(hs_sim::DEFAULT_PORT_BASE);
    let sock = UdpSocket::bind(SocketAddrV4::new(Ipv4Addr::LOCALHOST, port_base))?;
    let sim = SocketAddrV4::new(Ipv4Addr::LOCALHOST, port_base + 1);
    sock.set_read_timeout(Some(Duration::from_secs(30)))?;
    eprintln!("mock_fsw: listening on 127.0.0.1:{port_base}");

    let mut buf = [0u8; MAX_DATAGRAM_SIZE];
    let (mut seq_ack, mut seq_cmd) = (0u16, 0u16);
    let mut cycles = 0u64;
    let mut worst = Duration::ZERO;
    loop {
        let (n, _) = sock.recv_from(&mut buf)?;
        let Ok((pkt, meta)) = decode_any(&buf[..n]) else {
            continue;
        };
        match pkt {
            AnyPacket::SimHello(_) => {
                let ack = FswHelloAck {
                    protocol_version: PROTOCOL_VERSION,
                    schema_hash: SCHEMA_HASH,
                    status: HandshakeStatus::Ok,
                };
                let m = PacketMeta {
                    seq_count: seq_ack,
                    tick: meta.tick,
                    met_us: meta.met_us,
                };
                seq_ack = (seq_ack + 1) & 0x3FFF;
                sock.send_to(&ack.encode(&m), sim)?;
            }
            AnyPacket::SensorFrame(_) => {
                let t0 = Instant::now();
                let on = meta.met_us >= 2_000_000;
                let cmd = ActuatorCommand {
                    engine_on: on,
                    throttle: if on { 0.5 } else { 0.0 },
                    gimbal_angle_cmd_rad: [0.0; 2],
                    mode: if on {
                        FlightMode::Ascent
                    } else {
                        FlightMode::Idle
                    },
                };
                let m = PacketMeta {
                    seq_count: seq_cmd,
                    tick: meta.tick,
                    met_us: meta.met_us,
                };
                seq_cmd = (seq_cmd + 1) & 0x3FFF;
                sock.send_to(&cmd.encode(&m), sim)?;
                cycles += 1;
                worst = worst.max(t0.elapsed());
            }
            AnyPacket::SimShutdown(s) => {
                let ack = FswShutdownAck {
                    cycles_completed: cycles,
                    exec_time_max_us: worst.as_micros() as u32,
                    overruns: 0,
                };
                let m = PacketMeta {
                    seq_count: 0,
                    tick: s.final_tick,
                    met_us: meta.met_us,
                };
                sock.send_to(&ack.encode(&m), sim)?;
                eprintln!("mock_fsw: shutdown {:?} after {cycles} cycles", s.reason);
                return Ok(());
            }
            _ => {}
        }
    }
}
