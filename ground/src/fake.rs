//! Synthetic telemetry source: a stand-in for `hs-fsw` + `hs-sim`.
//!
//! [`FakeVehicle`] flies a scripted vertical hop with a simple point-mass model
//! and a proportional speed controller, implements the ICD command rules
//! (mode checks, argument checks, duplicate and stale sequence numbers, a
//! bounded queue) and emits ICD-valid `TelemetryState` at 50 Hz and
//! `TelemetryEvent`s. It is not the flight software: guidance here is a few
//! lines whose only job is a plausible-looking profile for testing and demos.
//!
//! The vehicle is sans-IO: [`FakeVehicle::step`] runs one 100 Hz cycle and
//! returns the packets it sends. [`run`] drives it from a UDP socket in real
//! time, with optional seeded link impairments (loss, reordering, dropped
//! commands) to exercise the ground station's accounting.

use std::collections::VecDeque;
use std::net::SocketAddr;
use std::time::Duration;

use hs_msgs::{
    Command, CommandOpcode, CommandSource, EventKind, FaultCode, FlightMode, InfoCode, Message,
    NackReason, PacketMeta, Severity, TelemetryEvent, TelemetryState, TruthState,
};
use tokio::net::UdpSocket;

use crate::vehicle::VehicleConfig;

#[path = "fake_stage2.rs"]
mod stage2;
pub use stage2::{Stage2, Stage2Config};
#[path = "fake_stage3.rs"]
mod stage3;
pub use stage3::{Stage3, Stage3Config};

/// Physics ticks per fsw cycle (1 kHz physics, 100 Hz fsw).
pub const TICKS_PER_CYCLE: u64 = 10;
/// Cycle period.
pub const CYCLE: Duration = Duration::from_millis(10);
/// Command queue depth (docs/icd.md, section 8.2).
pub const COMMAND_QUEUE_DEPTH: usize = 8;
/// Events sent per cycle at most.
pub const MAX_EVENTS_PER_CYCLE: usize = 8;

const G: f64 = 9.80665;
const BOOT_CYCLES: u32 = 50;

/// An entry of the built-in hover script, keyed to MET like an fsw sequence
/// file (docs/icd.md, section 8.3).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ScriptEntry {
    /// Inject at the first cycle with MET >= this.
    pub met_us: u64,
    /// Sequence-file `cmd_seq`.
    pub cmd_seq: u32,
    /// The command.
    pub command: Command,
}

/// The stage-1 hover demo (`config/sequences/hover_demo.toml`): ARM at 1 s,
/// LAUNCH to 20 m with a 10 s hover at 2 s.
pub fn hover_demo_script() -> Vec<ScriptEntry> {
    vec![
        ScriptEntry {
            met_us: 1_000_000,
            cmd_seq: 1,
            command: Command {
                cmd_seq: 1,
                opcode: CommandOpcode::Arm,
                ..Default::default()
            },
        },
        ScriptEntry {
            met_us: 2_000_000,
            cmd_seq: 2,
            command: Command {
                cmd_seq: 2,
                opcode: CommandOpcode::Launch,
                target_altitude_m: 20.0,
                hover_duration_s: 10.0,
                ..Default::default()
            },
        },
    ]
}

/// Tiny deterministic PRNG (xorshift64*), so the fake needs no RNG crate.
#[derive(Debug, Clone)]
pub struct Rng(u64);

impl Rng {
    /// Seeded generator; seed 0 is remapped.
    pub fn new(seed: u64) -> Self {
        Self(if seed == 0 {
            0x9E37_79B9_7F4A_7C15
        } else {
            seed
        })
    }

    /// Next raw value.
    pub fn next_u64(&mut self) -> u64 {
        let mut x = self.0;
        x ^= x >> 12;
        x ^= x << 25;
        x ^= x >> 27;
        self.0 = x;
        x.wrapping_mul(0x2545_F491_4F6C_DD1D)
    }

    /// Uniform in [0, 1).
    pub fn unit(&mut self) -> f64 {
        (self.next_u64() >> 11) as f64 / (1u64 << 53) as f64
    }

    /// Uniform in [-1, 1).
    pub fn signed(&mut self) -> f64 {
        2.0 * self.unit() - 1.0
    }
}

#[derive(Debug, Clone, Copy)]
struct Outcome {
    cmd_seq: u32,
    kind: EventKind,
    opcode: CommandOpcode,
    reason: NackReason,
}

/// Simulated vehicle and flight software.
#[derive(Debug)]
pub struct FakeVehicle {
    cycle: u64,
    mode: FlightMode,
    z: f64,
    vz: f64,
    xy: [f64; 2],
    vxy: [f64; 2],
    tilt: [f64; 2],
    tilt_rate: [f64; 2],
    spin: f64,
    propellant_kg: f64,
    throttle: f64,
    engine_on: bool,
    gimbal: [f64; 2],
    target_alt: f64,
    hover_s: f64,
    hover_left: f64,
    queue: VecDeque<(Command, CommandSource)>,
    last_uplink: Option<Outcome>,
    last_cmd_seq: u32,
    script: VecDeque<ScriptEntry>,
    next_event_id: u32,
    pending_events: VecDeque<TelemetryEvent>,
    events_dropped: u16,
    seq_state: u16,
    seq_event: u16,
    exec_max_us: u32,
    rng: Rng,
    vehicle: VehicleConfig,
    /// Truth, synthetic navigation and LAND_AT divert (`--stage2`).
    stage2: Option<Box<Stage2>>,
    /// SensorHealth and VoterStatus (`--stage3`).
    stage3: Option<Box<Stage3>>,
}

impl FakeVehicle {
    /// New vehicle on the pad in BOOT, with an optional MET-keyed script,
    /// using the built-in `config/vehicle.toml`.
    pub fn new(seed: u64, script: Vec<ScriptEntry>) -> Self {
        Self::with_vehicle(seed, script, VehicleConfig::builtin())
    }

    /// As [`FakeVehicle::new`] with explicit vehicle parameters.
    pub fn with_vehicle(seed: u64, script: Vec<ScriptEntry>, vehicle: VehicleConfig) -> Self {
        Self {
            vehicle,
            cycle: 0,
            mode: FlightMode::Boot,
            z: vehicle.com_height_above_base_m,
            vz: 0.0,
            xy: [0.0; 2],
            vxy: [0.0; 2],
            tilt: [0.0; 2],
            tilt_rate: [0.0; 2],
            spin: 0.0,
            propellant_kg: vehicle.propellant_kg,
            throttle: 0.0,
            engine_on: false,
            gimbal: [0.0; 2],
            target_alt: 0.0,
            hover_s: 0.0,
            hover_left: 0.0,
            queue: VecDeque::new(),
            last_uplink: None,
            last_cmd_seq: 0,
            script: script.into(),
            next_event_id: 0,
            pending_events: VecDeque::new(),
            events_dropped: 0,
            seq_state: 0,
            seq_event: 0,
            exec_max_us: 0,
            rng: Rng::new(seed),
            stage2: None,
            stage3: None,
        }
    }

    /// Current flight mode.
    pub fn mode(&self) -> FlightMode {
        self.mode
    }

    /// Base altitude above the pad (docs/icd.md section 1), m. 0 on the pad.
    pub fn altitude(&self) -> f64 {
        let q = self.quaternion().map(f64::from);
        self.vehicle.base_altitude(self.z, q)
    }

    /// Center-of-mass height, m.
    pub fn com_z(&self) -> f64 {
        self.z
    }

    /// CoM height when standing upright on the pad.
    fn pad_com_z(&self) -> f64 {
        self.vehicle.com_height_above_base_m
    }

    /// Current tick (header of the next packets).
    pub fn tick(&self) -> u64 {
        self.cycle * TICKS_PER_CYCLE
    }

    /// Delivers a received datagram. Undecodable commands are dropped without
    /// a nack (docs/icd.md, section 8.2). Returns whether it was queued.
    pub fn receive(&mut self, bytes: &[u8]) -> bool {
        let Ok((cmd, _)) = Command::decode(bytes) else {
            return false;
        };
        self.enqueue(cmd, CommandSource::Uplink)
    }

    fn enqueue(&mut self, cmd: Command, source: CommandSource) -> bool {
        if self.queue.len() >= COMMAND_QUEUE_DEPTH {
            self.reply(
                cmd.cmd_seq,
                cmd.opcode,
                source,
                EventKind::CmdNack,
                NackReason::QueueFull,
            );
            return false;
        }
        self.queue.push_back((cmd, source));
        true
    }

    fn event(&mut self, mut e: TelemetryEvent) {
        e.event_id = self.next_event_id;
        self.next_event_id = self.next_event_id.wrapping_add(1);
        if self.pending_events.len() >= 32 {
            self.pending_events.pop_front();
            self.events_dropped = self.events_dropped.saturating_add(1);
        }
        self.pending_events.push_back(e);
    }

    fn reply(
        &mut self,
        cmd_seq: u32,
        opcode: CommandOpcode,
        source: CommandSource,
        kind: EventKind,
        reason: NackReason,
    ) {
        self.event(TelemetryEvent {
            kind: kind.into(),
            severity: if kind == EventKind::CmdAck {
                Severity::Info
            } else {
                Severity::Warning
            }
            .into(),
            cmd_seq,
            cmd_opcode: opcode.into(),
            cmd_source: source.into(),
            nack_reason: reason.into(),
            ..Default::default()
        });
    }

    fn set_mode(&mut self, to: FlightMode) {
        if to == self.mode {
            return;
        }
        let from = self.mode;
        self.mode = to;
        self.event(TelemetryEvent {
            kind: EventKind::ModeChange.into(),
            severity: if to == FlightMode::Abort {
                Severity::Error
            } else {
                Severity::Info
            }
            .into(),
            mode_from: from.into(),
            mode_to: to.into(),
            ..Default::default()
        });
    }

    fn execute(&mut self, cmd: Command, source: CommandSource) {
        if source == CommandSource::Uplink {
            if let Some(last) = self.last_uplink.filter(|l| l.cmd_seq == cmd.cmd_seq) {
                // Retransmission: re-emit the original answer, do not execute.
                self.reply(last.cmd_seq, last.opcode, source, last.kind, last.reason);
                return;
            }
            if self.last_uplink.is_some() && cmd.cmd_seq < self.last_cmd_seq {
                self.reply(
                    cmd.cmd_seq,
                    cmd.opcode,
                    source,
                    EventKind::CmdNack,
                    NackReason::StaleSequence,
                );
                return;
            }
        }
        let reason = self.apply(&cmd);
        let kind = if reason == NackReason::None {
            EventKind::CmdAck
        } else {
            EventKind::CmdNack
        };
        if source == CommandSource::Uplink {
            self.last_cmd_seq = cmd.cmd_seq;
            self.last_uplink = Some(Outcome {
                cmd_seq: cmd.cmd_seq,
                kind,
                opcode: cmd.opcode,
                reason,
            });
        }
        self.reply(cmd.cmd_seq, cmd.opcode, source, kind, reason);
    }

    /// Applies a command; returns `NONE` on success or the nack reason.
    fn apply(&mut self, cmd: &Command) -> NackReason {
        use FlightMode as M;
        let args_zero = cmd.target_altitude_m == 0.0 && cmd.hover_duration_s == 0.0;
        if (cmd.opcode == CommandOpcode::LandAt) != (cmd.pad_id != 0) {
            return NackReason::BadArgument;
        }
        match cmd.opcode {
            CommandOpcode::Noop if args_zero => NackReason::None,
            CommandOpcode::Arm
            | CommandOpcode::Disarm
            | CommandOpcode::Abort
            | CommandOpcode::Noop
            | CommandOpcode::LandAt
                if !args_zero =>
            {
                NackReason::BadArgument
            }
            CommandOpcode::Arm if self.mode == M::Idle => {
                self.set_mode(M::Armed);
                NackReason::None
            }
            CommandOpcode::Disarm if self.mode == M::Armed => {
                self.set_mode(M::Idle);
                NackReason::None
            }
            CommandOpcode::Launch if self.mode == M::Armed => {
                let alt_ok = (1.0..=50.0).contains(&cmd.target_altitude_m);
                let hover_ok = (0.0..=60.0).contains(&cmd.hover_duration_s);
                if !(alt_ok && hover_ok) {
                    return NackReason::BadArgument;
                }
                self.target_alt = f64::from(cmd.target_altitude_m);
                self.hover_s = f64::from(cmd.hover_duration_s);
                self.engine_on = true;
                self.set_mode(M::Ascent);
                NackReason::None
            }
            CommandOpcode::Abort
                if matches!(
                    self.mode,
                    M::Ascent | M::Hover | M::Descent | M::Divert | M::TerminalDescent
                ) =>
            {
                self.set_mode(M::Abort);
                NackReason::None
            }
            CommandOpcode::LandAt if self.stage2.is_some() => self
                .stage2_land_at(cmd.pad_id)
                .unwrap_or(NackReason::NotImplemented),
            // Like the stage-2 fsw stub: accepted modes, but no divert guidance yet.
            CommandOpcode::LandAt if matches!(self.mode, M::Ascent | M::Hover) => {
                NackReason::NotImplemented
            }
            _ => NackReason::InvalidInMode,
        }
    }

    fn met_us(&self) -> u64 {
        self.tick() * 1000
    }

    /// Runs one 100 Hz cycle: commands, guidance, dynamics. Returns the
    /// packets sent this cycle (state on even cycles, then events).
    pub fn step(&mut self) -> Vec<Vec<u8>> {
        let met_us = self.met_us();
        if self.cycle == u64::from(BOOT_CYCLES) {
            self.event(TelemetryEvent {
                kind: EventKind::Info.into(),
                severity: Severity::Info.into(),
                code: InfoCode::BootComplete.into(),
                // Says "fake" in the events and in every recording of it.
                value: crate::view::FAKE_VEHICLE_BOOT_VALUE,
                ..Default::default()
            });
            self.set_mode(FlightMode::Idle);
        }
        while self.script.front().is_some_and(|e| e.met_us <= met_us) {
            if let Some(e) = self.script.pop_front() {
                let mut c = e.command;
                c.cmd_seq = e.cmd_seq;
                self.enqueue(c, CommandSource::Sequence);
            }
        }
        while let Some((cmd, source)) = self.queue.pop_front() {
            self.execute(cmd, source);
        }
        self.guidance();
        self.dynamics(CYCLE.as_secs_f64());
        self.stage2_nav();

        let mut out = Vec::new();
        let meta_tick = self.tick();
        if self.cycle % 2 == 0 {
            out.push(self.state_packet(meta_tick, met_us));
        }
        self.stage2_packets(meta_tick, met_us, &mut out);
        self.stage3_packets(meta_tick, met_us, &mut out);
        for _ in 0..MAX_EVENTS_PER_CYCLE {
            let Some(e) = self.pending_events.pop_front() else {
                break;
            };
            let meta = PacketMeta {
                seq_count: self.seq_event,
                tick: meta_tick,
                met_us,
            };
            self.seq_event = (self.seq_event + 1) & 0x3FFF;
            out.push(e.encode(&meta).to_vec());
        }
        self.cycle += 1;
        out
    }

    fn mass(&self) -> f64 {
        self.vehicle.dry_kg + self.propellant_kg
    }

    fn guidance(&mut self) {
        use FlightMode as M;
        // Guidance flies the base altitude, as target_altitude_m is defined.
        let alt = self.altitude();
        let target = self.target_alt;
        let divert = self.stage2_guidance();
        let vz_des = match self.mode {
            M::Divert => divert.unwrap_or(0.0),
            M::TerminalDescent => divert.unwrap_or(-0.5).min(-0.3),
            M::Ascent => {
                if (alt - target).abs() < 0.3 && self.vz.abs() < 0.3 {
                    self.hover_left = self.hover_s;
                    self.set_mode(M::Hover);
                }
                (0.8 * (target - alt)).clamp(-1.0, 4.0)
            }
            M::Hover => {
                self.hover_left -= CYCLE.as_secs_f64();
                if self.hover_left <= 0.0 {
                    self.set_mode(M::Descent);
                }
                0.8 * (target - alt)
            }
            M::Descent => -(0.4 * alt).clamp(0.4, 2.5),
            M::Abort => -(0.6 * alt).clamp(0.5, 4.0),
            _ => 0.0,
        };
        if matches!(self.mode, M::Descent | M::Abort | M::TerminalDescent)
            && alt <= 0.02
            && self.vz <= 0.0
        {
            self.engine_on = false;
            self.set_mode(M::Landed);
        }
        if self.engine_on {
            let accel = G + 2.0 * (vz_des - self.vz);
            let t = self.mass() * accel / self.vehicle.max_thrust_n;
            self.throttle = t.clamp(self.vehicle.throttle_min, 1.0);
        } else {
            self.throttle = 0.0;
        }
        // Attitude hold: gimbal against tilt and tilt rate.
        for i in 0..2 {
            let cmd = -(1.5 * self.tilt[i] + 0.8 * self.tilt_rate[i]);
            self.gimbal[i] = if self.engine_on {
                cmd.clamp(-0.122, 0.122)
            } else {
                0.0
            };
        }
    }

    fn dynamics(&mut self, dt: f64) {
        let thrust = if self.engine_on {
            self.throttle * self.vehicle.max_thrust_n
        } else {
            0.0
        };
        self.stage2_wind(dt);
        let m = self.mass();
        if thrust > 0.0 {
            self.propellant_kg =
                (self.propellant_kg - thrust / (self.vehicle.isp_s * G) * dt).max(0.0);
        }
        let on_ground = self.z <= self.pad_com_z() + 1e-6;
        let az = thrust * self.tilt[0].cos() * self.tilt[1].cos() / m - G;
        if on_ground && az <= 0.0 {
            self.z = self.pad_com_z();
            self.vz = 0.0;
        } else {
            self.vz += az * dt;
            self.z = (self.z + self.vz * dt).max(self.pad_com_z());
        }
        let airborne = self.z > self.pad_com_z() + 0.01;
        for i in 0..2 {
            // Wind gusts excite the attitude; the gimbal damps it.
            let gust = if airborne {
                0.3 * self.rng.signed()
            } else {
                0.0
            };
            let torque = if self.engine_on {
                2.0 * self.gimbal[i]
            } else {
                0.0
            };
            self.tilt_rate[i] += (torque + gust - 0.5 * self.tilt_rate[i]) * dt;
            if !airborne {
                self.tilt_rate[i] = 0.0;
                self.tilt[i] *= 0.9;
            }
            self.tilt[i] += self.tilt_rate[i] * dt;
            // Tilt pushes the vehicle sideways a little.
            let a = if thrust > 0.0 {
                thrust * self.tilt[i].sin() / m
            } else {
                0.0
            };
            self.vxy[i] = if airborne { self.vxy[i] + a * dt } else { 0.0 };
            self.xy[i] += self.vxy[i] * dt;
        }
        if airborne {
            self.spin += 0.002 * dt;
        }
    }

    fn quaternion(&self) -> [f32; 4] {
        self.quaternion_f64().map(|v| v as f32)
    }

    fn quaternion_f64(&self) -> [f64; 4] {
        // Small-angle composition: tilt about x, then y, then spin about z.
        let (hx, hy, hz) = (self.tilt[0] / 2.0, self.tilt[1] / 2.0, self.spin / 2.0);
        let (cx, sx, cy, sy, cz, sz) = (hx.cos(), hx.sin(), hy.cos(), hy.sin(), hz.cos(), hz.sin());
        // q = qx * qy * qz
        let w = cx * cy * cz - sx * sy * sz;
        let x = sx * cy * cz + cx * sy * sz;
        let y = cx * sy * cz - sx * cy * sz;
        let z = cx * cy * sz + sx * sy * cz;
        [w, x, y, z]
    }

    fn state_packet(&mut self, tick: u64, met_us: u64) -> Vec<u8> {
        let exec = 180 + (self.rng.unit() * 220.0) as u32;
        self.exec_max_us = self.exec_max_us.max(exec);
        let faults = if self.mode != FlightMode::Boot && self.propellant_kg < 40.0 {
            1u32 << (FaultCode::PropellantLow.to_repr() - 1)
        } else {
            0
        } | self.stage3_faults();
        let mut s = TelemetryState {
            mode: self.mode.into(),
            active_faults: faults,
            position_est_m: [self.xy[0] as f32, self.xy[1] as f32, self.z as f32],
            velocity_est_mps: [self.vxy[0] as f32, self.vxy[1] as f32, self.vz as f32],
            attitude_est_q: self.quaternion(),
            body_rate_est_radps: [self.tilt_rate[0] as f32, self.tilt_rate[1] as f32, 0.0],
            engine_on_cmd: self.engine_on,
            throttle_cmd: self.throttle as f32,
            gimbal_angle_cmd_rad: [self.gimbal[0] as f32, self.gimbal[1] as f32],
            mass_est_kg: self.mass() as f32,
            target_altitude_m: if matches!(self.mode, FlightMode::Ascent | FlightMode::Hover) {
                self.target_alt as f32
            } else {
                0.0
            },
            cycle_count: self.cycle as u32,
            exec_time_last_us: exec,
            exec_time_max_us: self.exec_max_us,
            overruns: 0,
            last_cmd_seq: self.last_cmd_seq,
            events_dropped: self.events_dropped,
            // Without --stage2 the navigation and guidance fields stay at
            // their defaults (NavStatus UNINITIALIZED, no divert).
            ..Default::default()
        };
        self.stage2_fill_state(&mut s);
        let meta = PacketMeta {
            seq_count: self.seq_state,
            tick,
            met_us,
        };
        self.seq_state = (self.seq_state + 1) & 0x3FFF;
        s.encode(&meta).to_vec()
    }
}

/// Link impairments for [`run`].
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct Impairments {
    /// Probability of dropping each telemetry datagram.
    pub loss: f64,
    /// Probability of holding a datagram back and sending it after the next.
    pub reorder: f64,
    /// Ignore this many uplinked command datagrams (exercises ground retry).
    pub drop_commands: u32,
    /// Drop this many uplink `CMD_ACK`/`CMD_NACK` events after executing the
    /// command (an ack lost on the downlink; exercises re-ack of retransmissions).
    pub drop_acks: u32,
    /// Seed for the impairment draws.
    pub seed: u64,
}

/// Runs the fake vehicle in real time: receives commands on `socket`, sends
/// telemetry to `telemetry_dest`. Stops after `duration` if given.
pub async fn run(
    socket: UdpSocket,
    telemetry_dest: SocketAddr,
    vehicle: FakeVehicle,
    imp: Impairments,
    duration: Option<Duration>,
) -> std::io::Result<()> {
    run_with_truth(socket, telemetry_dest, None, vehicle, imp, duration).await
}

/// As [`run`], sending `TruthState` (stage 2) to `truth_dest` without
/// impairments, like hs-sim; without a truth destination it is not sent.
pub async fn run_with_truth(
    socket: UdpSocket,
    telemetry_dest: SocketAddr,
    truth_dest: Option<SocketAddr>,
    mut vehicle: FakeVehicle,
    imp: Impairments,
    duration: Option<Duration>,
) -> std::io::Result<()> {
    let mut rng = Rng::new(imp.seed ^ 0xA5A5_5A5A);
    let mut drop_commands = imp.drop_commands;
    let mut drop_acks = imp.drop_acks;
    let mut held: Option<Vec<u8>> = None;
    let mut interval = tokio::time::interval(CYCLE);
    interval.set_missed_tick_behavior(tokio::time::MissedTickBehavior::Burst);
    let start = tokio::time::Instant::now();
    let mut buf = [0u8; hs_msgs::MAX_DATAGRAM_SIZE];
    loop {
        tokio::select! {
            _ = interval.tick() => {
                if duration.is_some_and(|d| start.elapsed() >= d) {
                    return Ok(());
                }
                for packet in vehicle.step() {
                    if hs_msgs::peek_apid(&packet) == Some(TruthState::APID) {
                        if let Some(d) = truth_dest {
                            send(&socket, &packet, d).await;
                        }
                        continue;
                    }
                    if drop_acks > 0 && is_uplink_answer(&packet) {
                        drop_acks -= 1;
                        tracing::info!("fake vehicle: dropping command answer ({drop_acks} more)");
                        continue;
                    }
                    if rng.unit() < imp.loss {
                        continue;
                    }
                    if held.is_none() && rng.unit() < imp.reorder {
                        held = Some(packet);
                        continue;
                    }
                    send(&socket, &packet, telemetry_dest).await;
                    if let Some(h) = held.take() {
                        send(&socket, &h, telemetry_dest).await;
                    }
                }
            }
            r = socket.recv_from(&mut buf) => {
                let Ok((n, _)) = r else { continue };
                if drop_commands > 0 {
                    drop_commands -= 1;
                    tracing::info!("fake vehicle: dropping command datagram ({drop_commands} more)");
                    continue;
                }
                vehicle.receive(&buf[..n]);
            }
        }
    }
}

fn is_uplink_answer(packet: &[u8]) -> bool {
    TelemetryEvent::decode(packet).is_ok_and(|(e, _)| {
        matches!(e.kind.known(), Some(EventKind::CmdAck | EventKind::CmdNack))
            && e.cmd_source == CommandSource::Uplink
    })
}

async fn send(socket: &UdpSocket, packet: &[u8], dest: SocketAddr) {
    // Fire and forget, like fsw: a missing ground station never blocks flight.
    if let Err(e) = socket.send_to(packet, dest).await {
        tracing::debug!("fake vehicle: send failed: {e}");
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use hs_msgs::{decode_any, AnyPacket};

    fn run_cycles(v: &mut FakeVehicle, n: usize) -> Vec<AnyPacket> {
        let mut out = Vec::new();
        for _ in 0..n {
            for p in v.step() {
                out.push(decode_any(&p).expect("fake emits ICD-valid packets").0);
            }
        }
        out
    }

    fn events(p: &[AnyPacket]) -> Vec<TelemetryEvent> {
        p.iter()
            .filter_map(|p| match p {
                AnyPacket::TelemetryEvent(e) => Some(*e),
                _ => None,
            })
            .collect()
    }

    fn cmd(seq: u32, opcode: CommandOpcode) -> Vec<u8> {
        Command {
            cmd_seq: seq,
            opcode,
            ..Default::default()
        }
        .encode(&PacketMeta::default())
        .to_vec()
    }

    #[test]
    fn scripted_hover_profile() {
        let mut v = FakeVehicle::new(1, hover_demo_script());
        let mut modes = vec![v.mode()];
        let mut max_alt: f64 = 0.0;
        let mut hover_alts = Vec::new();
        let mut hover_com = Vec::new();
        for _ in 0..6000 {
            for p in v.step() {
                let (p, _) = decode_any(&p).unwrap();
                if let AnyPacket::TelemetryState(s) = p {
                    let mode = s.mode.known().unwrap();
                    if modes.last() != Some(&mode) {
                        modes.push(mode);
                    }
                    if s.mode == FlightMode::Hover {
                        // Base altitude from the telemetry itself, as the ground computes it.
                        let alt = VehicleConfig::builtin().base_altitude(
                            f64::from(s.position_est_m[2]),
                            s.attitude_est_q.map(f64::from),
                        );
                        hover_alts.push(alt);
                        hover_com.push(f64::from(s.position_est_m[2]));
                    }
                }
            }
            max_alt = max_alt.max(v.altitude());
        }
        use FlightMode as M;
        assert_eq!(
            modes,
            vec![
                M::Boot,
                M::Idle,
                M::Armed,
                M::Ascent,
                M::Hover,
                M::Descent,
                M::Landed
            ]
        );
        assert!(max_alt < 21.5, "overshoot {max_alt}");
        assert!(
            hover_alts.iter().all(|a| (a - 20.0).abs() < 0.5),
            "base altitude holds 20 m"
        );
        // The CoM is com_height_above_base_m (3 m) higher.
        assert!(
            hover_com.iter().all(|z| (z - 23.0).abs() < 0.5),
            "CoM near 23 m"
        );
        // 10 s of hover at 50 Hz.
        assert!(
            (490..=510).contains(&hover_alts.len()),
            "{}",
            hover_alts.len()
        );
        assert!(
            v.altitude().abs() < 0.05,
            "landed: altitude {}",
            v.altitude()
        );
        assert!((v.com_z() - 3.0).abs() < 0.05);
    }

    #[test]
    fn state_at_50hz_with_tick_and_met() {
        let mut v = FakeVehicle::new(1, Vec::new());
        let mut states = Vec::new();
        for _ in 0..10 {
            for p in v.step() {
                if let Ok((AnyPacket::TelemetryState(_), m)) = decode_any(&p) {
                    states.push(m);
                }
            }
        }
        assert_eq!(states.len(), 5);
        assert_eq!(states[1].tick, 20);
        assert_eq!(states[1].met_us, 20_000);
        assert_eq!(states[4].seq_count, 4);
    }

    /// The dashboard and recordings cannot otherwise tell the fake from fsw.
    #[test]
    fn boot_event_says_it_is_the_fake() {
        let mut v = FakeVehicle::new(1, Vec::new());
        let e = events(&run_cycles(&mut v, 60));
        let boot = e
            .iter()
            .find(|e| e.code.known() == Some(InfoCode::BootComplete))
            .expect("boot event");
        assert!(crate::view::describe_event(boot).contains("FAKE VEHICLE"));
    }

    #[test]
    fn land_at_is_not_implemented_yet() {
        let land = |seq: u32, pad_id: u8| {
            Command {
                cmd_seq: seq,
                opcode: CommandOpcode::LandAt,
                pad_id,
                ..Default::default()
            }
            .encode(&PacketMeta::default())
        };
        let mut v = FakeVehicle::new(1, Vec::new());
        run_cycles(&mut v, 60);
        v.receive(&land(1, 2));
        let e = events(&run_cycles(&mut v, 1));
        assert_eq!(e[0].nack_reason, NackReason::InvalidInMode, "not airborne");
        v.receive(&land(2, 0));
        let e = events(&run_cycles(&mut v, 1));
        assert_eq!(e[0].nack_reason, NackReason::BadArgument, "no pad");
        v.receive(&cmd(3, CommandOpcode::Arm));
        let launch = Command {
            cmd_seq: 4,
            opcode: CommandOpcode::Launch,
            target_altitude_m: 20.0,
            hover_duration_s: 10.0,
            ..Default::default()
        };
        v.receive(&launch.encode(&PacketMeta::default()));
        run_cycles(&mut v, 10);
        assert_eq!(v.mode(), FlightMode::Ascent);
        v.receive(&land(5, 2));
        let e = events(&run_cycles(&mut v, 1));
        assert_eq!(e[0].nack_reason, NackReason::NotImplemented);
        assert_eq!(v.mode(), FlightMode::Ascent);
    }

    #[test]
    fn command_rules() {
        let mut v = FakeVehicle::new(1, Vec::new());
        run_cycles(&mut v, 60); // through BOOT
        assert_eq!(v.mode(), FlightMode::Idle);

        v.receive(&cmd(1, CommandOpcode::Disarm));
        let e = events(&run_cycles(&mut v, 1));
        assert_eq!(e[0].kind, EventKind::CmdNack);
        assert_eq!(e[0].nack_reason, NackReason::InvalidInMode);

        v.receive(&cmd(2, CommandOpcode::Arm));
        let e = events(&run_cycles(&mut v, 1));
        assert_eq!(e.len(), 2, "mode change + ack");
        assert_eq!(e[0].kind, EventKind::ModeChange);
        assert_eq!(e[1].kind, EventKind::CmdAck);
        assert_eq!(e[1].cmd_seq, 2);
        assert_eq!(v.mode(), FlightMode::Armed);

        // Retransmission: re-ack, no second execution.
        v.receive(&cmd(2, CommandOpcode::Arm));
        let e = events(&run_cycles(&mut v, 1));
        assert_eq!(e.len(), 1);
        assert_eq!(e[0].kind, EventKind::CmdAck);

        v.receive(&cmd(1, CommandOpcode::Noop));
        let e = events(&run_cycles(&mut v, 1));
        assert_eq!(e[0].nack_reason, NackReason::StaleSequence);

        let bad = Command {
            cmd_seq: 3,
            opcode: CommandOpcode::Launch,
            target_altitude_m: 80.0,
            hover_duration_s: 1.0,
            ..Default::default()
        };
        v.receive(&bad.encode(&PacketMeta::default()));
        let e = events(&run_cycles(&mut v, 1));
        assert_eq!(e[0].nack_reason, NackReason::BadArgument);

        let mut corrupt = cmd(4, CommandOpcode::Abort);
        corrupt[30] ^= 1;
        assert!(!v.receive(&corrupt), "bad CRC dropped without nack");
        assert!(events(&run_cycles(&mut v, 1)).is_empty());
    }

    #[test]
    fn queue_overflow_nacks() {
        let mut v = FakeVehicle::new(1, Vec::new());
        run_cycles(&mut v, 60);
        for i in 0..10 {
            v.receive(&cmd(10 + i, CommandOpcode::Noop));
        }
        let mut e = events(&run_cycles(&mut v, 3));
        e.sort_by_key(|e| e.cmd_seq);
        let full = e
            .iter()
            .filter(|e| e.nack_reason == NackReason::QueueFull)
            .count();
        assert_eq!(full, 2);
    }

    #[test]
    fn deterministic_for_a_seed() {
        let a: Vec<_> = {
            let mut v = FakeVehicle::new(7, hover_demo_script());
            (0..800).flat_map(|_| v.step()).collect()
        };
        let b: Vec<_> = {
            let mut v = FakeVehicle::new(7, hover_demo_script());
            (0..800).flat_map(|_| v.step()).collect()
        };
        assert_eq!(a, b);
    }
}
