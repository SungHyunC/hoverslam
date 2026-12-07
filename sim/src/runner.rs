//! The run loop shared by every mode, the truth CSV log and the run summary.
//!
//! ```text
//! for each tick n:
//!     if n % 10 == 0:  frame = sensors(n); cmd = flight_computer.cycle(frame); sim.command(cmd)
//!     sim.step()       # n -> n+1, zero-order hold on the command
//!     log / TruthState at their rates
//! ```
//!
//! Standalone and lockstep runs differ only in the [`FlightComputer`], so a
//! lockstep run is as deterministic as a standalone one: the trajectory is a
//! pure function of (vehicle, scenario, seed, command sequence).

use std::io::Write;
use std::sync::atomic::{AtomicBool, Ordering};
use std::time::{Duration, Instant};

use hs_msgs::ShutdownReason;
use serde::Serialize;

use crate::config::VehicleConfig;
use crate::control::{CycleError, FlightComputer};
use crate::dispersion::Draw;
use crate::lockstep::{encode_sensor_frame, next, FswReport, LinkStats, Pacing, TruthSender};
use crate::monitor::{FlightStats, LossKind, PhysicsEnd, Touchdown};
use crate::scenario::Scenario;
use crate::sim::{Simulation, Truth, DT};
use crate::{FSW_RATE_DIVIDER, PHYSICS_RATE_HZ};

/// `TruthState` is sent every this many ticks (50 Hz).
pub const TRUTH_STATE_DIVIDER: u64 = 20;

/// How a run ended.
#[derive(Debug, Clone, PartialEq, Serialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum EndReason {
    /// Landed and settled.
    Landed,
    /// Duration limit reached.
    DurationReached,
    /// Operator stop (Ctrl-C).
    Operator,
    /// Flight software stopped answering.
    FswTimeout {
        /// Unanswered frame.
        tick: u64,
    },
    /// Vehicle lost.
    VehicleLost {
        /// Classification.
        loss: LossKind,
        /// Detail.
        detail: String,
    },
    /// Internal error (socket failure and similar).
    SimError {
        /// Detail.
        detail: String,
    },
}

impl EndReason {
    /// `SimShutdown` reason for this ending.
    pub fn shutdown_reason(&self) -> ShutdownReason {
        match self {
            Self::Landed | Self::DurationReached => ShutdownReason::Complete,
            Self::Operator => ShutdownReason::Operator,
            Self::FswTimeout { .. } => ShutdownReason::FswTimeout,
            Self::VehicleLost { .. } => ShutdownReason::VehicleLost,
            Self::SimError { .. } => ShutdownReason::SimError,
        }
    }

    /// Process exit code (docs/icd.md, section 6.6).
    pub fn exit_code(&self) -> i32 {
        match self.shutdown_reason() {
            ShutdownReason::Complete | ShutdownReason::Operator => 0,
            ShutdownReason::FswTimeout => 4,
            ShutdownReason::VehicleLost => 6,
            ShutdownReason::SimError => 1,
        }
    }
}

/// Receives every `SensorFrame` packet of a run (`--record-sensors`).
pub trait SensorSink {
    /// Records one encoded packet, the bytes of its first transmission.
    fn record(&mut self, packet: &[u8]) -> std::io::Result<()>;
}

impl<W: Write> SensorSink for hs_sensorlog::SensorLogWriter<W> {
    fn record(&mut self, packet: &[u8]) -> std::io::Result<()> {
        self.write_packet(packet)
    }
}

/// Run options that are not part of the scenario.
pub struct RunOptions<'a> {
    /// Seed for this run.
    pub seed: u64,
    /// Pacing (standalone runs; a lockstep link paces itself).
    pub pacing: Pacing,
    /// Truth CSV destination, if any.
    pub truth_log: Option<&'a mut dyn Write>,
    /// `TruthState` UDP sender, if any.
    pub truth_udp: Option<&'a mut TruthSender>,
    /// Set from a Ctrl-C handler to stop the run.
    pub stop: Option<&'a AtomicBool>,
    /// Sensor replay log, if any (docs/nav.md section 10.1).
    pub sensor_log: Option<&'a mut dyn SensorSink>,
}

impl std::fmt::Debug for RunOptions<'_> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("RunOptions")
            .field("seed", &self.seed)
            .field("pacing", &self.pacing)
            .field("truth_log", &self.truth_log.is_some())
            .field("truth_udp", &self.truth_udp.is_some())
            .field("stop", &self.stop)
            .field("sensor_log", &self.sensor_log.is_some())
            .finish()
    }
}

/// Raw result of [`run`].
#[derive(Debug)]
pub struct RunOutcome {
    /// Ending.
    pub end: EndReason,
    /// The simulation at the end of the run.
    pub sim: Simulation,
    /// Wall-clock time of the loop.
    pub wall: Duration,
}

/// Columns of the truth CSV.
pub const TRUTH_CSV_HEADER: &str =
    "tick,met_s,pos_x_m,pos_y_m,pos_z_m,vel_x_mps,vel_y_mps,vel_z_mps,\
q_w,q_x,q_y,q_z,rate_x_radps,rate_y_radps,rate_z_radps,mass_kg,thrust_n,throttle,\
engine_on_cmd,throttle_cmd,gimbal_x_rad,gimbal_y_rad,gimbal_cmd_x_rad,gimbal_cmd_y_rad,\
wind_x_mps,wind_y_mps,wind_z_mps,altitude_m,tilt_rad,legs_in_contact,mode";

fn write_truth_row(w: &mut dyn Write, t: &Truth) -> std::io::Result<()> {
    let s = &t.state;
    // `{}` prints the shortest string that round-trips the f64 exactly, so
    // the CSV is lossless and byte-identical for identical runs.
    writeln!(
        w,
        "{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{}",
        t.tick,
        t.met_s(),
        s.pos.x,
        s.pos.y,
        s.pos.z,
        s.vel.x,
        s.vel.y,
        s.vel.z,
        s.q.w,
        s.q.x,
        s.q.y,
        s.q.z,
        s.omega.x,
        s.omega.y,
        s.omega.z,
        s.mass,
        t.thrust_n,
        t.throttle,
        u8::from(t.engine_on_cmd),
        t.throttle_cmd,
        t.gimbal[0],
        t.gimbal[1],
        t.gimbal_cmd[0],
        t.gimbal_cmd[1],
        t.wind.x,
        t.wind.y,
        t.wind.z,
        t.altitude_m,
        t.tilt_rad,
        t.legs_in_contact,
        t.mode as u8
    )
}

/// Runs a scenario to its end with `fc` flying the vehicle.
pub fn run(
    vehicle: &VehicleConfig,
    scenario: &Scenario,
    fc: &mut dyn FlightComputer,
    mut opts: RunOptions<'_>,
) -> RunOutcome {
    let mut sim = Simulation::new(vehicle, scenario, opts.seed);
    let log_every = match scenario.output.truth_log_hz {
        0 => None,
        hz => Some(u64::from(PHYSICS_RATE_HZ / hz)),
    };
    if let Some(w) = opts.truth_log.as_deref_mut() {
        if let Err(e) = writeln!(w, "{TRUTH_CSV_HEADER}") {
            return RunOutcome {
                end: EndReason::SimError {
                    detail: format!("writing truth log: {e}"),
                },
                sim,
                wall: Duration::ZERO,
            };
        }
    }

    let divider = u64::from(FSW_RATE_DIVIDER);
    // Same counter as the lockstep link's, so logged frames match the sent bytes.
    let mut frame_seq: u16 = 0;
    let start = Instant::now();
    let emit = |sim: &Simulation, opts: &mut RunOptions<'_>| -> std::io::Result<()> {
        let tick = sim.tick();
        if let (Some(every), Some(w)) = (log_every, opts.truth_log.as_deref_mut()) {
            if tick % every == 0 {
                write_truth_row(w, &sim.truth())?;
            }
        }
        if let Some(tx) = opts.truth_udp.as_deref_mut() {
            if tick % TRUTH_STATE_DIVIDER == 0 {
                tx.send(&sim.truth());
            }
        }
        Ok(())
    };

    let end = 'run: loop {
        if let Err(e) = emit(&sim, &mut opts) {
            break 'run EndReason::SimError {
                detail: format!("writing truth log: {e}"),
            };
        }
        if let Some(end) = sim.end() {
            break 'run match end.clone() {
                PhysicsEnd::Landed => EndReason::Landed,
                PhysicsEnd::DurationReached => EndReason::DurationReached,
                PhysicsEnd::Lost { loss, detail } => EndReason::VehicleLost { loss, detail },
            };
        }
        if sim.tick() % divider == 0 {
            if opts.stop.is_some_and(|s| s.load(Ordering::Relaxed)) {
                break 'run EndReason::Operator;
            }
            if opts.pacing == Pacing::Realtime {
                let due = start + Duration::from_secs_f64(sim.tick() as f64 * DT);
                let now = Instant::now();
                if due > now {
                    std::thread::sleep(due - now);
                }
            }
            let frame = sim.sensor_frame();
            let seq = next(&mut frame_seq);
            if let Some(log) = opts.sensor_log.as_deref_mut() {
                if let Err(e) = log.record(&encode_sensor_frame(seq, sim.tick(), &frame)) {
                    break 'run EndReason::SimError {
                        detail: format!("writing sensor log: {e}"),
                    };
                }
            }
            let truth = sim.truth();
            match fc.cycle(&frame, &truth) {
                Ok(cmd) => sim.command(cmd),
                Err(CycleError::FswTimeout { tick }) => break 'run EndReason::FswTimeout { tick },
                Err(CycleError::Io(e)) => {
                    break 'run EndReason::SimError {
                        detail: format!("lockstep socket: {e}"),
                    }
                }
            }
        }
        sim.step();
    };
    if let Some(w) = opts.truth_log.as_deref_mut() {
        if let Err(e) = w.flush() {
            return RunOutcome {
                end: EndReason::SimError {
                    detail: format!("flushing truth log: {e}"),
                },
                sim,
                wall: start.elapsed(),
            };
        }
    }
    RunOutcome {
        end,
        sim,
        wall: start.elapsed(),
    }
}

/// Pass/fail flags.
#[derive(Debug, Clone, Serialize)]
pub struct PassFlags {
    /// The vehicle was not lost and the run was not aborted by an error.
    pub vehicle_intact: bool,
    /// At least one touchdown happened and every touchdown (bounces and hops
    /// included) was within the `[landing]` limits.
    pub touchdown_ok: bool,
    /// Touchdown within `[pass] max_landing_position_error_m` of the pad center.
    pub landing_position_ok: bool,
    /// If the mission has a hover (`hover_duration_s > 0`): HOVER was
    /// reported long enough to cover the commanded hover duration (after the
    /// `hover_settle_s` transient, within one fsw cycle) and the settled
    /// hover error stayed within `[pass] max_hover_altitude_error_m`.
    /// Always true for missions without a hover.
    pub hover_ok: bool,
    /// Every flag above (with `require_landing`).
    pub pass: bool,
}

/// The run summary (`summary.json`).
#[derive(Debug, Clone, Serialize)]
pub struct Summary {
    /// Scenario name.
    pub scenario: String,
    /// Seed.
    pub seed: u64,
    /// `standalone-builtin`, `standalone-script` or `lockstep`.
    pub mode: String,
    /// Pacing.
    pub pacing: Pacing,
    /// Ending.
    pub end: EndReason,
    /// Exit code the process returns.
    pub exit_code: i32,
    /// Final tick.
    pub final_tick: u64,
    /// Simulated time [s].
    pub sim_time_s: f64,
    /// Wall-clock time of the run loop [s].
    pub wall_time_s: f64,
    /// Simulated seconds per wall-clock second.
    pub speed_factor: f64,
    /// Hover target altitude (base height above the pad) [m].
    pub target_altitude_m: f64,
    /// Flight statistics.
    pub flight: FlightStats,
    /// Assessment of the latest touchdown (the failing one, if any).
    pub touchdown: Option<Touchdown>,
    /// Touchdowns, bounces and hops included.
    pub touchdown_count: u32,
    /// Time with `ActuatorCommand.mode == HOVER` [s].
    pub hover_time_s: f64,
    /// Propellant used [kg].
    pub propellant_used_kg: f64,
    /// Propellant left [kg].
    pub propellant_remaining_kg: f64,
    /// Commands clamped by the plant (throttle, gimbal axes).
    pub clamped_throttle_commands: u64,
    /// Gimbal axis commands clamped.
    pub clamped_gimbal_commands: u64,
    /// Lockstep link statistics (lockstep runs only).
    pub link: Option<LinkStats>,
    /// fsw's shutdown report (lockstep runs only, if it acked).
    pub fsw: Option<FswReport>,
    /// Dispersion draw of this run (`null` when `[dispersions]` is off).
    pub dispersions: Option<Draw>,
    /// Pass/fail.
    pub pass: PassFlags,
}

/// Hover verdict from the HOVER sample counts (ticks, all and after the
/// settling transient) and the largest settled error.
fn hover_ok(
    scenario: &Scenario,
    all_samples: u64,
    settled_samples: u64,
    max_abs_error_m: f64,
) -> bool {
    let m = &scenario.mission;
    if m.hover_duration_s <= 0.0 {
        return true;
    }
    // Settled window the mission asks for, minus one fsw cycle of slack for
    // the frame on which the mode switches.
    let required_s = (m.hover_duration_s - scenario.pass.hover_settle_s).max(0.0);
    let required_ticks = (required_s / DT).round() as u64;
    let slack = u64::from(FSW_RATE_DIVIDER);
    all_samples > 0
        && settled_samples + slack >= required_ticks
        && max_abs_error_m <= scenario.pass.max_hover_altitude_error_m
}

/// Builds the summary of a finished run.
pub fn summarize(
    scenario: &Scenario,
    out: &RunOutcome,
    seed: u64,
    mode: &str,
    pacing: Pacing,
    link: Option<LinkStats>,
    fsw: Option<FswReport>,
) -> Summary {
    let sim = &out.sim;
    let mon = sim.monitor();
    let sim_time = sim.tick() as f64 * DT;
    let wall = out.wall.as_secs_f64();
    let p = &scenario.pass;
    let intact = !matches!(
        out.end,
        EndReason::VehicleLost { .. } | EndReason::SimError { .. }
    );
    let touchdown_ok = mon.touchdown.is_some_and(|t| t.ok());
    let landing_position_ok = mon
        .touchdown
        .is_some_and(|t| t.position_error_m <= p.max_landing_position_error_m);
    let hover = &mon.stats.hover_error_settled;
    let hover_time_s = mon.stats.hover_error_all.samples as f64 * DT;
    let hover_ok = hover_ok(
        scenario,
        mon.stats.hover_error_all.samples,
        hover.samples,
        hover.max_abs_m,
    );
    let landed_ok = !p.require_landing || (touchdown_ok && landing_position_ok);
    let pass = intact && hover_ok && landed_ok && !matches!(out.end, EndReason::FswTimeout { .. });
    Summary {
        scenario: scenario.scenario.name.clone(),
        seed,
        mode: mode.to_owned(),
        pacing,
        exit_code: out.end.exit_code(),
        end: out.end.clone(),
        final_tick: sim.tick(),
        sim_time_s: sim_time,
        wall_time_s: wall,
        speed_factor: if wall > 0.0 {
            sim_time / wall
        } else {
            f64::INFINITY
        },
        target_altitude_m: scenario.mission.target_altitude_m,
        flight: mon.stats.clone(),
        touchdown: mon.touchdown,
        touchdown_count: mon.touchdown_count,
        hover_time_s,
        propellant_used_kg: sim.propellant_used_kg(),
        propellant_remaining_kg: sim.propellant_kg(),
        clamped_throttle_commands: sim.engine().clamps.throttle,
        clamped_gimbal_commands: sim.engine().clamps.gimbal,
        link,
        fsw,
        dispersions: sim.dispersion().copied(),
        pass: PassFlags {
            vehicle_intact: intact,
            touchdown_ok,
            landing_position_ok,
            hover_ok,
            pass,
        },
    }
}
