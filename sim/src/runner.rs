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
use crate::monitor::{FlightStats, LossKind, PhysicsEnd, Touchdown, TouchdownEnvelope};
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
    /// The engine was lit but the vehicle never flew (an abort before or at
    /// liftoff): at rest on the ground with the engine off for the settle
    /// time. No touchdown; every contact after liftoff is in
    /// `Summary::pad_contacts`, judged against the touchdown limits.
    SettledOnPad,
    /// Duration limit reached.
    DurationReached,
    /// Operator stop (Ctrl-C).
    Operator,
    /// Flight software stopped answering.
    FswTimeout {
        /// Unanswered frame.
        tick: u64,
    },
    /// As-fast-as-possible pacing: fsw did not answer after all
    /// retransmissions. A tool error, never a flight outcome (docs/icd.md 6.3).
    HostStall {
        /// Unanswered frame.
        tick: u64,
        /// Wall time from the first transmission to giving up [ms].
        waited_ms: u64,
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
            Self::Landed | Self::SettledOnPad | Self::DurationReached => ShutdownReason::Complete,
            Self::Operator => ShutdownReason::Operator,
            Self::FswTimeout { .. } => ShutdownReason::FswTimeout,
            Self::VehicleLost { .. } => ShutdownReason::VehicleLost,
            Self::SimError { .. } | Self::HostStall { .. } => ShutdownReason::SimError,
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
    /// Render export CSV destination, if any ([`crate::render_export`]): one
    /// row per truth CSV row, read-only, so the run is the same without it.
    pub render_log: Option<&'a mut dyn Write>,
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
            .field("render_log", &self.render_log.is_some())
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
    if let Some(w) = opts.render_log.as_deref_mut() {
        let header = crate::render_export::header(sim.plant().legs().len());
        if let Err(e) = writeln!(w, "{header}") {
            return RunOutcome {
                end: EndReason::SimError {
                    detail: format!("writing render log: {e}"),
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
        if let (Some(every), Some(w)) = (log_every, opts.render_log.as_deref_mut()) {
            if tick % every == 0 {
                crate::render_export::write_row(w, sim)?;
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
                PhysicsEnd::SettledOnPad => EndReason::SettledOnPad,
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
                Err(CycleError::HostStall { tick, waited_ms }) => {
                    break 'run EndReason::HostStall { tick, waited_ms }
                }
                Err(CycleError::Io(e)) => {
                    break 'run EndReason::SimError {
                        detail: format!("lockstep socket: {e}"),
                    }
                }
            }
        }
        sim.step();
    };
    if let Some(w) = opts.render_log.as_deref_mut() {
        if let Err(e) = w.flush() {
            return RunOutcome {
                end: EndReason::SimError {
                    detail: format!("flushing render log: {e}"),
                },
                sim,
                wall: start.elapsed(),
            };
        }
    }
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

/// Limits of the precision-landing score, `[pass.landing]` with the
/// `vehicle.toml` `[landing]` defaults filled in.
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct ScoreLimits {
    /// Largest miss distance from the target pad center [m].
    pub max_miss_distance_m: f64,
    /// Largest touchdown vertical speed [m/s].
    pub max_vertical_speed_mps: f64,
    /// Largest touchdown lateral speed [m/s].
    pub max_lateral_speed_mps: f64,
    /// Largest touchdown tilt [rad].
    pub max_tilt_rad: f64,
    /// Least propellant left [kg].
    pub min_propellant_remaining_kg: f64,
}

/// Precision-landing score of the run against the mission's target pad
/// (the launch pad unless the mission lands elsewhere). Computed for every
/// run; it enters the verdict only when the scenario has `[pass.landing]`.
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct LandingScore {
    /// Target pad id (site file).
    pub target_pad_id: u8,
    /// Target pad name.
    pub target_pad_name: String,
    /// Target pad center, world [m].
    pub target_pad_position_m: [f64; 3],
    /// Landing-zone radius of the target pad [m].
    pub landing_zone_radius_m: f64,
    /// Base-center horizontal position at the latest touchdown, world [m].
    pub touchdown_position_m: Option<[f64; 2]>,
    /// Horizontal distance of the base center from the target pad center at
    /// the latest touchdown [m].
    pub miss_distance_m: Option<f64>,
    /// Touchdown inside the target pad's landing zone.
    pub in_landing_zone: bool,
    /// Touchdown vertical speed, the largest over every touchdown [m/s].
    pub vertical_speed_mps: Option<f64>,
    /// Touchdown lateral speed, the largest over every touchdown [m/s].
    pub lateral_speed_mps: Option<f64>,
    /// Touchdown tilt, the largest over every touchdown [rad].
    pub tilt_rad: Option<f64>,
    /// Propellant left at the end of the run [kg] (the engine is off after
    /// touchdown, so this is the propellant left at touchdown).
    pub propellant_remaining_kg: f64,
    /// Limits the score is checked against.
    pub limits: ScoreLimits,
    /// The limits come from `[pass.landing]` and the score enters the verdict.
    pub scored: bool,
    /// Miss distance within the limit.
    pub miss_ok: bool,
    /// Vertical speed within the limit.
    pub vertical_ok: bool,
    /// Lateral speed within the limit.
    pub lateral_ok: bool,
    /// Tilt within the limit.
    pub tilt_ok: bool,
    /// Propellant left at or above the limit.
    pub propellant_ok: bool,
    /// A touchdown happened and every check above passed.
    pub ok: bool,
}

/// Scores the latest touchdown against the target pad.
pub fn landing_score(scenario: &Scenario, sim: &Simulation) -> LandingScore {
    let mon = sim.monitor();
    let pad = scenario.target_pad();
    let given = scenario.pass.landing;
    let l = given.unwrap_or_default();
    let (v_max, lat_max, tilt_max) = mon.touchdown_limits();
    let limits = ScoreLimits {
        max_miss_distance_m: l.max_miss_distance_m,
        max_vertical_speed_mps: l.max_vertical_speed_mps.unwrap_or(v_max),
        max_lateral_speed_mps: l.max_lateral_speed_mps.unwrap_or(lat_max),
        max_tilt_rad: l.max_tilt_rad.unwrap_or(tilt_max),
        min_propellant_remaining_kg: l.min_propellant_remaining_kg,
    };
    // The miss is where the vehicle came to rest (the latest touchdown); the
    // speeds and the tilt are the largest over every touchdown (each on its
    // own, the envelope; every limit bounds one quantity), so a hop cannot
    // hide a harder first contact.
    let td = mon.touchdown;
    let worst = mon.touchdown_envelope;
    let propellant = sim.propellant_kg();
    let within = |v: Option<f64>, max: f64| v.is_some_and(|v| v <= max);
    let miss = td.map(|t| t.position_error_m);
    let vertical = worst.map(|t| t.vertical_speed_mps);
    let lateral = worst.map(|t| t.lateral_speed_mps);
    let tilt = worst.map(|t| t.tilt_rad);
    let miss_ok = within(miss, limits.max_miss_distance_m);
    let vertical_ok = within(vertical, limits.max_vertical_speed_mps);
    let lateral_ok = within(lateral, limits.max_lateral_speed_mps);
    let tilt_ok = within(tilt, limits.max_tilt_rad);
    let propellant_ok = propellant >= limits.min_propellant_remaining_kg;
    LandingScore {
        target_pad_id: pad.id,
        target_pad_name: pad.name.clone(),
        target_pad_position_m: pad.position_m,
        landing_zone_radius_m: pad.landing_zone_radius_m,
        touchdown_position_m: td.map(|t| t.position_m),
        miss_distance_m: miss,
        in_landing_zone: within(miss, pad.landing_zone_radius_m),
        vertical_speed_mps: vertical,
        lateral_speed_mps: lateral,
        tilt_rad: tilt,
        propellant_remaining_kg: propellant,
        limits,
        scored: given.is_some(),
        miss_ok,
        vertical_ok,
        lateral_ok,
        tilt_ok,
        propellant_ok,
        ok: miss_ok && vertical_ok && lateral_ok && tilt_ok && propellant_ok,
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
    /// Touchdown within `[pass] max_landing_position_error_m` (default: the
    /// pad's landing zone radius) of the target pad center.
    pub landing_position_ok: bool,
    /// If the mission has a hover (`hover_duration_s > 0`): HOVER was
    /// reported long enough to cover the commanded hover duration (after the
    /// `hover_settle_s` transient, within one fsw cycle) and the settled
    /// hover error stayed within `[pass] max_hover_altitude_error_m`.
    /// Always true for missions without a hover.
    pub hover_ok: bool,
    /// The precision-landing score passed (`landing.ok`); always true when
    /// the scenario has no `[pass.landing]`.
    pub precision_landing_ok: bool,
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
    /// Sensor-noise salt (`[sensors] noise_salt`); absent when 0.
    #[serde(skip_serializing_if = "is_zero")]
    pub sensor_noise_salt: u64,
    /// `standalone-builtin`, `standalone-script` or `lockstep`.
    pub mode: String,
    /// What flew the vehicle and on what it fed back:
    /// `builtin-truth-feedback` (the built-in controller reads the true
    /// state, mass and thrust, so sensor noise and the sensor-bias
    /// dispersions do not affect the flight), `script-open-loop`, or
    /// `fsw-sensor-feedback` (flight software on the sensor frames).
    pub controller: String,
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
    /// Every touchdown of the run, in order (bounces and hops included).
    pub touchdowns: Vec<Touchdown>,
    /// The largest vertical speed, lateral speed and tilt over every
    /// touchdown, each on its own: possibly from different contacts.
    pub touchdown_envelope: Option<TouchdownEnvelope>,
    /// Touchdowns, bounces and hops included.
    pub touchdown_count: u32,
    /// Contacts after liftoff before the vehicle flew (`Monitor::pad_contacts`),
    /// each judged against the touchdown limits; absent when there were none.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub pad_contacts: Vec<Touchdown>,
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
    /// Precision-landing score against the target pad.
    pub landing: LandingScore,
    /// Dispersion draw of this run (`null` when `[dispersions]` is off).
    pub dispersions: Option<Draw>,
    /// The scenario's sensor faults with their onsets (absent when the
    /// scenario has none).
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub faults: Vec<crate::faults::FaultRecord>,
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
    if m.has_land_at() {
        // LAND_AT ends the hover when it comes, so only the error counts.
        return all_samples > 0 && max_abs_error_m <= scenario.pass.max_hover_altitude_error_m;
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

/// `Summary::controller` for a run mode.
pub fn controller_kind(mode: &str) -> &'static str {
    match mode {
        "standalone-builtin" => "builtin-truth-feedback",
        "standalone-script" => "script-open-loop",
        _ => "fsw-sensor-feedback",
    }
}

#[allow(clippy::trivially_copy_pass_by_ref)] // serde passes a reference
fn is_zero(v: &u64) -> bool {
    *v == 0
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
        .is_some_and(|t| t.position_error_m <= scenario.landing_position_limit_m());
    let hover = &mon.stats.hover_error_settled;
    let hover_time_s = mon.stats.hover_error_all.samples as f64 * DT;
    let hover_ok = hover_ok(
        scenario,
        mon.stats.hover_error_all.samples,
        hover.samples,
        hover.max_abs_m,
    );
    let landing = landing_score(scenario, sim);
    let precision_landing_ok = !landing.scored || landing.ok;
    let landed_ok = !p.require_landing || (touchdown_ok && landing_position_ok);
    let pass = intact
        && hover_ok
        && landed_ok
        && precision_landing_ok
        && !matches!(
            out.end,
            EndReason::FswTimeout { .. } | EndReason::HostStall { .. }
        );
    Summary {
        scenario: scenario.scenario.name.clone(),
        seed,
        sensor_noise_salt: scenario.sensors.noise_salt,
        mode: mode.to_owned(),
        controller: controller_kind(mode).to_owned(),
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
        touchdowns: mon.touchdowns.clone(),
        touchdown_envelope: mon.touchdown_envelope,
        touchdown_count: mon.touchdown_count,
        pad_contacts: mon.pad_contacts.clone(),
        hover_time_s,
        propellant_used_kg: sim.propellant_used_kg(),
        propellant_remaining_kg: sim.propellant_kg(),
        clamped_throttle_commands: sim.engine().clamps.throttle,
        clamped_gimbal_commands: sim.engine().clamps.gimbal,
        link,
        fsw,
        landing,
        dispersions: sim.dispersion().copied(),
        faults: sim.faults().records(),
        pass: PassFlags {
            vehicle_intact: intact,
            touchdown_ok,
            landing_position_ok,
            hover_ok,
            precision_landing_ok,
            pass,
        },
    }
}
