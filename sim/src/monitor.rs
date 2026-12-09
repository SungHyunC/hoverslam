//! Flight-phase monitor: liftoff, touchdown assessment, crash, tip-over and
//! out-of-bounds detection, the "landed and settled" end condition, and the
//! running statistics that go into the run summary.

use hs_msgs::FlightMode;
use serde::Serialize;

use crate::config::VehicleConfig;
use crate::dynamics::Loads;
use crate::math::{hypot2, Vec3};
use crate::scenario::Scenario;

/// Consecutive ticks without leg contact that count as liftoff.
const LIFTOFF_TICKS: u32 = 50;
/// Height of the base centre above `[contact] max_compression_m` that the
/// vehicle must reach after liftoff before a leg contact counts as a
/// touchdown [m]. A leg that scuffs the pad while the thrust builds up (the
/// legs unload one by one and the vehicle rocks) is not a landing: one did
/// 2 ms after the 50 contact-free liftoff ticks, with the base 3 cm up.
const ARM_MARGIN_M: f64 = 0.15;
/// Consecutive ticks without leg contact after a touchdown that count as a
/// bounce or hop: the next contact is assessed as a new touchdown. Short
/// enough to catch any real bounce, long enough to ignore contact chatter.
const REARM_TICKS: u32 = 10;
/// Speed below which a landed vehicle counts as settled [m/s].
const SETTLED_SPEED_MPS: f64 = 0.05;
/// Body rate below which a landed vehicle counts as settled [rad/s].
const SETTLED_RATE_RADPS: f64 = 0.02;
/// Thrust fraction below which the engine counts as off for settling.
const SETTLED_THRUST_FRACTION: f64 = 0.01;

/// Touchdown assessment, taken at each leg contact after the vehicle has
/// flown (the first, and each one after a bounce or hop).
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct Touchdown {
    /// Tick of first leg contact.
    pub tick: u64,
    /// Mission elapsed time [s].
    pub met_s: f64,
    /// Downward CoM speed just before contact [m/s] (positive = descending).
    pub vertical_speed_mps: f64,
    /// Horizontal CoM speed [m/s].
    pub lateral_speed_mps: f64,
    /// Tilt from vertical [rad].
    pub tilt_rad: f64,
    /// Base-center horizontal position at contact, world [m].
    pub position_m: [f64; 2],
    /// Horizontal distance of the base center from the target pad center [m]
    /// (the launch pad unless the mission lands elsewhere).
    pub position_error_m: f64,
    /// Vertical speed within `[landing] max_touchdown_speed_mps`.
    pub vertical_ok: bool,
    /// Lateral speed within `[landing] max_touchdown_lateral_mps`.
    pub lateral_ok: bool,
    /// Tilt within `[landing] max_touchdown_tilt_rad`.
    pub tilt_ok: bool,
}

impl Touchdown {
    /// All landing limits met.
    pub fn ok(&self) -> bool {
        self.vertical_ok && self.lateral_ok && self.tilt_ok
    }
}

/// The envelope of every touchdown of a run (bounces and hops included):
/// each field is the largest of that quantity over the touchdowns, **possibly
/// from different contacts** (a hop's first contact may set the vertical
/// speed and its second the lateral speed). Every `vehicle.toml` limit is a
/// bound on one quantity, so the envelope within the limits means every
/// contact within every limit, and a hop cannot hide a harder first contact
/// behind a softer last one. A criterion that couples the quantities must
/// be evaluated per contact (`Summary::touchdowns`) instead.
#[derive(Debug, Clone, Copy, PartialEq, Serialize)]
pub struct TouchdownEnvelope {
    /// Largest downward CoM speed just before a contact [m/s].
    pub vertical_speed_mps: f64,
    /// Largest horizontal CoM speed at a contact [m/s].
    pub lateral_speed_mps: f64,
    /// Largest tilt at a contact [rad].
    pub tilt_rad: f64,
}

impl TouchdownEnvelope {
    fn add(worst: Option<Self>, td: &Touchdown) -> Self {
        let w = worst.unwrap_or(Self {
            vertical_speed_mps: td.vertical_speed_mps,
            lateral_speed_mps: td.lateral_speed_mps,
            tilt_rad: td.tilt_rad,
        });
        Self {
            vertical_speed_mps: w.vertical_speed_mps.max(td.vertical_speed_mps),
            lateral_speed_mps: w.lateral_speed_mps.max(td.lateral_speed_mps),
            tilt_rad: w.tilt_rad.max(td.tilt_rad),
        }
    }
}

/// How the vehicle was lost.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum LossKind {
    /// Touchdown outside the `[landing]` limits.
    HardTouchdown,
    /// Tilted past the tip-over angle while on the ground.
    TipOver,
    /// Leg compression beyond the gear's limit.
    GearFailure,
    /// The nose touched the ground.
    BodyStrike,
    /// Left the allowed flight volume.
    OutOfBounds,
    /// The state became NaN or infinite.
    NonFinite,
}

/// Why the physics ended the run (link and operator endings are handled by the runner).
#[derive(Debug, Clone, PartialEq, Serialize)]
#[serde(tag = "kind", rename_all = "snake_case")]
pub enum PhysicsEnd {
    /// Landed and settled for the settle time.
    Landed,
    /// The engine was lit, but the vehicle never flew (it stayed on the pad, or
    /// rose less than `ARM_MARGIN_M` and came back): at rest on the ground
    /// with the engine off for the settle time. An abort before or at
    /// liftoff ends here; every contact after liftoff was judged
    /// (`Monitor::pad_contacts`).
    SettledOnPad,
    /// Duration limit reached.
    DurationReached,
    /// Vehicle lost.
    Lost {
        /// Classification.
        loss: LossKind,
        /// Human-readable detail.
        detail: String,
    },
}

/// Ground-phase state.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum GroundPhase {
    /// On the pad before liftoff.
    OnPad,
    /// Flying.
    Airborne,
    /// Touched down after a flight (a bounce or hop returns to `Airborne`).
    Landed,
}

/// Snapshot the monitor looks at after each tick.
#[derive(Debug, Clone, Copy)]
pub struct Observation {
    /// Tick just reached.
    pub tick: u64,
    /// CoM position, world [m].
    pub pos: Vec3,
    /// CoM velocity, world [m/s].
    pub vel: Vec3,
    /// Body rate [rad/s].
    pub omega: Vec3,
    /// Tilt from vertical [rad].
    pub tilt: f64,
    /// Base-center height above the pad [m].
    pub altitude: f64,
    /// Base-center horizontal position, world [m].
    pub base_xy: [f64; 2],
    /// Nose-tip height [m].
    pub nose_z: f64,
    /// Leg contact loads.
    pub loads: Loads,
    /// Actual thrust fraction [-].
    pub throttle: f64,
    /// fsw / controller mode of the active command.
    pub mode: FlightMode,
    /// Total mass [kg].
    pub mass: f64,
    /// All state components finite.
    pub finite: bool,
}

/// Running statistics of a hover segment.
#[derive(Debug, Clone, Copy, Default, Serialize)]
pub struct ErrorStats {
    /// Samples (ticks).
    pub samples: u64,
    /// Mean error [m].
    pub mean_m: f64,
    /// RMS error [m].
    pub rms_m: f64,
    /// Largest |error| [m].
    pub max_abs_m: f64,
    #[serde(skip)]
    sum: f64,
    #[serde(skip)]
    sum_sq: f64,
}

impl ErrorStats {
    fn add(&mut self, e: f64) {
        self.samples += 1;
        self.sum += e;
        self.sum_sq += e * e;
        self.max_abs_m = self.max_abs_m.max(e.abs());
        let n = self.samples as f64;
        self.mean_m = self.sum / n;
        self.rms_m = (self.sum_sq / n).sqrt();
    }
}

/// Flight statistics accumulated over the run.
#[derive(Debug, Clone, Serialize)]
pub struct FlightStats {
    /// Highest base altitude [m].
    pub max_altitude_m: f64,
    /// Lowest base altitude [m].
    pub min_altitude_m: f64,
    /// Largest tilt from vertical while airborne [rad].
    pub max_tilt_airborne_rad: f64,
    /// Largest CoM speed [m/s].
    pub max_speed_mps: f64,
    /// Largest horizontal distance of the CoM from the pad center [m].
    pub max_horizontal_distance_m: f64,
    /// MET of liftoff [s].
    pub liftoff_met_s: Option<f64>,
    /// MET of the first HOVER command [s].
    pub hover_start_met_s: Option<f64>,
    /// Altitude error over the whole HOVER segment.
    pub hover_error_all: ErrorStats,
    /// Altitude error after `[pass] hover_settle_s` into HOVER.
    pub hover_error_settled: ErrorStats,
    /// Largest horizontal CoM drift from the pad center during HOVER [m].
    pub hover_max_horizontal_drift_m: f64,
}

impl Default for FlightStats {
    fn default() -> Self {
        Self {
            max_altitude_m: f64::NEG_INFINITY,
            min_altitude_m: f64::INFINITY,
            max_tilt_airborne_rad: 0.0,
            max_speed_mps: 0.0,
            max_horizontal_distance_m: 0.0,
            liftoff_met_s: None,
            hover_start_met_s: None,
            hover_error_all: ErrorStats::default(),
            hover_error_settled: ErrorStats::default(),
            hover_max_horizontal_drift_m: 0.0,
        }
    }
}

/// The monitor.
#[derive(Debug, Clone)]
pub struct Monitor {
    dt: f64,
    max_vertical: f64,
    max_lateral: f64,
    max_tilt: f64,
    tip_over_tilt: f64,
    max_compression: f64,
    max_horizontal: f64,
    max_altitude: f64,
    settle_ticks: u64,
    duration_ticks: u64,
    target_altitude: f64,
    hover_settle_s: f64,
    /// Target pad center, world x and y [m].
    target_pad: [f64; 2],
    /// Ground phase.
    pub phase: GroundPhase,
    airborne_ticks: u32,
    settled_ticks: u64,
    hover_start_tick: Option<u64>,
    /// Velocity and tilt at the last tick without leg contact (impact state).
    last_free: (Vec3, f64),
    /// Assessment of the latest touchdown (the one that ended the run if
    /// it broke the limits).
    pub touchdown: Option<Touchdown>,
    /// Every touchdown so far, in order (bounces and hops included).
    pub touchdowns: Vec<Touchdown>,
    /// Per-field maxima over every touchdown so far.
    pub touchdown_envelope: Option<TouchdownEnvelope>,
    /// The vehicle has flown (the base above `max_compression_m` +
    /// `ARM_MARGIN_M` after liftoff, or a run that starts in the air): only
    /// then does a leg contact count as a touchdown.
    flown: bool,
    /// Touchdowns so far, bounces and hops included.
    pub touchdown_count: u32,
    /// Contacts after liftoff before the vehicle has flown (below
    /// `ARM_MARGIN_M`): a scuff while the thrust builds, or the vehicle
    /// coming back after an abort at liftoff. Not touchdowns (the landing is
    /// still to come), but each is judged against the same limits, and one
    /// outside them loses the vehicle (`LossKind::HardTouchdown`).
    pub pad_contacts: Vec<Touchdown>,
    /// The current pad contact has been judged; cleared after `REARM_TICKS`
    /// without contact.
    pad_contact_judged: bool,
    /// The engine has produced thrust (at or above `SETTLED_THRUST_FRACTION`).
    engine_lit: bool,
    /// Statistics.
    pub stats: FlightStats,
}

impl Monitor {
    /// Monitor for a run.
    pub fn new(v: &VehicleConfig, s: &Scenario, rate_hz: u32) -> Self {
        let tick_rate = f64::from(rate_hz);
        Self {
            dt: 1.0 / tick_rate,
            max_vertical: v.landing.max_touchdown_speed_mps,
            max_lateral: v.landing.max_touchdown_lateral_mps,
            max_tilt: v.landing.max_touchdown_tilt_rad,
            tip_over_tilt: s.contact.tip_over_tilt_rad,
            max_compression: s.contact.max_compression_m,
            max_horizontal: s.limits.max_horizontal_distance_m,
            max_altitude: s.limits.max_altitude_m,
            settle_ticks: (s.scenario.settle_time_s * tick_rate).round() as u64,
            duration_ticks: s.duration_ticks(),
            target_altitude: s.mission.target_altitude_m,
            hover_settle_s: s.pass.hover_settle_s,
            target_pad: [
                s.mission.target_pad_position_m[0],
                s.mission.target_pad_position_m[1],
            ],
            phase: GroundPhase::OnPad,
            airborne_ticks: 0,
            settled_ticks: 0,
            hover_start_tick: None,
            last_free: (Vec3::ZERO, 0.0),
            touchdown: None,
            touchdowns: Vec::new(),
            touchdown_envelope: None,
            flown: !s.initial.on_pad,
            touchdown_count: 0,
            pad_contacts: Vec::new(),
            pad_contact_judged: false,
            engine_lit: false,
            stats: FlightStats::default(),
        }
    }

    /// Touchdown limits of `[landing]` in `vehicle.toml`: vertical speed
    /// [m/s], lateral speed [m/s] and tilt [rad].
    pub fn touchdown_limits(&self) -> (f64, f64, f64) {
        (self.max_vertical, self.max_lateral, self.max_tilt)
    }

    fn lost(loss: LossKind, detail: String) -> Option<PhysicsEnd> {
        Some(PhysicsEnd::Lost { loss, detail })
    }

    /// Updates with the state after a tick; returns the end condition, if any.
    pub fn observe(&mut self, o: &Observation) -> Option<PhysicsEnd> {
        let met = o.tick as f64 * self.dt;
        if !o.finite {
            return Self::lost(
                LossKind::NonFinite,
                format!("state not finite at t = {met:.3} s"),
            );
        }
        self.update_stats(o, met);

        let in_contact = o.loads.legs_in_contact > 0;
        if !in_contact {
            self.last_free = (o.vel, o.tilt);
        }
        if o.throttle >= SETTLED_THRUST_FRACTION {
            self.engine_lit = true;
        }
        match self.phase {
            GroundPhase::OnPad => {
                if in_contact {
                    self.airborne_ticks = 0;
                } else {
                    self.airborne_ticks += 1;
                    if self.airborne_ticks >= LIFTOFF_TICKS {
                        self.phase = GroundPhase::Airborne;
                        self.stats.liftoff_met_s =
                            Some((o.tick - u64::from(LIFTOFF_TICKS)) as f64 * self.dt);
                    }
                }
            }
            GroundPhase::Airborne => {
                if o.altitude > self.max_compression + ARM_MARGIN_M {
                    self.flown = true;
                }
                // Before the vehicle has flown, a leg contact is not a
                // touchdown: a scuff at liftoff, or the vehicle settling back
                // after an abort at liftoff. Each such contact is judged
                // against the touchdown limits all the same (gear failure and
                // tip-over still apply, below).
                if in_contact && !self.flown {
                    self.airborne_ticks = 0;
                    if !self.pad_contact_judged {
                        self.pad_contact_judged = true;
                        let td = self.assess(o, met);
                        self.pad_contacts.push(td);
                        if !td.ok() {
                            return Self::lost(
                                LossKind::HardTouchdown,
                                format!(
                                    "contact at t = {met:.3} s before the vehicle flew, outside limits: \
                                     vertical {:.2} m/s (max {:.2}), lateral {:.2} m/s (max {:.2}), \
                                     tilt {:.1} deg (max {:.1})",
                                    td.vertical_speed_mps,
                                    self.max_vertical,
                                    td.lateral_speed_mps,
                                    self.max_lateral,
                                    td.tilt_rad.to_degrees(),
                                    self.max_tilt.to_degrees()
                                ),
                            );
                        }
                    }
                } else if !in_contact && !self.flown {
                    self.airborne_ticks += 1;
                    if self.airborne_ticks >= REARM_TICKS {
                        self.pad_contact_judged = false;
                    }
                }
                if in_contact && self.flown {
                    self.phase = GroundPhase::Landed;
                    self.airborne_ticks = 0;
                    self.settled_ticks = 0;
                    let td = self.assess(o, met);
                    self.touchdown = Some(td);
                    self.touchdowns.push(td);
                    self.touchdown_envelope =
                        Some(TouchdownEnvelope::add(self.touchdown_envelope, &td));
                    self.touchdown_count += 1;
                    if !td.ok() {
                        return Self::lost(
                            LossKind::HardTouchdown,
                            format!(
                                "touchdown {} at t = {met:.3} s outside limits: vertical {:.2} m/s \
                                 (max {:.2}), lateral {:.2} m/s (max {:.2}), tilt {:.1} deg (max {:.1})",
                                self.touchdown_count,
                                td.vertical_speed_mps,
                                self.max_vertical,
                                td.lateral_speed_mps,
                                self.max_lateral,
                                td.tilt_rad.to_degrees(),
                                self.max_tilt.to_degrees()
                            ),
                        );
                    }
                }
            }
            GroundPhase::Landed => {
                // Every touchdown is assessed: leaving the ground again
                // (bounce, hop, touch-and-go) re-arms the assessment.
                if in_contact {
                    self.airborne_ticks = 0;
                } else {
                    self.airborne_ticks += 1;
                    if self.airborne_ticks >= REARM_TICKS {
                        self.phase = GroundPhase::Airborne;
                        self.settled_ticks = 0;
                    }
                }
            }
        }

        if o.nose_z < 0.0 {
            return Self::lost(
                LossKind::BodyStrike,
                format!("nose hit the ground at t = {met:.3} s"),
            );
        }
        if o.loads.max_compression_m > self.max_compression {
            return Self::lost(
                LossKind::GearFailure,
                format!(
                    "leg compression {:.3} m exceeds {:.3} m at t = {met:.3} s",
                    o.loads.max_compression_m, self.max_compression
                ),
            );
        }
        if in_contact && o.tilt > self.tip_over_tilt {
            return Self::lost(
                LossKind::TipOver,
                format!(
                    "tipped over on the ground: tilt {:.1} deg at t = {met:.3} s",
                    o.tilt.to_degrees()
                ),
            );
        }
        let horizontal = o.pos.horizontal_norm();
        if horizontal > self.max_horizontal || o.altitude > self.max_altitude {
            return Self::lost(
                LossKind::OutOfBounds,
                format!(
                    "out of bounds at t = {met:.3} s: {horizontal:.1} m from the pad, altitude {:.1} m",
                    o.altitude
                ),
            );
        }

        // Landed, or never flown after the engine was lit (an abort before or
        // at liftoff): at rest on the ground with the engine off ends the run.
        let never_flew = !self.flown && self.engine_lit && self.phase != GroundPhase::Landed;
        if self.phase == GroundPhase::Landed || never_flew {
            let settled = in_contact
                && o.vel.norm() < SETTLED_SPEED_MPS
                && o.omega.norm() < SETTLED_RATE_RADPS
                && o.throttle < SETTLED_THRUST_FRACTION;
            self.settled_ticks = if settled { self.settled_ticks + 1 } else { 0 };
            if self.settled_ticks >= self.settle_ticks.max(1) {
                return Some(if never_flew {
                    PhysicsEnd::SettledOnPad
                } else {
                    PhysicsEnd::Landed
                });
            }
        }
        if o.tick >= self.duration_ticks {
            return Some(PhysicsEnd::DurationReached);
        }
        None
    }

    /// Assesses the touchdown with the velocity and tilt of the last tick
    /// before contact (the contact force of the first contact tick has
    /// already started to brake the vehicle).
    fn assess(&self, o: &Observation, met: f64) -> Touchdown {
        let (vel, tilt) = self.last_free;
        let vertical = -vel.z;
        let lateral = vel.horizontal_norm();
        Touchdown {
            tick: o.tick,
            met_s: met,
            vertical_speed_mps: vertical,
            lateral_speed_mps: lateral,
            tilt_rad: tilt,
            position_m: o.base_xy,
            position_error_m: hypot2(
                o.base_xy[0] - self.target_pad[0],
                o.base_xy[1] - self.target_pad[1],
            ),
            vertical_ok: vertical <= self.max_vertical,
            lateral_ok: lateral <= self.max_lateral,
            tilt_ok: tilt <= self.max_tilt,
        }
    }

    fn update_stats(&mut self, o: &Observation, met: f64) {
        let st = &mut self.stats;
        st.max_altitude_m = st.max_altitude_m.max(o.altitude);
        st.min_altitude_m = st.min_altitude_m.min(o.altitude);
        st.max_speed_mps = st.max_speed_mps.max(o.vel.norm());
        let horizontal = o.pos.horizontal_norm();
        st.max_horizontal_distance_m = st.max_horizontal_distance_m.max(horizontal);
        if self.phase == GroundPhase::Airborne {
            st.max_tilt_airborne_rad = st.max_tilt_airborne_rad.max(o.tilt);
        }
        if o.mode == FlightMode::Hover {
            let start = *self.hover_start_tick.get_or_insert(o.tick);
            st.hover_start_met_s.get_or_insert(met);
            let err = o.altitude - self.target_altitude;
            st.hover_error_all.add(err);
            if (o.tick - start) as f64 * self.dt >= self.hover_settle_s {
                st.hover_error_settled.add(err);
            }
            st.hover_max_horizontal_drift_m = st.hover_max_horizontal_drift_m.max(horizontal);
        }
    }
}
