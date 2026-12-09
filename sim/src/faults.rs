//! Sensor faults (docs/fdir.md section 6): the per-unit faults of the IMUs,
//! GNSS receivers and altimeters (6.1), the leg-switch faults (6.2) and the
//! common GNSS drift (6.4), as the scenario's `[[faults]]` table states them.
//!
//! ```toml
//! [[faults]]
//! id = "S5"                 # free label, reported in summary.json
//! sensor = "gnss"           # "imu", "gnss", "altimeter" or "leg"
//! unit = "C"                # "A", "B", "C" (or 0, 1, 2); a leg index; "all"
//! kind = "bias"             # see the table below
//! quantity = "position"     # imu: "gyro", "accel"; gnss: "position", "velocity"; altimeter: "range"
//! after = "HOVER"           # what starts the clock (below)
//! onset_s = 2.0             # [s] from that event
//! magnitude = [15.0, 0.0, 8.0]
//! ```
//!
//! | `kind` | The faulty sample | Keys |
//! |---|---|---|
//! | `value` | every selected component replaced by `value` (`1e300`, `nan`, `inf`, `-1.0`: the out-of-range and non-finite words) | `value` |
//! | `stuck` | the selected components frozen at the unit's output of the first faulty sample | |
//! | `bias` | plus a constant step | `magnitude` |
//! | `ramp` | plus `magnitude × min(t / ramp_s, 1)`, `t` the time since onset (slow drift to a final offset) | `magnitude`, `ramp_s` |
//! | `drift` | plus `rate × t`, without end | `rate` |
//! | `noise` | plus white noise of `magnitude` (1 σ per component), from the fault's own stream (noise growth) | `magnitude` |
//! | `dropout` | no sample: the unit's valid flag off and its count frozen (an IMU or altimeter holds its last values, a receiver reports no fix). With `probability`, each sample is lost with that probability instead (intermittent) | `probability` (default 1) |
//! | `closed` | leg switch reads closed (stuck closed; with a short `duration_s`, a spurious closure) | |
//! | `open` | leg switch reads open (stuck open) | |
//!
//! * `quantity` absent: every quantity of the sensor (an IMU's gyro and
//!   accelerometer, a receiver's position and velocity). `bias`, `ramp`,
//!   `drift` and `noise` need it for the IMU and the GNSS, whose quantities
//!   have different units.
//! * `axis` (0, 1, 2) limits the fault to one component; absent: all three.
//!   `magnitude` and `rate` are a number (every selected component) or a
//!   3-vector (world E, N, U for the GNSS, the unit's axes for an IMU).
//! * **When.** `after` is `"start"` (MET 0, the default), `"liftoff"`, a
//!   flight mode as fsw commands it (`"ASCENT"`, `"HOVER"`, `"DIVERT"`,
//!   `"TERMINAL_DESCENT"`, `"DESCENT"`, `"ABORT"`, ...: its first tick), or
//!   `"below_height"`: the first tick at which the base, having been above
//!   `height_m`, is at or below it while descending. The onset is that
//!   event plus `onset_s`. The fault lasts `duration_s`, or to the end of the
//!   run. An event that never comes leaves the fault unarmed.
//! * **What a fault touches.** A unit's fault acts on that unit's sample
//!   alone, after its model (noise, bias, lever arm, misalignment). The
//!   unit's own noise streams are drawn as if there were no fault, so a
//!   fault that ends leaves the unit exactly where it would have been, and a
//!   fault on one unit changes nothing of another. `unit = "all"` gives each
//!   unit the same fault law, with its own draws: with `kind = "drift"` on
//!   the receivers, the common drift C1; with `noise` or an intermittent
//!   `dropout`, independent noise or losses on each unit. A receiver's fault
//!   acts on the fixes measured from its onset, which arrive one latency
//!   later. An altimeter reading under a physical fault (`bias`, `ramp`,
//!   `drift`, `noise`, `stuck`) stays clamped at 0, as the model's; a
//!   `value` is reported as given.
//! * **Several faults.** The additive kinds (`bias`, `ramp`, `drift`,
//!   `noise`) stack on one sample, in table order. A `value`, `stuck` or
//!   `dropout` decides the sample alone, so the table is refused if one of
//!   them can act on a component of a unit's sample together with any other
//!   fault; likewise `closed` with `open` on one leg. Windows from the same
//!   event are compared; from different events they are taken to overlap.
//!   Ids, when given, are unique.
//! * **Seeding.** Fault `i` of the table draws for unit `u` from stream
//!   `rng::stream::fault(i, u)` of the sensor-noise seed: one stream per
//!   fault and unit, so no fault's draws depend on another fault or another
//!   unit, and appending a fault (as `hs-sim --faults` does) never moves
//!   another draw. The draws follow the table position: inserting an entry
//!   before a `noise` or intermittent `dropout` moves its draws.

use std::fmt;

use anyhow::{bail, ensure, Result};
use hs_msgs::FlightMode;
use serde::{Deserialize, Serialize};

use crate::config::{MAX_LEGS, SENSOR_UNITS};
use crate::rng::{stream, Rng};
use crate::PHYSICS_RATE_HZ;

/// The sensor a fault acts on.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Sensor {
    /// An IMU unit.
    Imu,
    /// A GNSS receiver.
    Gnss,
    /// A laser altimeter.
    Altimeter,
    /// A leg's touchdown switch.
    Leg,
}

impl Sensor {
    fn units(self) -> usize {
        match self {
            Self::Leg => MAX_LEGS as usize,
            _ => SENSOR_UNITS,
        }
    }
}

/// The measured quantity a fault acts on.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Quantity {
    /// IMU angular rate.
    Gyro,
    /// IMU specific force.
    Accel,
    /// GNSS position.
    Position,
    /// GNSS velocity.
    Velocity,
    /// Altimeter range.
    Range,
}

impl Quantity {
    fn sensor(self) -> Sensor {
        match self {
            Self::Gyro | Self::Accel => Sensor::Imu,
            Self::Position | Self::Velocity => Sensor::Gnss,
            Self::Range => Sensor::Altimeter,
        }
    }

    /// Slot of the quantity in its sensor's stuck-value memory.
    fn slot(self) -> usize {
        match self {
            Self::Gyro | Self::Position | Self::Range => 0,
            Self::Accel | Self::Velocity => 1,
        }
    }

    fn components(self) -> usize {
        if self == Self::Range {
            1
        } else {
            3
        }
    }
}

/// The fault model (see the module table).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize, Serialize)]
#[serde(rename_all = "snake_case")]
pub enum Kind {
    /// Replaced by a value.
    Value,
    /// Frozen output.
    Stuck,
    /// Step bias.
    Bias,
    /// Ramp to a final offset.
    Ramp,
    /// Unbounded drift.
    Drift,
    /// Extra white noise.
    Noise,
    /// No sample.
    Dropout,
    /// Leg switch closed.
    Closed,
    /// Leg switch open.
    Open,
}

/// The units a fault acts on.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Deserialize)]
#[serde(try_from = "UnitRepr")]
pub enum Units {
    /// One unit (0 = A) or one leg (its index in the leg layout).
    One(usize),
    /// Every unit (or every leg).
    All,
}

#[derive(Deserialize)]
#[serde(untagged)]
enum UnitRepr {
    Index(i64),
    Name(String),
}

impl TryFrom<UnitRepr> for Units {
    type Error = String;
    fn try_from(r: UnitRepr) -> Result<Self, String> {
        match r {
            UnitRepr::Index(i) if (0..i64::from(MAX_LEGS)).contains(&i) => {
                Ok(Self::One(i as usize))
            }
            UnitRepr::Index(i) => Err(format!("unit {i} is not a unit or leg index")),
            UnitRepr::Name(n) => match n.as_str() {
                "A" | "a" => Ok(Self::One(0)),
                "B" | "b" => Ok(Self::One(1)),
                "C" | "c" => Ok(Self::One(2)),
                "all" => Ok(Self::All),
                _ => Err(format!(
                    "unit {n:?}: expected \"A\", \"B\", \"C\", \"all\" or an index"
                )),
            },
        }
    }
}

impl Units {
    fn covers(self, unit: usize) -> bool {
        match self {
            Self::One(u) => u == unit,
            Self::All => true,
        }
    }

    fn label(self, sensor: Sensor) -> String {
        match (self, sensor) {
            (Self::All, _) => "all".to_owned(),
            (Self::One(i), Sensor::Leg) => i.to_string(),
            (Self::One(i), _) => ["A", "B", "C"]
                .get(i)
                .map_or_else(|| i.to_string(), |s| (*s).to_owned()),
        }
    }
}

/// What starts a fault's clock.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default, Deserialize)]
#[serde(try_from = "String")]
pub enum Trigger {
    /// The start of the run (MET 0).
    #[default]
    Start,
    /// Liftoff, as the simulator's monitor dates it.
    Liftoff,
    /// The first tick fsw commands this mode.
    Mode(FlightMode),
    /// The first tick the base, having been above `height_m`, is at or below
    /// it while descending.
    BelowHeight,
}

impl TryFrom<String> for Trigger {
    type Error = String;
    fn try_from(s: String) -> Result<Self, String> {
        match s.as_str() {
            "start" => Ok(Self::Start),
            "liftoff" => Ok(Self::Liftoff),
            "below_height" => Ok(Self::BelowHeight),
            _ => FlightMode::ALL
                .into_iter()
                .find(|m| m.name() == s)
                .map(Self::Mode)
                .ok_or_else(|| {
                    format!(
                        "after = {s:?}: expected \"start\", \"liftoff\", \"below_height\" or a \
                         flight mode (\"HOVER\", \"DIVERT\", ...)"
                    )
                }),
        }
    }
}

impl fmt::Display for Trigger {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Start => f.write_str("start"),
            Self::Liftoff => f.write_str("liftoff"),
            Self::Mode(m) => f.write_str(m.name()),
            Self::BelowHeight => f.write_str("below_height"),
        }
    }
}

impl fmt::Display for Sensor {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::Imu => "imu",
            Self::Gnss => "gnss",
            Self::Altimeter => "altimeter",
            Self::Leg => "leg",
        })
    }
}

impl fmt::Display for Quantity {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::Gyro => "gyro",
            Self::Accel => "accel",
            Self::Position => "position",
            Self::Velocity => "velocity",
            Self::Range => "range",
        })
    }
}

impl fmt::Display for Kind {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.write_str(match self {
            Self::Value => "value",
            Self::Stuck => "stuck",
            Self::Bias => "bias",
            Self::Ramp => "ramp",
            Self::Drift => "drift",
            Self::Noise => "noise",
            Self::Dropout => "dropout",
            Self::Closed => "closed",
            Self::Open => "open",
        })
    }
}

/// A number for every selected component, or one per component.
#[derive(Debug, Clone, Copy, PartialEq, Deserialize)]
#[serde(untagged)]
pub enum Magnitude {
    /// The same for every selected component.
    Scalar(f64),
    /// Per component.
    Vector([f64; 3]),
}

impl Magnitude {
    fn at(self, i: usize) -> f64 {
        match self {
            Self::Scalar(x) => x,
            Self::Vector(v) => v[i],
        }
    }

    fn values(self) -> Vec<f64> {
        match self {
            Self::Scalar(x) => vec![x],
            Self::Vector(v) => v.to_vec(),
        }
    }
}

/// One `[[faults]]` entry.
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FaultSpec {
    /// Free label (a catalogue id such as `"S5"`), reported in summary.json.
    #[serde(default)]
    pub id: String,
    /// The sensor.
    pub sensor: Sensor,
    /// The unit, leg, or all of them.
    pub unit: Units,
    /// The fault model.
    pub kind: Kind,
    /// The quantity; absent: every quantity of the sensor.
    #[serde(default)]
    pub quantity: Option<Quantity>,
    /// One component (0, 1, 2); absent: all three.
    #[serde(default)]
    pub axis: Option<usize>,
    /// What starts the clock.
    #[serde(default)]
    pub after: Trigger,
    /// Onset after that event [s].
    #[serde(default)]
    pub onset_s: f64,
    /// Base height of the `below_height` event [m].
    #[serde(default)]
    pub height_m: Option<f64>,
    /// Duration [s]; absent: to the end of the run.
    #[serde(default)]
    pub duration_s: Option<f64>,
    /// `value`: the reported value.
    #[serde(default)]
    pub value: Option<f64>,
    /// `bias`, `ramp`: the offset; `noise`: the added 1-sigma.
    #[serde(default)]
    pub magnitude: Option<Magnitude>,
    /// `drift`: the rate [unit/s].
    #[serde(default)]
    pub rate: Option<Magnitude>,
    /// `ramp`: the time to reach `magnitude` [s].
    #[serde(default)]
    pub ramp_s: Option<f64>,
    /// `dropout`: the probability that a sample is lost (default 1).
    #[serde(default)]
    pub probability: Option<f64>,
}

/// A fault table read on its own (`hs-sim --faults`): only `[[faults]]`.
#[derive(Debug, Clone, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct FaultTable {
    /// The entries.
    #[serde(default)]
    pub faults: Vec<FaultSpec>,
}

impl FaultSpec {
    /// Consistency checks of one entry.
    pub fn validate(&self) -> Result<()> {
        let s = self.sensor;
        if let Units::One(u) = self.unit {
            ensure!(
                u < s.units(),
                "unit {u}: a fault on sensor \"{s}\" names unit A, B or C (0 to 2)"
            );
        }
        let leg_kind = matches!(self.kind, Kind::Closed | Kind::Open);
        ensure!(
            leg_kind == (s == Sensor::Leg),
            "kind \"{}\" does not apply to sensor \"{s}\" (legs: closed, open)",
            self.kind
        );
        if let Some(q) = self.quantity {
            ensure!(
                q.sensor() == s,
                "quantity \"{q}\" is not a quantity of sensor \"{s}\""
            );
        }
        let components = match (s, self.quantity) {
            (Sensor::Leg, _) => 0,
            (Sensor::Altimeter, _) => 1,
            _ => 3,
        };
        if let Some(a) = self.axis {
            ensure!(
                components == 3 && a < 3,
                "axis {a}: needs a 3-component quantity and an index 0 to 2"
            );
        }
        ensure!(
            self.onset_s.is_finite() && self.onset_s >= 0.0,
            "onset_s must be >= 0"
        );
        if let Some(d) = self.duration_s {
            ensure!(d.is_finite() && d > 0.0, "duration_s must be > 0");
        }
        ensure!(
            (self.after == Trigger::BelowHeight) == self.height_m.is_some(),
            "height_m goes with after = \"below_height\", and only there"
        );
        if let Some(h) = self.height_m {
            ensure!(h.is_finite() && h > 0.0, "height_m must be > 0");
        }
        let given = [
            ("value", self.value.is_some()),
            ("magnitude", self.magnitude.is_some()),
            ("rate", self.rate.is_some()),
            ("ramp_s", self.ramp_s.is_some()),
            ("probability", self.probability.is_some()),
        ];
        let needs: &[&str] = match self.kind {
            Kind::Value => &["value"],
            Kind::Bias | Kind::Noise => &["magnitude"],
            Kind::Ramp => &["magnitude", "ramp_s"],
            Kind::Drift => &["rate"],
            Kind::Dropout => &[],
            Kind::Stuck | Kind::Closed | Kind::Open => &[],
        };
        let optional: &[&str] = if self.kind == Kind::Dropout {
            &["probability"]
        } else {
            &[]
        };
        for (key, present) in given {
            if needs.contains(&key) {
                ensure!(present, "kind \"{}\" needs {key}", self.kind);
            } else {
                ensure!(
                    !present || optional.contains(&key),
                    "{key} does not apply to kind \"{}\"",
                    self.kind
                );
            }
        }
        if let Some(m) = self.magnitude.or(self.rate) {
            ensure!(
                m.values().iter().all(|x| x.is_finite()),
                "magnitude and rate must be finite"
            );
            if matches!(m, Magnitude::Vector(_)) {
                ensure!(
                    components == 3 && self.axis.is_none(),
                    "a 3-vector needs a 3-component quantity and no axis"
                );
            }
            if matches!(s, Sensor::Imu | Sensor::Gnss) {
                ensure!(
                    self.quantity.is_some(),
                    "kind \"{}\" on sensor \"{s}\" needs quantity (its quantities differ in unit)",
                    self.kind
                );
            }
            if self.kind == Kind::Noise {
                ensure!(
                    m.values().iter().all(|&x| x >= 0.0),
                    "noise magnitude must be >= 0"
                );
            }
        }
        if let Some(r) = self.ramp_s {
            ensure!(r.is_finite() && r > 0.0, "ramp_s must be > 0");
        }
        if let Some(p) = self.probability {
            ensure!(p > 0.0 && p <= 1.0, "probability must be in (0, 1]");
        }
        Ok(())
    }
}

impl FaultSpec {
    /// `faults[i]`, with the id when there is one.
    fn label(&self, i: usize) -> String {
        if self.id.is_empty() {
            format!("faults[{i}]")
        } else {
            format!("faults[{i}] (id \"{}\")", self.id)
        }
    }

    /// The quantities the entry touches: a `dropout` (and an entry without
    /// `quantity`) touches every quantity of the sensor.
    fn quantities(&self) -> Vec<Quantity> {
        let all: &[Quantity] = match self.sensor {
            Sensor::Imu => &[Quantity::Gyro, Quantity::Accel],
            Sensor::Gnss => &[Quantity::Position, Quantity::Velocity],
            Sensor::Altimeter => &[Quantity::Range],
            Sensor::Leg => &[],
        };
        match self.quantity {
            Some(q) if self.kind != Kind::Dropout => vec![q],
            _ => all.to_vec(),
        }
    }

    /// True if the two entries can act on one component of one unit's
    /// sample at the same time. Windows are compared when both start from
    /// the same event; from different events they are taken to overlap.
    fn can_meet(&self, o: &Self) -> bool {
        let units = match (self.unit, o.unit) {
            (Units::One(a), Units::One(b)) => a == b,
            _ => true,
        };
        let components = self.sensor == Sensor::Leg
            || (self.quantities().iter().any(|q| o.quantities().contains(q))
                && (self.kind == Kind::Dropout
                    || o.kind == Kind::Dropout
                    || self.axis.is_none()
                    || o.axis.is_none()
                    || self.axis == o.axis));
        let same_event = self.after == o.after && self.height_m == o.height_m;
        let windows = !same_event || {
            let end = |f: &Self| f.duration_s.map_or(f64::INFINITY, |d| f.onset_s + d);
            self.onset_s < end(o) && o.onset_s < end(self)
        };
        self.sensor == o.sensor && units && components && windows
    }

    /// True if the two kinds may not act on one sample together: a `value`,
    /// `stuck` or `dropout` decides the sample alone, and a switch cannot be
    /// both `closed` and `open`. The additive kinds (`bias`, `ramp`,
    /// `drift`, `noise`) stack.
    fn excludes(&self, o: &Self) -> bool {
        let exclusive = |k: Kind| matches!(k, Kind::Value | Kind::Stuck | Kind::Dropout);
        if self.sensor == Sensor::Leg {
            self.kind != o.kind
        } else {
            exclusive(self.kind) || exclusive(o.kind)
        }
    }
}

/// Validates every entry of a table, naming the failing one, then the table
/// as a whole: ids are unique, and no two entries that exclude each other
/// ([`FaultSpec::excludes`]) can act on one sample at once.
pub fn validate_all(specs: &[FaultSpec]) -> Result<()> {
    for (i, f) in specs.iter().enumerate() {
        if let Err(e) = f.validate() {
            bail!("{}: {e:#}", f.label(i));
        }
    }
    for (j, b) in specs.iter().enumerate() {
        for (i, a) in specs[..j].iter().enumerate() {
            ensure!(
                a.id.is_empty() || a.id != b.id,
                "{} and {}: the same id",
                a.label(i),
                b.label(j)
            );
            ensure!(
                !(a.excludes(b) && a.can_meet(b)),
                "{} and {}: \"{}\" and \"{}\" on {} {} can act on the same sample at once \
                 (value, stuck and dropout act alone; closed and open exclude each other)",
                a.label(i),
                b.label(j),
                a.kind,
                b.kind,
                a.sensor,
                if a.unit == b.unit {
                    a.unit.label(a.sensor)
                } else {
                    "the same unit".to_owned()
                },
            );
        }
    }
    Ok(())
}

fn ticks(s: f64) -> u64 {
    (s * f64::from(PHYSICS_RATE_HZ)).round() as u64
}

/// One fault while the run flies.
#[derive(Debug, Clone)]
struct Active {
    spec: FaultSpec,
    onset: Option<u64>,
    armed: bool,
    /// One stream per unit (`noise`, intermittent `dropout`).
    rng: [Rng; SENSOR_UNITS],
    /// Frozen output per unit and quantity slot (`stuck`).
    stuck: [[Option<[f64; 3]>; 2]; SENSOR_UNITS],
}

impl Active {
    fn is_active(&self, tick: u64) -> bool {
        self.onset.is_some_and(|on| {
            tick >= on && self.spec.duration_s.is_none_or(|d| tick < on + ticks(d))
        })
    }

    fn matches(&self, tick: u64, sensor: Sensor, unit: usize) -> bool {
        self.spec.sensor == sensor && self.spec.unit.covers(unit) && self.is_active(tick)
    }

    fn since_onset_s(&self, tick: u64) -> f64 {
        (tick - self.onset.unwrap_or(tick)) as f64 / f64::from(PHYSICS_RATE_HZ)
    }
}

/// When and where each fault of the run acted (`summary.json` `faults`).
#[derive(Debug, Clone, PartialEq, Serialize)]
pub struct FaultRecord {
    /// The entry's label.
    pub id: String,
    /// The sensor.
    pub sensor: Sensor,
    /// `"A"`, `"B"`, `"C"`, a leg index, or `"all"`.
    pub unit: String,
    /// The fault model.
    pub kind: Kind,
    /// The quantity (`null`: all of the sensor's).
    pub quantity: Option<Quantity>,
    /// The event that started the clock.
    pub after: String,
    /// MET of the onset [s]; `null` if the event never came.
    pub onset_met_s: Option<f64>,
    /// MET of the end [s]; `null` if it lasts to the end of the run.
    pub end_met_s: Option<f64>,
}

/// The faults of a run, with their state.
#[derive(Debug, Clone, Default)]
pub struct Faults {
    items: Vec<Active>,
}

impl Faults {
    /// The table's faults for a run whose sensor noise is seeded with `seed`.
    /// `start` faults are armed at once.
    pub fn new(specs: &[FaultSpec], seed: u64) -> Self {
        let items = specs
            .iter()
            .enumerate()
            .map(|(i, spec)| Active {
                spec: spec.clone(),
                onset: (spec.after == Trigger::Start).then(|| ticks(spec.onset_s)),
                armed: false,
                rng: std::array::from_fn(|u| Rng::new(seed, stream::fault(i, u))),
                stuck: [[None; 2]; SENSOR_UNITS],
            })
            .collect();
        Self { items }
    }

    /// True if the table is empty.
    pub fn is_empty(&self) -> bool {
        self.items.is_empty()
    }

    /// Watches the run's events at `tick`: the commanded mode, the liftoff
    /// MET once the monitor has seen one, the base height and the vertical
    /// speed. Arms the faults whose event this is.
    pub fn observe(
        &mut self,
        tick: u64,
        mode: FlightMode,
        liftoff_met_s: Option<f64>,
        base_height_m: f64,
        vertical_speed_mps: f64,
    ) {
        for f in &mut self.items {
            if f.onset.is_some() {
                continue;
            }
            let delay = ticks(f.spec.onset_s);
            match f.spec.after {
                Trigger::Start => {}
                Trigger::Liftoff => {
                    if let Some(t) = liftoff_met_s {
                        f.onset = Some(ticks(t) + delay);
                    }
                }
                Trigger::Mode(m) => {
                    if mode == m {
                        f.onset = Some(tick + delay);
                    }
                }
                Trigger::BelowHeight => {
                    let h = f.spec.height_m.unwrap_or(0.0);
                    if base_height_m > h {
                        f.armed = true;
                    } else if f.armed && vertical_speed_mps < 0.0 {
                        f.onset = Some(tick + delay);
                    }
                }
            }
        }
    }

    /// True if `unit` of `sensor` delivers no sample at `tick` (`dropout`).
    /// Call once per sample: an intermittent dropout draws its stream.
    pub fn dropped(&mut self, tick: u64, sensor: Sensor, unit: usize) -> bool {
        let mut lost = false;
        for f in &mut self.items {
            if f.spec.kind == Kind::Dropout && f.matches(tick, sensor, unit) {
                lost |= match f.spec.probability {
                    None => true,
                    Some(p) if p >= 1.0 => true,
                    Some(p) => f.rng[unit].uniform() < p,
                };
            }
        }
        lost
    }

    /// Applies every active fault of `unit` on quantity `q` to its sample
    /// `v` (1 or 3 components) at `tick`, in table order. Returns true if a
    /// fault acted, and whether one of them was a `value`.
    pub fn apply(&mut self, tick: u64, unit: usize, q: Quantity, v: &mut [f64]) -> (bool, bool) {
        let (mut acted, mut gross) = (false, false);
        let n = q.components().min(v.len());
        for f in &mut self.items {
            if !f.matches(tick, q.sensor(), unit) || f.spec.quantity.is_some_and(|fq| fq != q) {
                continue;
            }
            let axes = match f.spec.axis {
                Some(a) => a..a + 1,
                None => 0..n,
            };
            let t = f.since_onset_s(tick);
            match f.spec.kind {
                Kind::Value => {
                    let x = f.spec.value.unwrap_or(f64::NAN);
                    for i in axes {
                        v[i] = x;
                    }
                    gross = true;
                }
                Kind::Stuck => {
                    let slot = &mut f.stuck[unit.min(SENSOR_UNITS - 1)][q.slot()];
                    let frozen = *slot.get_or_insert_with(|| {
                        let mut c = [0.0; 3];
                        c[..n].copy_from_slice(&v[..n]);
                        c
                    });
                    for i in axes {
                        v[i] = frozen[i];
                    }
                }
                Kind::Bias | Kind::Ramp | Kind::Drift => {
                    let (m, scale) = match f.spec.kind {
                        Kind::Bias => (f.spec.magnitude, 1.0),
                        Kind::Ramp => (
                            f.spec.magnitude,
                            (t / f.spec.ramp_s.unwrap_or(1.0)).min(1.0),
                        ),
                        _ => (f.spec.rate, t),
                    };
                    let m = m.unwrap_or(Magnitude::Scalar(0.0));
                    for i in axes {
                        v[i] += m.at(i) * scale;
                    }
                }
                Kind::Noise => {
                    let m = f.spec.magnitude.unwrap_or(Magnitude::Scalar(0.0));
                    for i in axes {
                        v[i] += f.rng[unit].normal(m.at(i));
                    }
                }
                Kind::Dropout | Kind::Closed | Kind::Open => continue,
            }
            acted = true;
        }
        (acted, gross)
    }

    /// The reading of leg `leg`'s switch at `tick`, given what it would read
    /// without a fault.
    pub fn leg(&self, tick: u64, leg: usize, closed: bool) -> bool {
        let mut out = closed;
        for f in &self.items {
            if f.matches(tick, Sensor::Leg, leg) {
                match f.spec.kind {
                    Kind::Closed => out = true,
                    Kind::Open => out = false,
                    _ => {}
                }
            }
        }
        out
    }

    /// When and where each fault acted.
    pub fn records(&self) -> Vec<FaultRecord> {
        let met = |t: u64| t as f64 / f64::from(PHYSICS_RATE_HZ);
        self.items
            .iter()
            .map(|f| FaultRecord {
                id: f.spec.id.clone(),
                sensor: f.spec.sensor,
                unit: f.spec.unit.label(f.spec.sensor),
                kind: f.spec.kind,
                quantity: f.spec.quantity,
                after: f.spec.after.to_string(),
                onset_met_s: f.onset.map(met),
                end_met_s: f
                    .onset
                    .zip(f.spec.duration_s)
                    .map(|(on, d)| met(on + ticks(d))),
            })
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn spec(text: &str) -> FaultSpec {
        let t: FaultTable = toml::from_str(&format!("[[faults]]\n{text}")).unwrap();
        let f = t.faults.into_iter().next().unwrap();
        f.validate().unwrap();
        f
    }

    fn bad(text: &str) -> String {
        match toml::from_str::<FaultTable>(&format!("[[faults]]\n{text}")) {
            Err(e) => e.to_string(),
            Ok(t) => format!("{:#}", t.faults[0].validate().unwrap_err()),
        }
    }

    fn one(text: &str) -> Faults {
        Faults::new(&[spec(text)], 1)
    }

    const S: &str = "sensor = \"gnss\"\nunit = \"B\"\nquantity = \"position\"\n";

    #[test]
    fn value_replaces_the_selected_components() {
        // S1: one gyro sample of 1e300 on one axis of IMU C, at 3 s for one frame.
        let mut f = one("sensor = \"imu\"\nunit = \"C\"\nkind = \"value\"\nquantity = \"gyro\"\naxis = 1\nvalue = 1e300\nonset_s = 3.0\nduration_s = 0.01\n");
        let mut v = [0.1, 0.2, 0.3];
        assert_eq!(f.apply(2990, 2, Quantity::Gyro, &mut v), (false, false));
        assert_eq!(f.apply(3000, 2, Quantity::Gyro, &mut v), (true, true));
        assert_eq!(v, [0.1, 1e300, 0.3]);
        // Other units, the other quantity and the next frame are untouched.
        let mut w = [0.1, 0.2, 0.3];
        f.apply(3000, 1, Quantity::Gyro, &mut w);
        f.apply(3000, 2, Quantity::Accel, &mut w);
        f.apply(3010, 2, Quantity::Gyro, &mut w);
        assert_eq!(w, [0.1, 0.2, 0.3]);
        // NaN and the whole output (S2): every quantity of the IMU.
        let mut f = one("sensor = \"imu\"\nunit = \"A\"\nkind = \"value\"\nvalue = nan\n");
        let (mut g, mut a) = ([1.0; 3], [2.0; 3]);
        f.apply(0, 0, Quantity::Gyro, &mut g);
        f.apply(0, 0, Quantity::Accel, &mut a);
        assert!(g.iter().chain(&a).all(|x| x.is_nan()));
    }

    #[test]
    fn stuck_freezes_the_first_faulty_output_per_unit() {
        let mut f =
            one("sensor = \"altimeter\"\nunit = \"all\"\nkind = \"stuck\"\nonset_s = 1.0\n");
        let mut r = [5.0];
        f.apply(1000, 0, Quantity::Range, &mut r);
        let mut r2 = [7.0];
        f.apply(1000, 1, Quantity::Range, &mut r2);
        for k in 1..100u32 {
            let (mut a, mut b) = ([5.0 - 0.01 * f64::from(k)], [7.0 + 0.1 * f64::from(k)]);
            f.apply(1000 + 10 * u64::from(k), 0, Quantity::Range, &mut a);
            f.apply(1000 + 10 * u64::from(k), 1, Quantity::Range, &mut b);
            assert_eq!((a, b), ([5.0], [7.0]));
        }
    }

    #[test]
    fn bias_ramp_and_drift_follow_their_time_law() {
        // S5: (15, 0, 8) m for good, 2 s after HOVER entry.
        let mut f = one(&format!(
            "{S}kind = \"bias\"\nafter = \"HOVER\"\nonset_s = 2.0\nmagnitude = [15.0, 0.0, 8.0]\n"
        ));
        let mut v = [1.0, 2.0, 3.0];
        f.observe(12_980, FlightMode::Ascent, Some(2.0), 19.0, 1.0);
        assert!(!f.apply(20_000, 1, Quantity::Position, &mut v).0);
        f.observe(12_990, FlightMode::Hover, Some(2.0), 19.9, 0.1);
        f.observe(13_000, FlightMode::Hover, Some(2.0), 20.0, 0.0);
        assert!(!f.apply(14_989, 1, Quantity::Position, &mut v).0);
        assert!(f.apply(14_990, 1, Quantity::Position, &mut v).0);
        assert_eq!(v, [16.0, 2.0, 11.0]);
        assert_eq!(f.records()[0].onset_met_s, Some(14.99));
        // S6: ramped to (15, 0, 8) over 60 s.
        let mut f = one(&format!(
            "{S}kind = \"ramp\"\nmagnitude = [15.0, 0.0, 8.0]\nramp_s = 60.0\n"
        ));
        for (t, k) in [
            (0u64, 0.0),
            (12_000, 0.2),
            (30_000, 0.5),
            (60_000, 1.0),
            (90_000, 1.0),
        ] {
            let mut v = [0.0; 3];
            f.apply(t, 1, Quantity::Position, &mut v);
            assert!(
                (v[0] - 15.0 * k).abs() < 1e-12 && (v[2] - 8.0 * k).abs() < 1e-12,
                "{t}: {v:?}"
            );
        }
        // C1: every receiver drifts 0.05 m/s east, 9 s after liftoff.
        let mut f = one("sensor = \"gnss\"\nunit = \"all\"\nkind = \"drift\"\nquantity = \"position\"\nafter = \"liftoff\"\nonset_s = 9.0\nrate = [0.05, 0.0, 0.0]\n");
        f.observe(5000, FlightMode::Ascent, None, 0.5, 1.0);
        f.observe(5001, FlightMode::Ascent, Some(2.95), 0.6, 1.0);
        for u in 0..3 {
            let mut v = [0.0; 3];
            f.apply(11_950 + 40_000, u, Quantity::Position, &mut v);
            assert!(
                (v[0] - 2.0).abs() < 1e-12 && v[1] == 0.0 && v[2] == 0.0,
                "{v:?}"
            );
            let mut vel = [0.0; 3];
            assert!(!f.apply(51_950, u, Quantity::Velocity, &mut vel).0);
        }
    }

    #[test]
    fn noise_growth_has_its_sigma_and_its_own_stream() {
        let mut f = one("sensor = \"imu\"\nunit = \"B\"\nkind = \"noise\"\nquantity = \"accel\"\nmagnitude = [0.0, 0.5, 0.0]\n");
        let (mut sum, mut sq, n) = (0.0, 0.0, 20_000);
        for k in 0..n {
            let mut v = [1.0, 1.0, 1.0];
            f.apply(10 * k, 1, Quantity::Accel, &mut v);
            assert_eq!((v[0], v[2]), (1.0, 1.0));
            sum += v[1] - 1.0;
            sq += (v[1] - 1.0).powi(2);
        }
        let sd = (sq / n as f64).sqrt();
        assert!(
            (sd / 0.5 - 1.0).abs() < 0.02 && (sum / n as f64).abs() < 0.02,
            "{sd}"
        );
    }

    #[test]
    fn dropout_and_its_probability() {
        let mut f = one("sensor = \"imu\"\nunit = \"A\"\nkind = \"dropout\"\nafter = \"DIVERT\"\nonset_s = 6.0\n");
        assert!(!f.dropped(30_000, Sensor::Imu, 0));
        f.observe(14_010, FlightMode::Divert, Some(2.0), 20.0, 0.0);
        assert!(!f.dropped(20_000, Sensor::Imu, 0));
        assert!(f.dropped(20_010, Sensor::Imu, 0));
        assert!(!f.dropped(20_010, Sensor::Imu, 1));
        assert!(!f.dropped(20_010, Sensor::Gnss, 0));
        let mut f =
            one("sensor = \"altimeter\"\nunit = \"C\"\nkind = \"dropout\"\nprobability = 0.25\n");
        let lost = (0..40_000)
            .filter(|&k| f.dropped(10 * k, Sensor::Altimeter, 2))
            .count();
        assert!((lost as f64 / 40_000.0 - 0.25).abs() < 0.01, "{lost}");
    }

    #[test]
    fn leg_switch_faults() {
        // L1: one leg closes for 20 ms in HOVER.
        let mut f = one("sensor = \"leg\"\nunit = 2\nkind = \"closed\"\nafter = \"HOVER\"\nonset_s = 1.0\nduration_s = 0.02\n");
        f.observe(13_000, FlightMode::Hover, Some(2.0), 20.0, 0.0);
        let closed: Vec<u64> = (13_900..14_100)
            .step_by(10)
            .filter(|&t| f.leg(t, 2, false))
            .collect();
        assert_eq!(closed, vec![14_000, 14_010]);
        assert!(!f.leg(14_000, 1, false));
        // L3: stuck open; L5: open on the pad from the start.
        let f = one("sensor = \"leg\"\nunit = 0\nkind = \"open\"\n");
        assert!(!f.leg(0, 0, true) && f.leg(0, 1, true));
    }

    #[test]
    fn below_height_needs_the_base_above_it_first() {
        // S11: 0.4 m short from 0.8 m base height, on the way down only.
        let mut f = one("sensor = \"altimeter\"\nunit = \"B\"\nkind = \"bias\"\nmagnitude = -0.4\nafter = \"below_height\"\nheight_m = 0.8\n");
        f.observe(100, FlightMode::Ascent, None, 0.5, 1.0); // climbing through it
        f.observe(200, FlightMode::Ascent, None, 0.9, 1.0);
        f.observe(300, FlightMode::Hover, None, 0.79, 0.1); // not descending
        assert_eq!(f.records()[0].onset_met_s, None);
        f.observe(400, FlightMode::TerminalDescent, None, 0.8, -0.5);
        assert_eq!(f.records()[0].onset_met_s, Some(0.4));
        let mut r = [0.7];
        f.apply(400, 1, Quantity::Range, &mut r);
        assert!((r[0] - 0.3).abs() < 1e-12);
    }

    #[test]
    fn a_mode_that_never_comes_leaves_the_fault_unarmed() {
        let mut f = one("sensor = \"imu\"\nunit = \"B\"\nkind = \"bias\"\nquantity = \"gyro\"\nmagnitude = 0.05\nafter = \"ABORT\"\n");
        for t in 0..1000 {
            f.observe(t, FlightMode::Hover, Some(0.1), 20.0, 0.0);
        }
        let mut v = [0.0; 3];
        assert!(!f.apply(999, 1, Quantity::Gyro, &mut v).0);
        let r = &f.records()[0];
        assert_eq!(
            (r.onset_met_s, r.unit.as_str(), r.after.as_str()),
            (None, "B", "ABORT")
        );
    }

    #[test]
    fn bad_entries_are_refused() {
        for (text, why) in [
            ("sensor = \"imu\"\nunit = \"D\"\nkind = \"stuck\"\n", "unit"),
            ("sensor = \"imu\"\nunit = 3\nkind = \"stuck\"\n", "unit 3"),
            ("sensor = \"leg\"\nunit = 8\nkind = \"open\"\n", "unit 8"),
            ("sensor = \"imu\"\nunit = \"A\"\nkind = \"open\"\n", "does not apply"),
            ("sensor = \"leg\"\nunit = 0\nkind = \"bias\"\nmagnitude = 1.0\n", "does not apply"),
            ("sensor = \"gnss\"\nunit = \"A\"\nkind = \"bias\"\nmagnitude = 1.0\n", "needs quantity"),
            ("sensor = \"gnss\"\nunit = \"A\"\nkind = \"bias\"\nquantity = \"gyro\"\nmagnitude = 1.0\n", "not a quantity"),
            ("sensor = \"altimeter\"\nunit = \"A\"\nkind = \"bias\"\nmagnitude = [1.0, 0.0, 0.0]\n", "3-vector"),
            ("sensor = \"altimeter\"\nunit = \"A\"\nkind = \"bias\"\nmagnitude = 1.0\naxis = 0\n", "axis"),
            (&format!("{S}kind = \"bias\"\nmagnitude = [1.0, 0.0, 0.0]\naxis = 0\n"), "no axis"),
            (&format!("{S}kind = \"ramp\"\nmagnitude = 1.0\n"), "needs ramp_s"),
            (&format!("{S}kind = \"bias\"\nmagnitude = 1.0\nrate = 1.0\n"), "rate does not apply"),
            (&format!("{S}kind = \"value\"\n"), "needs value"),
            (&format!("{S}kind = \"dropout\"\nprobability = 0.0\n"), "probability"),
            (&format!("{S}kind = \"noise\"\nmagnitude = -1.0\n"), ">= 0"),
            (&format!("{S}kind = \"bias\"\nmagnitude = nan\n"), "finite"),
            (&format!("{S}kind = \"stuck\"\nduration_s = 0.0\n"), "duration_s"),
            (&format!("{S}kind = \"stuck\"\nonset_s = -1.0\n"), "onset_s"),
            (&format!("{S}kind = \"stuck\"\nafter = \"below_height\"\n"), "height_m"),
            (&format!("{S}kind = \"stuck\"\nheight_m = 1.0\n"), "height_m"),
            (&format!("{S}kind = \"stuck\"\nafter = \"hover\"\n"), "flight mode"),
            (&format!("{S}kind = \"stuck\"\nspeed = 1.0\n"), "speed"),
        ] {
            let e = bad(text);
            assert!(e.contains(why), "{text}: {e}");
            // The messages name the TOML keys and values, not Rust's.
            for debug in ["Imu", "Gnss", "Altimeter", "Leg", "Bias", "Stuck", "Open", "Gyro"] {
                assert!(!e.contains(debug), "{text}: {e}");
            }
        }
        assert!(bad("sensor = \"imu\"\nunit = \"A\"\nkind = \"open\"\n")
            .contains("kind \"open\" does not apply to sensor \"imu\""));
    }

    fn table(text: &str) -> Result<Vec<FaultSpec>> {
        let t: FaultTable = toml::from_str(text).unwrap();
        validate_all(&t.faults).map(|()| t.faults)
    }

    fn refused(text: &str, why: &str) {
        let e = format!("{:#}", table(text).expect_err(text));
        assert!(e.contains(why), "{text}\n{e}");
    }

    const LEG0: &str = "[[faults]]\nsensor = \"leg\"\nunit = 0\n";
    const ALT_B: &str = "[[faults]]\nsensor = \"altimeter\"\nunit = \"B\"\n";
    const IMU_A: &str = "[[faults]]\nsensor = \"imu\"\nunit = \"A\"\n";

    #[test]
    fn contradictory_faults_are_refused() {
        // Closed and open on the same leg.
        refused(
            &format!("{LEG0}kind = \"closed\"\n{LEG0}kind = \"open\"\n"),
            "faults[0] and faults[1]: \"closed\" and \"open\" on leg 0",
        );
        // Two values on the same unit and field at once (one with every
        // quantity, one with the gyro).
        refused(
            &format!("{IMU_A}kind = \"value\"\nvalue = 1e300\n{IMU_A}kind = \"value\"\nquantity = \"gyro\"\nvalue = nan\nonset_s = 2.0\n"),
            "\"value\" and \"value\" on imu A",
        );
        // Stuck with a dropout of the same unit.
        refused(
            &format!("{ALT_B}kind = \"stuck\"\nonset_s = 1.0\nduration_s = 5.0\n{ALT_B}kind = \"dropout\"\nonset_s = 4.0\n"),
            "\"stuck\" and \"dropout\" on altimeter B",
        );
        // A value with an additive fault on the same component.
        refused(
            &format!("{IMU_A}kind = \"value\"\nquantity = \"gyro\"\naxis = 1\nvalue = 1e300\n{IMU_A}kind = \"bias\"\nquantity = \"gyro\"\nmagnitude = 0.1\n"),
            "\"value\" and \"bias\"",
        );
        // "all" meets every unit.
        refused(
            &format!("{ALT_B}kind = \"stuck\"\n[[faults]]\nsensor = \"altimeter\"\nunit = \"all\"\nkind = \"value\"\nvalue = nan\n"),
            "on altimeter the same unit",
        );
        // From different events the windows are taken to overlap.
        refused(
            &format!("{ALT_B}kind = \"stuck\"\nafter = \"HOVER\"\nduration_s = 1.0\n{ALT_B}kind = \"dropout\"\nafter = \"DIVERT\"\n"),
            "can act on the same sample",
        );
        // Duplicate ids.
        refused(
            &format!("{ALT_B}id = \"S10\"\nkind = \"bias\"\nmagnitude = 8.0\n{IMU_A}id = \"S10\"\nkind = \"stuck\"\n"),
            "faults[0] (id \"S10\") and faults[1] (id \"S10\"): the same id",
        );
    }

    #[test]
    fn compatible_faults_are_accepted() {
        for text in [
            // Additive kinds stack.
            format!("{ALT_B}kind = \"bias\"\nmagnitude = 8.0\n{ALT_B}kind = \"noise\"\nmagnitude = 0.5\n"),
            // Exclusive kinds on different units, legs, quantities or axes.
            format!("{ALT_B}kind = \"stuck\"\n[[faults]]\nsensor = \"altimeter\"\nunit = \"C\"\nkind = \"dropout\"\n"),
            format!("{LEG0}kind = \"closed\"\n[[faults]]\nsensor = \"leg\"\nunit = 1\nkind = \"open\"\n"),
            format!("{IMU_A}kind = \"value\"\nquantity = \"gyro\"\nvalue = nan\n{IMU_A}kind = \"stuck\"\nquantity = \"accel\"\n"),
            format!("{IMU_A}kind = \"value\"\nquantity = \"gyro\"\naxis = 0\nvalue = nan\n{IMU_A}kind = \"bias\"\nquantity = \"gyro\"\naxis = 2\nmagnitude = 0.1\n"),
            // One after the other from the same event.
            format!("{ALT_B}kind = \"stuck\"\nafter = \"HOVER\"\nduration_s = 1.0\n{ALT_B}kind = \"dropout\"\nafter = \"HOVER\"\nonset_s = 1.0\n"),
            format!("{LEG0}kind = \"closed\"\nduration_s = 2.0\n{LEG0}kind = \"open\"\nonset_s = 2.0\n"),
            // The same kind on a leg twice, and entries without ids.
            format!("{LEG0}kind = \"closed\"\n{LEG0}kind = \"closed\"\nonset_s = 1.0\n"),
        ] {
            table(&text).unwrap_or_else(|e| panic!("{text}\n{e:#}"));
        }
    }

    /// Stacked additive faults add up, in table order.
    #[test]
    fn additive_faults_stack() {
        let specs = table(&format!(
            "{ALT_B}kind = \"bias\"\nmagnitude = 8.0\n{ALT_B}kind = \"ramp\"\nmagnitude = -2.0\nramp_s = 2.0\n{ALT_B}kind = \"drift\"\nrate = 0.5\n"
        ))
        .unwrap();
        let mut f = Faults::new(&specs, 1);
        let mut r = [10.0];
        assert_eq!(f.apply(1000, 1, Quantity::Range, &mut r), (true, false));
        assert_eq!(r, [10.0 + 8.0 - 1.0 + 0.5]);
    }

    /// `unit = "all"` noise and intermittent dropout draw each unit from its
    /// own stream: a unit's draws are those of the same fault on that unit
    /// alone, whatever happens to the other units.
    #[test]
    fn all_units_draw_their_own_streams() {
        let all = "sensor = \"gnss\"\nunit = \"all\"\nkind = \"noise\"\nquantity = \"position\"\nmagnitude = 1.0\n";
        let solo = "sensor = \"gnss\"\nunit = \"B\"\nkind = \"noise\"\nquantity = \"position\"\nmagnitude = 1.0\n";
        let (mut fa, mut fb) = (one(all), one(solo));
        let mut seen = Vec::new();
        for k in 0..50 {
            let tick = 100 * k;
            // A and C draw (or not, every other epoch) before B: B is unmoved.
            let mut a = [0.0; 3];
            if k % 2 == 0 {
                fa.apply(tick, 0, Quantity::Position, &mut a);
            }
            let (mut b, mut b_solo, mut c) = ([0.0; 3], [0.0; 3], [0.0; 3]);
            fa.apply(tick, 1, Quantity::Position, &mut b);
            fa.apply(tick, 2, Quantity::Position, &mut c);
            fb.apply(tick, 1, Quantity::Position, &mut b_solo);
            assert_eq!(b, b_solo);
            assert_ne!(b, c);
            seen.push(b[0]);
        }
        assert!(seen.iter().any(|&x| x != 0.0));
        let drop = |u: &str| {
            format!("sensor = \"gnss\"\nunit = \"{u}\"\nkind = \"dropout\"\nprobability = 0.5\n")
        };
        let (mut fa, mut fc) = (one(&drop("all")), one(&drop("C")));
        let lost: Vec<bool> = (0..200)
            .map(|k| {
                fa.dropped(100 * k, Sensor::Gnss, 0);
                let c = fa.dropped(100 * k, Sensor::Gnss, 2);
                assert_eq!(c, fc.dropped(100 * k, Sensor::Gnss, 2));
                c
            })
            .collect();
        assert!(lost.iter().any(|&l| l) && lost.iter().any(|&l| !l));
    }
}
