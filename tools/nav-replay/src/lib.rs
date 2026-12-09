//! The Rust side of the navigation cross-check (docs/nav.md section 10.3):
//!
//! * [`replay`]: runs the Rust filter ([`hs_nav`]) over a sensor replay log
//!   (`.hssens`, section 10.1) and writes its nav output (`.hsnav`, section
//!   10.2) as implementation 2; with `management.enabled = true` the frames
//!   go through the measurement management of section 12 first, and the
//!   management records can be written as JSON lines ([`management_json`]);
//! * [`compare_files`]: applies the agreement test of section 8.3 to two nav
//!   output files made from the same log and configuration by different
//!   implementations.
//!
//! The binaries `hs-nav-replay` and `hs-nav-compare` are thin wrappers.

use std::fmt;
use std::io::{BufReader, Write};
use std::path::Path;
use std::time::{Duration, Instant};

use anyhow::{bail, Context, Result};
use hs_msgs::{Message, NavStatus, SensorFrame};
use hs_nav::compare::{Comparison, Difference, Quantity, Tolerance, Values};
use hs_nav::management::{Event, MgmtRecord};
use hs_nav::{ManagedNavFilter, MgmtParams, Params, UnitsFrame, VehicleUnitValues, VehicleValues};
use hs_sensorlog::{
    config_hash, fnv1a64, implementation, NavOutputHeader, NavOutputReader, NavRecord,
    SensorLogReader, FILE_HEADER_SIZE,
};

/// Name of a nav output file's implementation code.
pub fn implementation_name(code: u16) -> String {
    match code {
        implementation::FSW_CPP => "fsw C++".into(),
        implementation::RUST => "Rust".into(),
        implementation::PYTHON_REFERENCE => "Python reference".into(),
        implementation::UNSPECIFIED => "unspecified".into(),
        other => format!("unknown ({other})"),
    }
}

/// Name of a `nav_status` wire value.
pub fn status_name(value: u8) -> String {
    match NavStatus::from_repr(value) {
        Some(s) => format!("{s:?}").to_uppercase(),
        None => format!("unknown ({value})"),
    }
}

// ---------------------------------------------------------------------------
// Configuration
// ---------------------------------------------------------------------------

/// The three configuration files, read strictly and checked by their own
/// readers (docs/nav.md section 9), and their config hashes.
#[derive(Debug, Clone)]
pub struct Config {
    /// What the filter reads.
    pub params: Params,
    /// What measurement management reads (docs/nav.md section 12); it
    /// applies if `mgmt.enabled`.
    pub mgmt: MgmtParams,
    /// `config_hash` of vehicle.toml.
    pub vehicle_hash: u64,
    /// `config_hash` of site.toml.
    pub site_hash: u64,
    /// `config_hash` of nav.toml.
    pub nav_hash: u64,
}

fn read_text(kind: &str, path: &Path) -> Result<(String, u64)> {
    let text = std::fs::read_to_string(path)
        .with_context(|| format!("reading {kind} file {}", path.display()))?;
    let hash = config_hash(text.as_bytes());
    Ok((text, hash))
}

impl Config {
    /// Reads `vehicle.toml` (hs-sim's strict reader), `site.toml`
    /// ([`hs_site`]) and `nav.toml` ([`hs_navcfg`], with the checks of
    /// section 9.2).
    pub fn load(vehicle: &Path, site: &Path, nav: &Path) -> Result<Self> {
        let (text, vehicle_hash) = read_text("vehicle", vehicle)?;
        let v = hs_sim::config::VehicleConfig::parse(&text)
            .with_context(|| format!("in vehicle file {}", vehicle.display()))?;
        let (text, site_hash) = read_text("site", site)?;
        let s = hs_site::SiteConfig::parse(&text)
            .with_context(|| format!("in site file {}", site.display()))?;
        let (text, nav_hash) = read_text("nav", nav)?;
        let n = hs_navcfg::NavConfig::parse(&text)
            .with_context(|| format!("in nav file {}", nav.display()))?;
        let vehicle_values = VehicleValues {
            g0_mps2: v.environment.g0_mps2,
            com_height_above_base_m: v.geometry.com_height_above_base_m,
            gyro_noise_density_radps_rthz: v.sensors.imu.gyro_noise_density_radps_rthz,
            gyro_bias_instability_radps: v.sensors.imu.gyro_bias_instability_radps,
            accel_noise_density_mps2_rthz: v.sensors.imu.accel_noise_density_mps2_rthz,
            accel_bias_instability_mps2: v.sensors.imu.accel_bias_instability_mps2,
            gnss_position_sigma_m: v.sensors.gnss.position_sigma_m,
            gnss_velocity_sigma_mps: v.sensors.gnss.velocity_sigma_mps,
            gnss_antenna_body_m: v.sensors.gnss.antenna_body_m[0],
            altimeter_max_range_m: v.sensors.altimeter.max_range_m,
            altimeter_sigma_m: v.sensors.altimeter.sigma_m,
            altimeter_mount_body_m: v.sensors.altimeter.mount_body_m[0],
        };
        let (imu, gnss, alt) = (&v.sensors.imu, &v.sensors.gnss, &v.sensors.altimeter);
        let unit_values = VehicleUnitValues {
            imu_mount_body_m: imu.mount_body_m,
            imu_misalignment_rad: imu.misalignment_rad,
            gyro_range_radps: imu.gyro_range_radps,
            accel_range_mps2: imu.accel_range_mps2,
            accel_noise_density_mps2_rthz: imu.accel_noise_density_mps2_rthz,
            gyro_noise_density_radps_rthz: imu.gyro_noise_density_radps_rthz,
            accel_bias_instability_mps2: imu.accel_bias_instability_mps2,
            gyro_bias_instability_radps: imu.gyro_bias_instability_radps,
            gnss_antenna_body_m: gnss.antenna_body_m,
            gnss_position_range_m: gnss.position_range_m,
            gnss_velocity_range_mps: gnss.velocity_range_mps,
            gnss_position_sigma_m: gnss.position_sigma_m,
            gnss_position_bias_sigma_m: gnss.position_bias_sigma_m,
            gnss_velocity_sigma_mps: gnss.velocity_sigma_mps,
            altimeter_mount_body_m: alt.mount_body_m,
            altimeter_max_range_m: alt.max_range_m,
            altimeter_sigma_m: alt.sigma_m,
            altimeter_bias_sigma_m: alt.bias_sigma_m,
        };
        Ok(Self {
            params: Params::from_config(&vehicle_values, &s, &n),
            mgmt: MgmtParams::from_config(&unit_values, &n),
            vehicle_hash,
            site_hash,
            nav_hash,
        })
    }
}

// ---------------------------------------------------------------------------
// Replay
// ---------------------------------------------------------------------------

/// What a replay did and how long it took.
#[derive(Debug, Clone)]
pub struct ReplayStats {
    /// Records written (one per SensorFrame of the log).
    pub frames: u64,
    /// Frames ignored by section 4.2, step 1 (not after the previous one).
    pub ignored: u64,
    /// Wall time of the whole replay: decoding, filtering, encoding and
    /// writing every record (not reading the configuration).
    pub elapsed: Duration,
    /// Wall time of each `NavFilter::step` call, in frame order.
    pub step_times: Vec<Duration>,
    /// The last record.
    pub last: NavRecord,
    /// Header mismatches between the log and the given configuration.
    pub warnings: Vec<String>,
    /// Measurement management applied (docs/nav.md section 12).
    pub managed: bool,
    /// Every management event: `(frame, met_us, event)`.
    pub events: Vec<(u64, u64, Event)>,
    /// The last management record, with management on.
    pub last_management: Option<MgmtRecord>,
}

impl ReplayStats {
    /// Frames per second over [`ReplayStats::elapsed`].
    pub fn throughput_fps(&self) -> f64 {
        self.frames as f64 / self.elapsed.as_secs_f64().max(1e-12)
    }

    /// The `p`-quantile (0..=1) of the step times, nearest rank.
    pub fn step_quantile(&self, p: f64) -> Duration {
        let mut v = self.step_times.clone();
        v.sort_unstable();
        if v.is_empty() {
            return Duration::ZERO;
        }
        let rank = ((p * v.len() as f64).ceil() as usize).clamp(1, v.len());
        v[rank - 1]
    }

    /// Mean step time.
    pub fn step_mean(&self) -> Duration {
        if self.step_times.is_empty() {
            return Duration::ZERO;
        }
        self.step_times.iter().sum::<Duration>() / self.step_times.len() as u32
    }

    /// The summary as JSON (`hs-nav-replay --stats`).
    pub fn to_json(&self) -> serde_json::Value {
        let us = |d: Duration| d.as_secs_f64() * 1e6;
        serde_json::json!({
            "frames": self.frames,
            "ignored_frames": self.ignored,
            "elapsed_s": self.elapsed.as_secs_f64(),
            "throughput_frames_per_s": self.throughput_fps(),
            "step_us": {
                "mean": us(self.step_mean()),
                "p50": us(self.step_quantile(0.5)),
                "p99": us(self.step_quantile(0.99)),
                "max": us(self.step_quantile(1.0)),
            },
            "final_status": status_name(self.last.nav_status),
            "final_counts": self.last.counts,
            "warnings": self.warnings,
            "management": self.managed.then(|| serde_json::json!({
                "events": self.events.iter().map(|(frame, met_us, e)| serde_json::json!({
                    "frame": frame, "met_us": met_us, "event": e.name(),
                    "value": serde_json::from_str::<serde_json::Value>(&event_value(e))
                        .expect("an event value is JSON"),
                })).collect::<Vec<_>>(),
                "final": self.last_management.as_ref().map(|r| {
                    serde_json::from_str::<serde_json::Value>(&management_json(r))
                        .expect("a management record is JSON")
                }),
            })),
        })
    }
}

/// A float as Python's `repr` spells it (shortest round-trip digits; fixed
/// notation for decimal exponents -4 < e <= 16, else `d.ddde±XX`), and
/// non-finite values as the strings `"nan"`, `"inf"`, `"-inf"`, as
/// `replay_ref.py`'s `json_safe` writes them.
pub fn py_float(x: f64) -> String {
    if x.is_nan() {
        return "\"nan\"".into();
    }
    if x.is_infinite() {
        return if x > 0.0 { "\"inf\"" } else { "\"-inf\"" }.into();
    }
    let sign = if x.is_sign_negative() { "-" } else { "" };
    if x == 0.0 {
        return format!("{sign}0.0");
    }
    // `{:e}` gives the shortest round-trip digits: "1.1478020213544369e-5".
    let e = format!("{:e}", x.abs());
    let (mantissa, exp) = e.split_once('e').expect("{:e} has an exponent");
    let exp: i32 = exp.parse().expect("an integer exponent");
    let digits: String = mantissa.chars().filter(|c| *c != '.').collect();
    let n = digits.len() as i32;
    let point = exp + 1; // the value is 0.DIGITS x 10^point
    if -4 < point && point <= 16 {
        if point <= 0 {
            format!("{sign}0.{}{digits}", "0".repeat((-point) as usize))
        } else if point >= n {
            format!("{sign}{digits}{}.0", "0".repeat((point - n) as usize))
        } else {
            let (a, b) = digits.split_at(point as usize);
            format!("{sign}{a}.{b}")
        }
    } else {
        let (a, b) = digits.split_at(1);
        let frac = if b.is_empty() {
            String::new()
        } else {
            format!(".{b}")
        };
        let esign = if exp < 0 { '-' } else { '+' };
        format!("{sign}{a}{frac}e{esign}{:02}", exp.abs())
    }
}

fn list<T>(items: impl IntoIterator<Item = T>, f: impl Fn(T) -> String) -> String {
    let v: Vec<String> = items.into_iter().map(f).collect();
    format!("[{}]", v.join(", "))
}

fn object(fields: &[(&str, String)]) -> String {
    let v: Vec<String> = fields
        .iter()
        .map(|(k, v)| format!("\"{k}\": {v}"))
        .collect();
    format!("{{{}}}", v.join(", "))
}

fn floats(a: &[f64]) -> String {
    list(a.iter().copied(), py_float)
}

fn ints<T: fmt::Display>(a: &[T]) -> String {
    list(a.iter(), |v| v.to_string())
}

/// An event's value as the reference writes it (`tools/nav/mm_ref.py`): an
/// integer for `SENSOR_ISOLATED`, a float for `GNSS_CALIBRATED` and for
/// `NAV_MONITOR_CHANGE` (`float(flags)`).
pub fn event_value(e: &Event) -> String {
    match *e {
        Event::SensorIsolated(v) => v.to_string(),
        Event::NavMonitorChange(v) => py_float(f64::from(v)),
        Event::GnssCalibrated(v) => py_float(v),
    }
}

/// A management record as one JSON object, byte for byte as `replay_ref.py`
/// writes `json.dumps(json_safe(MgmtRecord.to_json()))` (`tools/nav/mm_ref.py`):
/// the keys in `to_json`'s order (`set_status`, `health`, `isolation`,
/// `statistic`, `excluded`, `gnss_calibrated`, `gnss_calibration_m`,
/// `monitor_flags`, `events`, `fused`), kinds in the order IMU, GNSS,
/// altimeter, events as `[name, value]` ([`event_value`]), the fused frame
/// without `tick` and `met_us`, separators `", "` and `": "`, integers as
/// integers and floats as [`py_float`] spells them.
pub fn management_json(r: &MgmtRecord) -> String {
    let f = &r.fused;
    let b = |v: bool| if v { "true" } else { "false" }.to_string();
    let fused = [
        (
            "imu_specific_force_mps2",
            floats(&f.imu_specific_force_mps2),
        ),
        ("imu_angular_rate_radps", floats(&f.imu_angular_rate_radps)),
        ("imu_valid", b(f.imu_valid)),
        ("gnss_position_m", floats(&f.gnss_position_m)),
        ("gnss_velocity_mps", floats(&f.gnss_velocity_mps)),
        ("gnss_valid", b(f.gnss_valid)),
        ("gnss_fix_count", f.gnss_fix_count.to_string()),
        ("gnss_time_met_us", f.gnss_time_met_us.to_string()),
        ("altimeter_range_m", py_float(f.altimeter_range_m)),
        ("altimeter_valid", b(f.altimeter_valid)),
        ("altimeter_count", f.altimeter_count.to_string()),
        ("altimeter_time_met_us", f.altimeter_time_met_us.to_string()),
    ];
    let record = [
        ("set_status", ints(&r.set_status)),
        ("health", list(r.health.iter(), |k| ints(k))),
        ("isolation", list(r.isolation.iter(), |k| ints(k))),
        ("statistic", list(r.statistic.iter(), |k| floats(k))),
        ("excluded", list(r.excluded.iter(), |k| ints(k))),
        ("gnss_calibrated", b(r.gnss_calibrated)),
        (
            "gnss_calibration_m",
            list(r.gnss_calibration_m.iter(), |k| floats(k)),
        ),
        ("monitor_flags", r.monitor_flags.to_string()),
        (
            "events",
            list(r.events.as_slice().iter(), |e| {
                format!("[\"{}\", {}]", e.name(), event_value(e))
            }),
        ),
        ("fused", object(&fused)),
    ];
    object(&record)
}

/// Runs the Rust filter over the sensor log `log` (the whole file) and writes
/// the nav output to `out`: the header (implementation 2), then one record
/// per SensorFrame, ignored frames included. With management on (the
/// configuration's `mgmt.enabled`) the frames go through measurement
/// management first (docs/nav.md section 12), and `management`, if given,
/// receives one JSON line per frame ([`management_json`]).
pub fn replay<W: Write>(log: &[u8], config: &Config, out: W) -> Result<ReplayStats> {
    replay_managed(log, config, out, None::<std::io::Sink>)
}

/// [`replay`], also writing the management records as JSON lines to
/// `management` (nothing with management off).
pub fn replay_managed<W: Write, M: Write>(
    log: &[u8],
    config: &Config,
    mut out: W,
    mut management: Option<M>,
) -> Result<ReplayStats> {
    let start = Instant::now();
    let mut reader = SensorLogReader::new(log).context("reading the sensor log header")?;
    let h = reader.header();
    let mut warnings = Vec::new();
    if h.vehicle_hash != config.vehicle_hash {
        warnings.push(format!(
            "the log was recorded with another vehicle.toml (hash {:#018x}, given {:#018x})",
            h.vehicle_hash, config.vehicle_hash
        ));
    }
    if h.site_hash != config.site_hash {
        warnings.push(format!(
            "the log was recorded with another site.toml (hash {:#018x}, given {:#018x})",
            h.site_hash, config.site_hash
        ));
    }
    if h.schema_hash != hs_msgs::SCHEMA_HASH {
        warnings.push(format!(
            "the log's packets use schema {:#018x}, this build decodes {:#018x}",
            h.schema_hash,
            hs_msgs::SCHEMA_HASH
        ));
    }
    let header = NavOutputHeader {
        implementation: implementation::RUST,
        sensor_log_hash: fnv1a64(log),
        vehicle_hash: config.vehicle_hash,
        site_hash: config.site_hash,
        nav_hash: config.nav_hash,
        schema_hash: hs_msgs::SCHEMA_HASH,
    };
    out.write_all(&header.encode())?;

    let mut nav = ManagedNavFilter::new(config.params.clone(), Some(config.mgmt.clone()))?;
    let managed = nav.managed();
    let mut events = Vec::new();
    let mut last_management = None;
    let mut step_times = Vec::with_capacity(log.len() / (2 + SensorFrame::PACKET_SIZE) + 1);
    let mut offset = FILE_HEADER_SIZE as u64;
    let mut frames = 0u64;
    let mut ignored = 0u64;
    let mut last_met: Option<u64> = None;
    let mut last = NavRecord::default();
    while let Some(packet) = reader.next_packet()? {
        let (f, meta) = SensorFrame::decode(&packet).map_err(|e| {
            anyhow::anyhow!("record {frames} at byte {offset}: not a valid SensorFrame ({e})")
        })?;
        offset += 2 + packet.len() as u64;
        let frame = UnitsFrame::from_packet(&meta, &f);
        if last_met.is_some_and(|m| frame.met_us <= m) {
            ignored += 1;
        } else {
            last_met = Some(frame.met_us);
        }
        let t0 = Instant::now();
        let (record, mr) = nav.step(&frame);
        step_times.push(t0.elapsed());
        out.write_all(&record.encode())?;
        last = record.clone();
        if let Some(mr) = mr {
            for e in mr.events.as_slice() {
                events.push((frames, frame.met_us, *e));
            }
            if let Some(m) = management.as_mut() {
                m.write_all(management_json(mr).as_bytes())?;
                m.write_all(b"\n")?;
            }
            last_management = Some(*mr);
        }
        frames += 1;
    }
    out.flush()?;
    if let Some(m) = management.as_mut() {
        m.flush()?;
    }
    Ok(ReplayStats {
        frames,
        ignored,
        elapsed: start.elapsed(),
        step_times,
        last,
        warnings,
        managed,
        events,
        last_management,
    })
}

/// [`replay`] from and to files, and the replay's [`ReplayStats::to_json`]
/// to `stats` if given. The output is written next to `output` and renamed
/// into place last, so a failed replay leaves neither a partial nav output
/// file nor stats behind: on success both files exist, on failure neither.
pub fn replay_file(
    log: &Path,
    config: &Config,
    output: &Path,
    stats: Option<&Path>,
) -> Result<ReplayStats> {
    replay_file_managed(log, config, output, stats, None)
}

/// [`replay_file`], also writing the management records as JSON lines to
/// `management` if given (with management off the file is empty). Like the
/// output, it appears only when the replay is complete.
pub fn replay_file_managed(
    log: &Path,
    config: &Config,
    output: &Path,
    stats: Option<&Path>,
    management: Option<&Path>,
) -> Result<ReplayStats> {
    let bytes =
        std::fs::read(log).with_context(|| format!("reading sensor log {}", log.display()))?;
    let mut tmp = output.as_os_str().to_owned();
    tmp.push(".partial");
    let tmp = std::path::PathBuf::from(tmp);
    let mgmt_tmp = management.map(|m| {
        let mut t = m.as_os_str().to_owned();
        t.push(".partial");
        std::path::PathBuf::from(t)
    });
    let mut stats_written = false;
    let result = (|| {
        let file =
            std::fs::File::create(&tmp).with_context(|| format!("creating {}", tmp.display()))?;
        let mgmt_file = match &mgmt_tmp {
            Some(t) => Some(std::io::BufWriter::new(
                std::fs::File::create(t).with_context(|| format!("creating {}", t.display()))?,
            )),
            None => None,
        };
        let replayed = replay_managed(&bytes, config, std::io::BufWriter::new(file), mgmt_file)
            .with_context(|| format!("replaying {}", log.display()))?;
        if let (Some(t), Some(m)) = (&mgmt_tmp, management) {
            std::fs::rename(t, m)
                .with_context(|| format!("renaming {} to {}", t.display(), m.display()))?;
        }
        if let Some(path) = stats {
            std::fs::write(path, format!("{:#}\n", replayed.to_json()))
                .with_context(|| format!("writing {}", path.display()))?;
            stats_written = true;
        }
        std::fs::rename(&tmp, output)
            .with_context(|| format!("renaming {} to {}", tmp.display(), output.display()))?;
        Ok(replayed)
    })();
    if result.is_err() {
        let _ = std::fs::remove_file(&tmp);
        if let Some(t) = &mgmt_tmp {
            let _ = std::fs::remove_file(t);
        }
        if let Some(m) = management {
            let _ = std::fs::remove_file(m);
        }
        if let (true, Some(path)) = (stats_written, stats) {
            let _ = std::fs::remove_file(path);
        }
    }
    result
}

// ---------------------------------------------------------------------------
// Comparison
// ---------------------------------------------------------------------------

/// Why two files were not compared, or could not be read.
#[derive(Debug)]
pub enum CompareError {
    /// The headers say the files do not come from the same input.
    Refused(String),
    /// Both headers name this implementation code (see
    /// [`CompareOptions::same_implementation`]).
    SameImplementation(u16),
    /// A file could not be read.
    Failed(anyhow::Error),
}

impl fmt::Display for CompareError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Refused(s) => write!(f, "refused: {s}"),
            Self::SameImplementation(code) => write!(
                f,
                "refused: both files were written by implementation {code} ({}): an \
                 implementation compared with itself cross-checks nothing",
                implementation_name(*code)
            ),
            Self::Failed(e) => write!(f, "{e:#}"),
        }
    }
}

impl std::error::Error for CompareError {}

/// The result of comparing two nav output files.
#[derive(Debug, Clone)]
pub struct CompareOutcome {
    /// Reference file header (`b` in section 8.3).
    pub reference: NavOutputHeader,
    /// Candidate file header (`a`).
    pub candidate: NavOutputHeader,
    /// Records in the reference file.
    pub reference_records: usize,
    /// Records in the candidate file.
    pub candidate_records: usize,
    /// Record-by-record comparison over the common length.
    pub comparison: Comparison,
    /// Header differences that do not prevent the comparison.
    pub warnings: Vec<String>,
}

impl CompareOutcome {
    /// Both files have the same records within section 8.3.
    pub fn agree(&self) -> bool {
        self.comparison.agree() && self.reference_records == self.candidate_records
    }

    /// The first difference: the first record that differs, or the first
    /// record only one file has.
    pub fn first_difference(&self) -> Option<String> {
        if let Some(d) = &self.comparison.first {
            return Some(d.to_string());
        }
        if self.reference_records != self.candidate_records {
            return Some(format!(
                "frame {}: record count: reference {}, candidate {}",
                self.reference_records.min(self.candidate_records),
                self.reference_records,
                self.candidate_records
            ));
        }
        None
    }

    /// The comparison as JSON (`hs-nav-compare --json`).
    pub fn to_json(&self, reference: &Path, candidate: &Path) -> serde_json::Value {
        let c = &self.comparison;
        let num = |x: f64| {
            if x.is_finite() {
                serde_json::json!(x)
            } else {
                serde_json::json!(x.to_string())
            }
        };
        let mut worst = serde_json::Map::new();
        for (i, w) in c.state.iter().enumerate() {
            worst.insert(
                hs_nav::compare::STATE_NAMES[i].to_string(),
                serde_json::json!({"value": num(w.normalized), "frame": w.frame, "tick": w.tick}),
            );
        }
        worst.insert(
            "covariance".into(),
            serde_json::json!({
                "value": num(c.covariance.normalized),
                "frame": c.covariance.frame,
                "tick": c.covariance.tick,
                "element": [c.covariance.element.0, c.covariance.element.1],
            }),
        );
        let (state, q) = c.worst_state();
        let first = c.first.map(|d| difference_json(&d, num));
        let file = |path: &Path, h: &NavOutputHeader, records: usize| {
            serde_json::json!({
                "path": path.display().to_string(),
                "implementation": h.implementation,
                "implementation_name": implementation_name(h.implementation),
                "records": records,
            })
        };
        serde_json::json!({
            "reference": file(reference, &self.reference, self.reference_records),
            "candidate": file(candidate, &self.candidate, self.candidate_records),
            "sensor_log_hash": format!("{:#018x}", self.reference.sensor_log_hash),
            "tolerance": {
                "state_relative": c.tolerance().state_relative,
                "quaternion_absolute": c.tolerance().quaternion_absolute,
                "covariance_relative": c.tolerance().covariance_relative,
            },
            "agree": self.agree(),
            "frames_compared": c.frames,
            "differing_frames": c.differing_frames,
            "first_difference": first,
            "first_difference_text": self.first_difference(),
            "max_normalized": {
                "state": num(state.normalized),
                "quaternion": num(q.normalized),
                "covariance": num(c.covariance.normalized),
            },
            "max_normalized_by_quantity": worst,
            "warnings": self.warnings,
        })
    }
}

fn difference_json(d: &Difference, num: impl Fn(f64) -> serde_json::Value) -> serde_json::Value {
    let mut v = serde_json::json!({
        "frame": d.frame,
        "tick": d.tick,
        "met_us": d.met_us,
        "quantity": d.quantity.to_string(),
    });
    match d.values {
        Values::Integer {
            reference,
            candidate,
        } => {
            v["reference"] = serde_json::json!(reference);
            v["candidate"] = serde_json::json!(candidate);
        }
        Values::Float {
            reference,
            candidate,
            normalized,
            tolerance,
        } => {
            v["reference"] = num(reference);
            v["candidate"] = num(candidate);
            v["normalized"] = num(normalized);
            v["tolerance"] = num(tolerance);
        }
    }
    if let Quantity::Covariance(i, j) = d.quantity {
        v["element"] = serde_json::json!([i, j]);
    }
    v
}

fn open_nav(path: &Path) -> Result<NavOutputReader<BufReader<std::fs::File>>> {
    let file = std::fs::File::open(path).with_context(|| format!("opening {}", path.display()))?;
    NavOutputReader::new(BufReader::new(file))
        .with_context(|| format!("reading {}", path.display()))
}

/// Options of [`compare_files`].
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct CompareOptions {
    /// The tolerances of section 8.3.
    pub tolerance: Tolerance,
    /// Compare two outputs of the same implementation (regression use)
    /// instead of refusing them: such a comparison does not cross-check
    /// anything.
    pub same_implementation: bool,
}

/// Compares two nav output files record by record (docs/nav.md section
/// 8.3), `reference` as `b` and `candidate` as `a`. Refuses files whose
/// headers name different sensor logs or configuration files, and, unless
/// [`CompareOptions::same_implementation`], files that name the same
/// implementation: comparing an implementation with itself, or a file with
/// itself, would agree whatever the filter does.
pub fn compare_files(
    reference: &Path,
    candidate: &Path,
    options: CompareOptions,
) -> Result<CompareOutcome, CompareError> {
    let mut b = open_nav(reference).map_err(CompareError::Failed)?;
    let mut a = open_nav(candidate).map_err(CompareError::Failed)?;
    let (hb, ha) = (b.header(), a.header());
    let mut refused = Vec::new();
    for (what, x, y) in [
        ("input sensor log", hb.sensor_log_hash, ha.sensor_log_hash),
        ("vehicle.toml", hb.vehicle_hash, ha.vehicle_hash),
        ("site.toml", hb.site_hash, ha.site_hash),
        ("nav.toml", hb.nav_hash, ha.nav_hash),
    ] {
        if x != y {
            refused.push(format!("{what} hash {x:#018x} vs {y:#018x}"));
        }
    }
    if !refused.is_empty() {
        return Err(CompareError::Refused(format!(
            "the files were not made from the same input: {}",
            refused.join("; ")
        )));
    }
    if hb.implementation == ha.implementation && !options.same_implementation {
        return Err(CompareError::SameImplementation(hb.implementation));
    }
    let mut warnings = Vec::new();
    if hb.schema_hash != ha.schema_hash {
        warnings.push(format!(
            "the writers were built from different packet schemas ({:#018x} vs {:#018x})",
            hb.schema_hash, ha.schema_hash
        ));
    }
    let mut comparison = Comparison::new(options.tolerance);
    let (mut nb, mut na) = (0usize, 0usize);
    loop {
        let rb = b
            .next_record()
            .with_context(|| format!("reading {}", reference.display()))
            .map_err(CompareError::Failed)?;
        let ra = a
            .next_record()
            .with_context(|| format!("reading {}", candidate.display()))
            .map_err(CompareError::Failed)?;
        nb += usize::from(rb.is_some());
        na += usize::from(ra.is_some());
        match (rb, ra) {
            (Some(rb), Some(ra)) => {
                comparison.add(&rb, &ra);
            }
            (None, None) => break,
            // Count the rest of the longer file.
            (Some(_), None) => {
                while b
                    .next_record()
                    .map_err(|e| CompareError::Failed(e.into()))?
                    .is_some()
                {
                    nb += 1;
                }
                break;
            }
            (None, Some(_)) => {
                while a
                    .next_record()
                    .map_err(|e| CompareError::Failed(e.into()))?
                    .is_some()
                {
                    na += 1;
                }
                break;
            }
        }
    }
    Ok(CompareOutcome {
        reference: hb,
        candidate: ha,
        reference_records: nb,
        candidate_records: na,
        comparison,
        warnings,
    })
}

/// Fails unless `path` exists (used for friendlier CLI errors).
pub fn require_file(path: &Path, what: &str) -> Result<()> {
    if !path.is_file() {
        bail!("{what} {} does not exist", path.display());
    }
    Ok(())
}
