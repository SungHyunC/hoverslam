//! `config/nav.toml`: navigation filter tuning (docs/nav.md section 9).
//!
//! Unknown and missing keys are errors (`deny_unknown_fields`, no defaults),
//! and [`NavConfig::validate`] applies exactly the checks of docs/nav.md
//! section 9.2, which fsw's C++ loader and the Python reference filter apply
//! too. hs-sim reads the file to refuse scenarios the filter is not built
//! for: a GNSS latency above `fusion.max_gnss_latency_s`, or a vehicle that
//! starts on the pad with a heading other than `alignment.initial_yaw_rad`.
//!
//! ```
//! let nav = hs_navcfg::NavConfig::baseline();
//! assert_eq!(nav.fusion.lag_frames, 7);
//! assert!(nav.validate(hs_navcfg::FRAME_PERIOD_US).is_ok());
//! ```

use std::path::Path;

use anyhow::{ensure, Context, Result};
use serde::{Deserialize, Deserializer};

/// A 3-vector key: an array of exactly three numbers. `[f64; 3]` alone would
/// read the first three elements of a longer array and drop the rest
/// (docs/nav.md section 9.2: a reader refuses a malformed file).
fn exactly_three<'de, D: Deserializer<'de>>(d: D) -> std::result::Result<[f64; 3], D::Error> {
    let v = Vec::<f64>::deserialize(d)?;
    <[f64; 3]>::try_from(v.as_slice()).map_err(|_| {
        serde::de::Error::custom(format!(
            "must be an array of 3 numbers, not {} elements",
            v.len()
        ))
    })
}

/// Nav file schema version this reader understands (2: the GNSS and
/// altimeter bias keys; 3: measurement management and monitors).
pub const SCHEMA_VERSION: u32 = 3;
/// Largest comparison window and persistence count the readers accept.
pub const MAX_MANAGEMENT_COUNT: u32 = 1000;
/// SensorFrame period of the stage-2 configuration [us]: `fsw_rate_divider /
/// physics_rate_hz` = 10 / 1000 Hz (docs/icd.md section 3).
pub const FRAME_PERIOD_US: u64 = 10_000;
/// Largest fixed lag the readers accept [frames].
pub const MAX_LAG_FRAMES: u32 = 64;
/// Largest `fusion.max_gnss_latency_s` and `fusion.gnss_outage_degraded_s`
/// [s] (docs/nav.md section 9.2), checked before [`seconds_to_us`] converts
/// them.
pub const MAX_DURATION_S: f64 = 3600.0;

/// The whole nav file.
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct NavConfig {
    /// `[nav]`
    pub nav: NavSection,
    /// `[alignment]`
    pub alignment: Alignment,
    /// `[process]`
    pub process: Process,
    /// `[fusion]`
    pub fusion: Fusion,
    /// `[gating]`
    pub gating: Gating,
    /// `[altimeter]`
    pub altimeter: Altimeter,
    /// `[zupt]`
    pub zupt: Zupt,
    /// `[recovery]`
    pub recovery: Recovery,
    /// `[management]`
    pub management: Management,
    /// `[imu_management]`
    pub imu_management: ImuManagement,
    /// `[gnss_management]`
    pub gnss_management: GnssManagement,
    /// `[altimeter_management]`
    pub altimeter_management: AltimeterManagement,
    /// `[monitor]`
    pub monitor: Monitor,
}

/// `[nav]`
#[derive(Debug, Clone, PartialEq, Eq, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct NavSection {
    /// File schema version; this reader understands [`SCHEMA_VERSION`].
    pub schema_version: u32,
}

/// `[alignment]`
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
#[allow(missing_docs)]
pub struct Alignment {
    pub frames: u32,
    pub initial_yaw_rad: f64,
    #[serde(deserialize_with = "exactly_three")]
    pub position_sigma_m: [f64; 3],
    pub velocity_sigma_mps: f64,
    pub tilt_sigma_rad: f64,
    pub yaw_sigma_rad: f64,
    #[serde(deserialize_with = "exactly_three")]
    pub gnss_bias_sigma_m: [f64; 3],
    pub altimeter_bias_sigma_m: f64,
}

/// `[process]`
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
#[allow(missing_docs)]
pub struct Process {
    pub accel_bias_random_walk_mps2_rts: f64,
    pub gyro_bias_random_walk_radps_rts: f64,
    pub gnss_bias_random_walk_m_rts: f64,
    pub altimeter_bias_random_walk_m_rts: f64,
}

/// `[fusion]`
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
#[allow(missing_docs)]
pub struct Fusion {
    pub lag_frames: u32,
    pub max_gnss_latency_s: f64,
    pub gnss_outage_degraded_s: f64,
}

/// `[gating]`
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
#[allow(missing_docs)]
pub struct Gating {
    pub gnss_position_chi2: f64,
    pub gnss_velocity_chi2: f64,
    pub altimeter_chi2: f64,
    pub zupt_chi2: f64,
}

/// `[altimeter]`
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
#[allow(missing_docs)]
pub struct Altimeter {
    pub min_range_m: f64,
    pub max_tilt_rad: f64,
}

/// `[zupt]`
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
#[allow(missing_docs)]
pub struct Zupt {
    pub window_frames: u32,
    pub max_specific_force_error_mps2: f64,
    pub max_rate_radps: f64,
    pub max_base_height_m: f64,
    pub max_speed_mps: f64,
    pub sigma_mps: f64,
}

/// `[recovery]`
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
#[allow(missing_docs)]
pub struct Recovery {
    pub gnss_reject_limit: u32,
    pub altimeter_reject_limit: u32,
    pub confirm_fixes: u32,
    pub max_imu_hold_frames: u32,
    pub reset_attitude_sigma_rad: f64,
}

/// `[management]`
#[derive(Debug, Clone, PartialEq, Eq, Deserialize)]
#[serde(deny_unknown_fields)]
#[allow(missing_docs)]
pub struct Management {
    pub enabled: bool,
}

/// `[imu_management]`
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
#[allow(missing_docs)]
pub struct ImuManagement {
    pub window_frames: u32,
    pub accel_threshold_mps2: f64,
    pub gyro_threshold_radps: f64,
    pub isolate_frames: u32,
    pub implausible_isolate_frames: u32,
    pub set_change_misalignment_rad: f64,
}

/// `[gnss_management]`
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
#[allow(missing_docs)]
pub struct GnssManagement {
    pub window_fixes: u32,
    #[serde(deserialize_with = "exactly_three")]
    pub position_threshold_m: [f64; 3],
    pub velocity_threshold_mps: f64,
    pub isolate_fixes: u32,
    pub implausible_isolate_fixes: u32,
    pub calibration_fixes: u32,
    #[serde(deserialize_with = "exactly_three")]
    pub calibration_limit_m: [f64; 3],
    #[serde(deserialize_with = "exactly_three")]
    pub set_change_sigma_m: [f64; 3],
    pub tie_break_separation: f64,
}

/// `[altimeter_management]`
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
#[allow(missing_docs)]
pub struct AltimeterManagement {
    pub window_samples: u32,
    pub threshold_m: f64,
    pub isolate_samples: u32,
    pub implausible_isolate_samples: u32,
    pub set_change_sigma_m: f64,
    pub tie_break_separation: f64,
}

/// `[monitor]`
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
#[allow(missing_docs)]
pub struct Monitor {
    pub gnss_bias_limit_sigmas: f64,
    pub altimeter_bias_limit_sigmas: f64,
    pub nis_window: u32,
    pub gnss_nis_limit: f64,
    pub altimeter_nis_limit: f64,
}

fn count(name: &str, v: u32) -> Result<()> {
    ensure!(
        (1..=MAX_MANAGEMENT_COUNT).contains(&v),
        "{name} must be in [1, {MAX_MANAGEMENT_COUNT}] (is {v})"
    );
    Ok(())
}

/// `round(seconds * 1e6)` as an integer number of microseconds (half away
/// from zero, as docs/nav.md section 1 specifies). The conversion saturates
/// (negative and NaN: 0); [`NavConfig::validate`] bounds the configured
/// durations to [`MAX_DURATION_S`] first.
pub fn seconds_to_us(seconds: f64) -> u64 {
    (seconds * 1e6).round() as u64
}

fn positive(name: &str, v: f64) -> Result<()> {
    ensure!(
        v.is_finite() && v > 0.0,
        "{name} must be finite and > 0 (is {v})"
    );
    Ok(())
}

fn fraction(name: &str, v: f64) -> Result<()> {
    ensure!(
        v.is_finite() && v > 0.0 && v <= 1.0,
        "{name} must be in (0, 1] (is {v})"
    );
    Ok(())
}

fn non_negative(name: &str, v: f64) -> Result<()> {
    ensure!(
        v.is_finite() && v >= 0.0,
        "{name} must be finite and >= 0 (is {v})"
    );
    Ok(())
}

impl NavConfig {
    /// Reads and validates a nav file for the stage-2 frame period.
    pub fn load(path: &Path) -> Result<Self> {
        let text = std::fs::read_to_string(path)
            .with_context(|| format!("reading nav file {}", path.display()))?;
        Self::parse(&text).with_context(|| format!("in nav file {}", path.display()))
    }

    /// Parses and validates nav TOML text for the stage-2 frame period.
    pub fn parse(text: &str) -> Result<Self> {
        let cfg: Self = toml::from_str(text)?;
        cfg.validate(FRAME_PERIOD_US)?;
        Ok(cfg)
    }

    /// The repository's `config/nav.toml`, embedded at compile time.
    pub fn baseline() -> Self {
        Self::parse(include_str!("../../../config/nav.toml"))
            .expect("config/nav.toml in the repository is valid")
    }

    /// The largest GNSS latency the fixed lag covers at this frame period:
    /// `(lag_frames - 1) * frame_period_us` [us].
    pub fn lag_coverage_us(&self, frame_period_us: u64) -> u64 {
        u64::from(self.fusion.lag_frames.saturating_sub(1)) * frame_period_us
    }

    /// The checks of docs/nav.md section 9.2.
    pub fn validate(&self, frame_period_us: u64) -> Result<()> {
        ensure!(
            self.nav.schema_version == SCHEMA_VERSION,
            "unsupported nav schema_version {} (this build reads {SCHEMA_VERSION})",
            self.nav.schema_version
        );
        let a = &self.alignment;
        ensure!(
            (1..=10_000).contains(&a.frames),
            "alignment.frames must be in [1, 10000]"
        );
        ensure!(
            a.initial_yaw_rad.is_finite() && a.initial_yaw_rad.abs() <= std::f64::consts::PI,
            "alignment.initial_yaw_rad must be in [-pi, pi]"
        );
        for (i, s) in a.position_sigma_m.iter().enumerate() {
            positive(&format!("alignment.position_sigma_m[{i}]"), *s)?;
        }
        positive("alignment.velocity_sigma_mps", a.velocity_sigma_mps)?;
        positive("alignment.tilt_sigma_rad", a.tilt_sigma_rad)?;
        positive("alignment.yaw_sigma_rad", a.yaw_sigma_rad)?;
        for (i, s) in a.gnss_bias_sigma_m.iter().enumerate() {
            positive(&format!("alignment.gnss_bias_sigma_m[{i}]"), *s)?;
        }
        positive("alignment.altimeter_bias_sigma_m", a.altimeter_bias_sigma_m)?;
        let pr = &self.process;
        positive(
            "process.accel_bias_random_walk_mps2_rts",
            pr.accel_bias_random_walk_mps2_rts,
        )?;
        positive(
            "process.gyro_bias_random_walk_radps_rts",
            pr.gyro_bias_random_walk_radps_rts,
        )?;
        // 0 makes the bias a random constant.
        non_negative(
            "process.gnss_bias_random_walk_m_rts",
            pr.gnss_bias_random_walk_m_rts,
        )?;
        non_negative(
            "process.altimeter_bias_random_walk_m_rts",
            pr.altimeter_bias_random_walk_m_rts,
        )?;

        let f = &self.fusion;
        ensure!(
            (1..=MAX_LAG_FRAMES).contains(&f.lag_frames),
            "fusion.lag_frames must be in [1, {MAX_LAG_FRAMES}]"
        );
        ensure!(
            f.max_gnss_latency_s.is_finite()
                && (0.0..=MAX_DURATION_S).contains(&f.max_gnss_latency_s),
            "fusion.max_gnss_latency_s must be in [0, {MAX_DURATION_S}] (is {})",
            f.max_gnss_latency_s
        );
        let need = seconds_to_us(f.max_gnss_latency_s);
        let have = self.lag_coverage_us(frame_period_us);
        ensure!(
            have >= need,
            "fusion.lag_frames = {} covers (lag_frames - 1) x {frame_period_us} us = {have} us, \
             less than fusion.max_gnss_latency_s = {need} us",
            f.lag_frames
        );
        positive("fusion.gnss_outage_degraded_s", f.gnss_outage_degraded_s)?;
        ensure!(
            f.gnss_outage_degraded_s <= MAX_DURATION_S,
            "fusion.gnss_outage_degraded_s must be at most {MAX_DURATION_S} (is {})",
            f.gnss_outage_degraded_s
        );

        let g = &self.gating;
        positive("gating.gnss_position_chi2", g.gnss_position_chi2)?;
        positive("gating.gnss_velocity_chi2", g.gnss_velocity_chi2)?;
        positive("gating.altimeter_chi2", g.altimeter_chi2)?;
        positive("gating.zupt_chi2", g.zupt_chi2)?;

        let al = &self.altimeter;
        ensure!(
            al.min_range_m.is_finite() && al.min_range_m >= 0.0,
            "altimeter.min_range_m must be finite and >= 0"
        );
        ensure!(
            al.max_tilt_rad.is_finite()
                && al.max_tilt_rad > 0.0
                && al.max_tilt_rad < std::f64::consts::FRAC_PI_2,
            "altimeter.max_tilt_rad must be in (0, pi/2)"
        );

        let z = &self.zupt;
        ensure!(z.window_frames >= 1, "zupt.window_frames must be >= 1");
        positive(
            "zupt.max_specific_force_error_mps2",
            z.max_specific_force_error_mps2,
        )?;
        positive("zupt.max_rate_radps", z.max_rate_radps)?;
        positive("zupt.max_base_height_m", z.max_base_height_m)?;
        positive("zupt.max_speed_mps", z.max_speed_mps)?;
        positive("zupt.sigma_mps", z.sigma_mps)?;

        let r = &self.recovery;
        ensure!(
            r.gnss_reject_limit >= 1,
            "recovery.gnss_reject_limit must be >= 1"
        );
        ensure!(
            r.altimeter_reject_limit >= 1,
            "recovery.altimeter_reject_limit must be >= 1"
        );
        ensure!(r.confirm_fixes >= 1, "recovery.confirm_fixes must be >= 1");
        ensure!(
            r.max_imu_hold_frames >= 1,
            "recovery.max_imu_hold_frames must be >= 1"
        );
        positive(
            "recovery.reset_attitude_sigma_rad",
            r.reset_attitude_sigma_rad,
        )?;
        self.validate_management()
    }

    /// The management and monitor checks of docs/nav.md section 9.2.
    /// `management.enabled` may be either value: hs-nav implements section 12
    /// (`hs_nav::management`).
    fn validate_management(&self) -> Result<()> {
        let i = &self.imu_management;
        count("imu_management.window_frames", i.window_frames)?;
        positive(
            "imu_management.accel_threshold_mps2",
            i.accel_threshold_mps2,
        )?;
        positive(
            "imu_management.gyro_threshold_radps",
            i.gyro_threshold_radps,
        )?;
        count("imu_management.isolate_frames", i.isolate_frames)?;
        count(
            "imu_management.implausible_isolate_frames",
            i.implausible_isolate_frames,
        )?;
        non_negative(
            "imu_management.set_change_misalignment_rad",
            i.set_change_misalignment_rad,
        )?;
        let g = &self.gnss_management;
        count("gnss_management.window_fixes", g.window_fixes)?;
        for k in 0..3 {
            positive(
                &format!("gnss_management.position_threshold_m[{k}]"),
                g.position_threshold_m[k],
            )?;
            positive(
                &format!("gnss_management.calibration_limit_m[{k}]"),
                g.calibration_limit_m[k],
            )?;
            non_negative(
                &format!("gnss_management.set_change_sigma_m[{k}]"),
                g.set_change_sigma_m[k],
            )?;
        }
        positive(
            "gnss_management.velocity_threshold_mps",
            g.velocity_threshold_mps,
        )?;
        count("gnss_management.isolate_fixes", g.isolate_fixes)?;
        count(
            "gnss_management.implausible_isolate_fixes",
            g.implausible_isolate_fixes,
        )?;
        count("gnss_management.calibration_fixes", g.calibration_fixes)?;
        fraction(
            "gnss_management.tie_break_separation",
            g.tie_break_separation,
        )?;
        let a = &self.altimeter_management;
        count("altimeter_management.window_samples", a.window_samples)?;
        positive("altimeter_management.threshold_m", a.threshold_m)?;
        count("altimeter_management.isolate_samples", a.isolate_samples)?;
        count(
            "altimeter_management.implausible_isolate_samples",
            a.implausible_isolate_samples,
        )?;
        non_negative(
            "altimeter_management.set_change_sigma_m",
            a.set_change_sigma_m,
        )?;
        fraction(
            "altimeter_management.tie_break_separation",
            a.tie_break_separation,
        )?;
        let m = &self.monitor;
        positive("monitor.gnss_bias_limit_sigmas", m.gnss_bias_limit_sigmas)?;
        positive(
            "monitor.altimeter_bias_limit_sigmas",
            m.altimeter_bias_limit_sigmas,
        )?;
        count("monitor.nis_window", m.nis_window)?;
        positive("monitor.gnss_nis_limit", m.gnss_nis_limit)?;
        positive("monitor.altimeter_nis_limit", m.altimeter_nis_limit)?;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const BASE: &str = include_str!("../../../config/nav.toml");

    fn err(text: &str) -> String {
        format!("{:#}", NavConfig::parse(text).unwrap_err())
    }

    #[test]
    fn baseline_values() {
        let n = NavConfig::baseline();
        assert_eq!(n.fusion.lag_frames, 7);
        assert_eq!(n.lag_coverage_us(FRAME_PERIOD_US), 60_000);
        assert_eq!(seconds_to_us(n.fusion.max_gnss_latency_s), 60_000);
        assert_eq!(n.alignment.tilt_sigma_rad, 5e-4);
        assert_eq!(n.zupt.window_frames, 10);
        assert_eq!(n.recovery.gnss_reject_limit, 5);
        assert_eq!(n.recovery.altimeter_reject_limit, 20);
        assert_eq!(n.alignment.gnss_bias_sigma_m, [0.3, 0.3, 0.5]);
        assert_eq!(n.process.gnss_bias_random_walk_m_rts, 0.025);
    }

    #[test]
    fn unknown_missing_and_mistyped_keys_are_rejected() {
        assert!(err(&BASE.replace("[zupt]", "[zupt]\nextra = 1")).contains("extra"));
        assert!(NavConfig::parse(&BASE.replace("confirm_fixes = 3 ", "")).is_err());
        assert!(NavConfig::parse(&BASE.replace("lag_frames = 7 ", "lag_frames = 7.0 ")).is_err());
        assert!(
            err(&BASE.replace("schema_version = 3 ", "schema_version = 2 ")).contains("schema")
        );
        // Schema 1 had no bias keys: a schema-1 file is refused either way.
        assert!(NavConfig::parse(&BASE.replace("altimeter_bias_sigma_m = 0.02 ", "")).is_err());
    }

    #[test]
    fn management_keys_are_checked_and_enabled_is_accepted() {
        let n = NavConfig::baseline();
        assert!(!n.management.enabled);
        assert_eq!(n.gnss_management.position_threshold_m, [3.0, 3.0, 6.0]);
        assert_eq!(n.monitor.nis_window, 20);
        let on = BASE.replace("enabled = false", "enabled = true");
        assert_ne!(on, BASE);
        let n = NavConfig::parse(&on).expect("management.enabled = true is accepted");
        assert!(n.management.enabled);
        assert!(NavConfig::parse(&BASE.replace("enabled = false", "enabled = 1")).is_err());
        // Every management key is checked as strictly with management on.
        for text in [BASE.to_string(), on] {
            for (from, to) in [
                (
                    "window_frames = 10                  # [-] frames averaged",
                    "window_frames = 0 # ",
                ),
                ("threshold_m = 0.25 ", "threshold_m = -0.25 "),
                ("isolate_fixes = 3 ", "isolate_fixes = 1001 "),
                ("set_change_sigma_m = 0.02 ", "set_change_sigma_m = -0.02 "),
                ("gnss_nis_limit = 8.0 ", "gnss_nis_limit = nan "),
                ("calibration_fixes = 20 ", "calibration_fixes = 0 "),
                (
                    "tie_break_separation = 0.25 ",
                    "tie_break_separation = 1.5 ",
                ),
                (
                    "set_change_misalignment_rad = 0.002 ",
                    "set_change_misalignment_rad = inf ",
                ),
            ] {
                assert!(text.contains(from), "{from}");
                assert!(NavConfig::parse(&text.replace(from, to)).is_err(), "{to}");
            }
            assert!(NavConfig::parse(&text.replace("[monitor]", "[monitor]\nextra = 1")).is_err());
            assert!(NavConfig::parse(&text.replace("nis_window = 20 ", "")).is_err());
        }
    }

    #[test]
    fn three_vectors_have_exactly_three_numbers() {
        // A longer array is refused, not cut to its first three elements.
        let on = BASE.replace("enabled = false", "enabled = true");
        for (key, values) in [
            ("position_sigma_m", "[0.1, 0.1, 0.05]"),
            ("gnss_bias_sigma_m", "[0.3, 0.3, 0.5]"),
            ("position_threshold_m", "[3.0, 3.0, 6.0]"),
            ("calibration_limit_m", "[2.0, 2.0, 3.5]"),
            ("set_change_sigma_m", "[0.1, 0.1, 0.2]"),
        ] {
            let line = format!("{key} = {values}");
            assert_eq!(on.matches(&line).count(), 1, "{line}");
            assert!(NavConfig::parse(&on).is_ok());
            let inner = &values[1..values.len() - 1];
            for bad in [
                format!("[{inner}, 1.0]"),
                format!("[{inner}, \"x\"]"),
                format!("[{inner}, [1.0]]"),
                "[1.0, 2.0]".to_string(),
                "[]".to_string(),
                "1.0".to_string(),
            ] {
                let text = on.replace(&line, &format!("{key} = {bad}"));
                let e = err(&text);
                assert!(
                    e.contains(key) || e.contains("3 numbers"),
                    "{key} = {bad}: {e}"
                );
                let off = BASE.replace(&line, &format!("{key} = {bad}"));
                assert!(
                    NavConfig::parse(&off).is_err(),
                    "management off: {key} = {bad}"
                );
            }
        }
    }

    #[test]
    fn latency_must_fit_in_the_lag() {
        // 6 frames cover 50 ms < 60 ms.
        let e = err(&BASE.replace("lag_frames = 7 ", "lag_frames = 6 "));
        assert!(e.contains("max_gnss_latency_s"), "{e}");
        // Exactly (L - 1) x period is accepted.
        assert!(NavConfig::parse(&BASE.replace(
            "max_gnss_latency_s = 0.06 ",
            "max_gnss_latency_s = 0.0600004 "
        ))
        .is_ok());
        assert!(NavConfig::parse(&BASE.replace(
            "max_gnss_latency_s = 0.06 ",
            "max_gnss_latency_s = 0.060001 "
        ))
        .is_err());
    }

    #[test]
    fn durations_are_at_most_an_hour() {
        // docs/nav.md section 9.2, checked before seconds_to_us converts them.
        for (from, to, message) in [
            (
                "gnss_outage_degraded_s = 1.0 ",
                "gnss_outage_degraded_s = 3600.000001 ",
                "gnss_outage_degraded_s must be at most 3600",
            ),
            (
                "gnss_outage_degraded_s = 1.0 ",
                "gnss_outage_degraded_s = 1e300 ",
                "gnss_outage_degraded_s must be at most 3600",
            ),
            (
                "max_gnss_latency_s = 0.06 ",
                "max_gnss_latency_s = 3600.000001 ",
                "max_gnss_latency_s must be in [0, 3600]",
            ),
            (
                "max_gnss_latency_s = 0.06 ",
                "max_gnss_latency_s = 1e300 ",
                "max_gnss_latency_s must be in [0, 3600]",
            ),
        ] {
            let text = BASE.replace(from, to);
            assert_ne!(text, BASE, "{from}");
            let e = err(&text);
            assert!(e.contains(message), "{to}: {e}");
        }
        let hour = NavConfig::parse(&BASE.replace(
            "gnss_outage_degraded_s = 1.0 ",
            "gnss_outage_degraded_s = 3600.0 ",
        ))
        .unwrap();
        assert_eq!(
            seconds_to_us(hour.fusion.gnss_outage_degraded_s),
            3_600_000_000
        );
    }

    #[test]
    fn ranges_are_checked() {
        for (from, to) in [
            ("tilt_sigma_rad = 5.0e-4", "tilt_sigma_rad = 0.0"),
            ("window_frames = 10 ", "window_frames = 0 "),
            ("max_tilt_rad = 0.5235987755982988", "max_tilt_rad = 1.6"),
            ("zupt_chi2 = 16.266236196238129", "zupt_chi2 = -1.0"),
            ("initial_yaw_rad = 0.0 ", "initial_yaw_rad = 4.0 "),
            ("gnss_reject_limit = 5 ", "gnss_reject_limit = 0 "),
            (
                "altimeter_reject_limit = 20 ",
                "altimeter_reject_limit = 0 ",
            ),
            (
                "gnss_bias_sigma_m = [0.3, 0.3, 0.5]",
                "gnss_bias_sigma_m = [0.3, 0.0, 0.5]",
            ),
            (
                "altimeter_bias_sigma_m = 0.02 ",
                "altimeter_bias_sigma_m = -0.02 ",
            ),
            (
                "gnss_bias_random_walk_m_rts = 0.025 ",
                "gnss_bias_random_walk_m_rts = -0.025 ",
            ),
            (
                "altimeter_bias_random_walk_m_rts = 0.003 ",
                "altimeter_bias_random_walk_m_rts = nan ",
            ),
            (
                "accel_bias_random_walk_mps2_rts = 1.0e-5 ",
                "accel_bias_random_walk_mps2_rts = 0.0 ",
            ),
        ] {
            let text = BASE.replace(from, to);
            assert_ne!(text, BASE, "{from}");
            assert!(NavConfig::parse(&text).is_err(), "{to}");
        }
    }

    #[test]
    fn a_bias_random_walk_of_zero_is_a_random_constant() {
        let text = BASE
            .replace(
                "gnss_bias_random_walk_m_rts = 0.025 ",
                "gnss_bias_random_walk_m_rts = 0.0 ",
            )
            .replace(
                "altimeter_bias_random_walk_m_rts = 0.003 ",
                "altimeter_bias_random_walk_m_rts = 0.0 ",
            );
        let n = NavConfig::parse(&text).unwrap();
        assert_eq!(n.process.gnss_bias_random_walk_m_rts, 0.0);
        assert_eq!(n.process.altimeter_bias_random_walk_m_rts, 0.0);
    }
}
