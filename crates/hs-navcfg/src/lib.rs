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
use serde::Deserialize;

/// Nav file schema version this reader understands (2: the GNSS and
/// altimeter bias keys).
pub const SCHEMA_VERSION: u32 = 2;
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
    pub position_sigma_m: [f64; 3],
    pub velocity_sigma_mps: f64,
    pub tilt_sigma_rad: f64,
    pub yaw_sigma_rad: f64,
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
            err(&BASE.replace("schema_version = 2 ", "schema_version = 1 ")).contains("schema")
        );
        // Schema 1 had no bias keys: a schema-1 file is refused either way.
        assert!(NavConfig::parse(&BASE.replace("altimeter_bias_sigma_m = 0.02 ", "")).is_err());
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
