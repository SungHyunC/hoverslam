//! The hoverslam navigation filter of [docs/nav.md](../../../docs/nav.md): a
//! 19-state error-state extended Kalman filter fusing the IMU, GNSS position
//! and velocity, the laser altimeter and a zero-velocity update on the
//! ground, estimating the GNSS position and altimeter biases, with fixed-lag
//! fusion of late GNSS fixes and divergence recovery.
//!
//! This is implementation 2 of the specification (fsw's C++ filter is 1, the
//! Python reference `tools/nav/hs_nav_ref.py` is 3). It follows section 8 to
//! the letter, so that it agrees with the others to about 1e-9: binary64
//! throughout, no fused multiply-add, every sum from 0.0 in ascending index
//! order ([`linalg`]), divisions as written, and `sym()` building a new
//! matrix. The per-frame step allocates nothing, uses no `unsafe` and does
//! not panic on any input.
//!
//! ```
//! fn replay(params: hs_nav::Params, frames: &[hs_nav::Frame]) -> Result<(), hs_nav::ParamError> {
//!     let mut nav = hs_nav::NavFilter::new(params)?;
//!     for frame in frames {
//!         let record = nav.step(frame); // docs/nav.md section 10.2
//!         println!("{} us: status {}, p = {:?}", record.met_us, record.nav_status, &record.state[0..3]);
//!     }
//!     Ok(())
//! }
//! ```
//!
//! [`management`] is the measurement management of section 12 in front of
//! the filter: [`ManagedNavFilter`] checks, compares, isolates and fuses the
//! three units of each sensor kind and steps the filter on the fused frame
//! (with `management.enabled = false`, on unit A).
//!
//! [`compare`] applies the agreement test of section 8.3 to two outputs; the
//! replay and comparison tools (`tools/nav-replay`) and the reference-vector
//! test (`tests/reference_vector.rs`) use it.

// The management unit tests share tests/common/mm_vector.rs, which names the
// crate `hs_nav` as the integration tests do.
#[cfg(test)]
extern crate self as hs_nav;

pub mod compare;
mod filter;
pub mod linalg;
pub mod management;
pub mod quat;

use serde::Deserialize;

pub use filter::{
    count, interval_s, Cov, Frame, NavFilter, ParamError, State, MAX_ALIGNMENT_FRAMES,
    MAX_LAG_FRAMES, N,
};
pub use management::{ManagedNavFilter, MgmtParams, MgmtRecord, UnitsFrame, VehicleUnitValues};

/// Every value the filter reads (docs/nav.md section 9.1), under the names of
/// the Python reference's `Params` (and of the reference vector's `params`).
#[derive(Debug, Clone, PartialEq, Deserialize)]
#[serde(deny_unknown_fields)]
#[allow(missing_docs)]
pub struct Params {
    // config/vehicle.toml
    pub g0_mps2: f64,
    pub com_height_above_base_m: f64,
    pub gyro_noise_density_radps_rthz: f64,
    pub gyro_bias_instability_radps: f64,
    pub accel_noise_density_mps2_rthz: f64,
    pub accel_bias_instability_mps2: f64,
    pub gnss_position_sigma_m: [f64; 3],
    pub gnss_velocity_sigma_mps: f64,
    pub gnss_antenna_body_m: [f64; 3],
    pub altimeter_max_range_m: f64,
    pub altimeter_sigma_m: f64,
    pub altimeter_mount_body_m: [f64; 3],
    // config/site.toml: the launch pad
    pub launch_pad_position_m: [f64; 3],
    // config/nav.toml
    pub alignment_frames: u32,
    pub initial_yaw_rad: f64,
    pub position_sigma_m: [f64; 3],
    pub velocity_sigma_mps: f64,
    pub tilt_sigma_rad: f64,
    pub yaw_sigma_rad: f64,
    pub gnss_bias_sigma_m: [f64; 3],
    pub altimeter_bias_sigma_m: f64,
    pub accel_bias_random_walk_mps2_rts: f64,
    pub gyro_bias_random_walk_radps_rts: f64,
    pub gnss_bias_random_walk_m_rts: f64,
    pub altimeter_bias_random_walk_m_rts: f64,
    pub lag_frames: u32,
    pub max_gnss_latency_s: f64,
    pub gnss_outage_degraded_s: f64,
    pub gnss_position_chi2: f64,
    pub gnss_velocity_chi2: f64,
    pub altimeter_chi2: f64,
    pub zupt_chi2: f64,
    pub altimeter_min_range_m: f64,
    pub altimeter_max_tilt_rad: f64,
    pub zupt_window_frames: u32,
    pub zupt_max_specific_force_error_mps2: f64,
    pub zupt_max_rate_radps: f64,
    pub zupt_max_base_height_m: f64,
    pub zupt_max_speed_mps: f64,
    pub zupt_sigma_mps: f64,
    pub gnss_reject_limit: u32,
    pub altimeter_reject_limit: u32,
    pub confirm_fixes: u32,
    pub max_imu_hold_frames: u32,
    pub reset_attitude_sigma_rad: f64,
}

/// The `config/vehicle.toml` values the filter reads (docs/nav.md section
/// 9.1). Reading vehicle.toml strictly is the job of the simulator's reader;
/// the replay tool copies these out of it.
#[derive(Debug, Clone, PartialEq)]
#[allow(missing_docs)]
pub struct VehicleValues {
    // [environment], [geometry]
    pub g0_mps2: f64,
    pub com_height_above_base_m: f64,
    // [sensors.imu]
    pub gyro_noise_density_radps_rthz: f64,
    pub gyro_bias_instability_radps: f64,
    pub accel_noise_density_mps2_rthz: f64,
    pub accel_bias_instability_mps2: f64,
    // [sensors.gnss]
    pub gnss_position_sigma_m: [f64; 3],
    pub gnss_velocity_sigma_mps: f64,
    pub gnss_antenna_body_m: [f64; 3],
    // [sensors.altimeter]
    pub altimeter_max_range_m: f64,
    pub altimeter_sigma_m: f64,
    pub altimeter_mount_body_m: [f64; 3],
}

impl Params {
    /// The parameters from the three configuration files (each already read
    /// and checked by its reader): the vehicle values, the launch pad of
    /// `site` and every value of `nav`.
    pub fn from_config(
        vehicle: &VehicleValues,
        site: &hs_site::SiteConfig,
        nav: &hs_navcfg::NavConfig,
    ) -> Self {
        let v = vehicle;
        let a = &nav.alignment;
        let f = &nav.fusion;
        let g = &nav.gating;
        let z = &nav.zupt;
        let r = &nav.recovery;
        Self {
            g0_mps2: v.g0_mps2,
            com_height_above_base_m: v.com_height_above_base_m,
            gyro_noise_density_radps_rthz: v.gyro_noise_density_radps_rthz,
            gyro_bias_instability_radps: v.gyro_bias_instability_radps,
            accel_noise_density_mps2_rthz: v.accel_noise_density_mps2_rthz,
            accel_bias_instability_mps2: v.accel_bias_instability_mps2,
            gnss_position_sigma_m: v.gnss_position_sigma_m,
            gnss_velocity_sigma_mps: v.gnss_velocity_sigma_mps,
            gnss_antenna_body_m: v.gnss_antenna_body_m,
            altimeter_max_range_m: v.altimeter_max_range_m,
            altimeter_sigma_m: v.altimeter_sigma_m,
            altimeter_mount_body_m: v.altimeter_mount_body_m,
            launch_pad_position_m: site.launch_pad().position_m,
            alignment_frames: a.frames,
            initial_yaw_rad: a.initial_yaw_rad,
            position_sigma_m: a.position_sigma_m,
            velocity_sigma_mps: a.velocity_sigma_mps,
            tilt_sigma_rad: a.tilt_sigma_rad,
            yaw_sigma_rad: a.yaw_sigma_rad,
            gnss_bias_sigma_m: a.gnss_bias_sigma_m,
            altimeter_bias_sigma_m: a.altimeter_bias_sigma_m,
            accel_bias_random_walk_mps2_rts: nav.process.accel_bias_random_walk_mps2_rts,
            gyro_bias_random_walk_radps_rts: nav.process.gyro_bias_random_walk_radps_rts,
            gnss_bias_random_walk_m_rts: nav.process.gnss_bias_random_walk_m_rts,
            altimeter_bias_random_walk_m_rts: nav.process.altimeter_bias_random_walk_m_rts,
            lag_frames: f.lag_frames,
            max_gnss_latency_s: f.max_gnss_latency_s,
            gnss_outage_degraded_s: f.gnss_outage_degraded_s,
            gnss_position_chi2: g.gnss_position_chi2,
            gnss_velocity_chi2: g.gnss_velocity_chi2,
            altimeter_chi2: g.altimeter_chi2,
            zupt_chi2: g.zupt_chi2,
            altimeter_min_range_m: nav.altimeter.min_range_m,
            altimeter_max_tilt_rad: nav.altimeter.max_tilt_rad,
            zupt_window_frames: z.window_frames,
            zupt_max_specific_force_error_mps2: z.max_specific_force_error_mps2,
            zupt_max_rate_radps: z.max_rate_radps,
            zupt_max_base_height_m: z.max_base_height_m,
            zupt_max_speed_mps: z.max_speed_mps,
            zupt_sigma_mps: z.sigma_mps,
            gnss_reject_limit: r.gnss_reject_limit,
            altimeter_reject_limit: r.altimeter_reject_limit,
            confirm_fixes: r.confirm_fixes,
            max_imu_hold_frames: r.max_imu_hold_frames,
            reset_attitude_sigma_rad: r.reset_attitude_sigma_rad,
        }
    }
}
