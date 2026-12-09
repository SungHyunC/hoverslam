#pragma once

// Configuration loaded once at init: the shared vehicle model (config/vehicle.toml), the test
// site (config/site.toml), the navigation filter tuning (config/nav.toml) and the
// flight-software tuning (fsw/config/fsw.toml). All loaders are
// strict: a missing key, an unknown key or a value of the wrong type is an error, so fsw and sim
// never silently diverge.

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include "hoverslam/linalg.hpp"

namespace hoverslam {

/// Units of each redundant sensor kind: A, B, C (docs/fdir.md section 3).
inline constexpr std::size_t kSensorUnits = 3;

/// Mirror of config/vehicle.toml (schema_version 3). SI units.
struct VehicleConfig {
  /// The `[vehicle] schema_version` this build reads.
  static constexpr int kSchemaVersion = 4;
  /// Fewest and most landing legs `[geometry] leg_count` may give (fixed storage, no heap).
  static constexpr int kMinLegs = 3;
  static constexpr int kMaxLegs = 8;

  std::string name = "hopper-1";
  int schema_version = 4;

  // [mass]
  double dry_mass_kg = 800.0;
  double propellant_kg = 400.0;
  double propellant_reserve_kg = 40.0;

  // [geometry]
  double diameter_m = 1.2;
  double length_m = 6.0;
  double com_height_above_base_m = 3.0;
  double leg_footprint_radius_m = 1.5;
  int leg_count = 4;                                   ///< 3 to kMaxLegs, evenly spaced
  double first_leg_azimuth_rad = 0.7853981633974483;  ///< from body +x toward +y

  // [inertia]
  Vec3 inertia_dry_kg_m2{2472.0, 2472.0, 144.0};
  Vec3 inertia_full_kg_m2{3708.0, 3708.0, 216.0};

  // [engine]
  double max_thrust_n = 20000.0;
  double throttle_min = 0.4;
  double throttle_max = 1.0;
  double isp_s = 250.0;
  double throttle_time_constant_s = 0.1;
  double chamber_pressure_max_pa = 2.0e6;
  double ignition_delay_s = 0.2;
  double gimbal_limit_rad = 0.12217304763960307;
  double gimbal_rate_limit_radps = 0.3490658503988659;
  double gimbal_time_constant_s = 0.02;
  Vec3 gimbal_point_body_m{0.0, 0.0, -2.5};

  // [aero]
  double drag_coefficient = 0.8;
  double reference_area_m2 = 1.1309733552923256;
  double air_density_kgpm3 = 1.225;

  // [environment]
  double g0_mps2 = 9.80665;

  // [sensors.imu]
  double gyro_noise_density_radps_rthz = 1.0e-4;
  double gyro_bias_instability_radps = 1.0e-5;
  double accel_noise_density_mps2_rthz = 1.0e-3;
  double accel_bias_instability_mps2 = 1.0e-4;
  double imu_gyro_range_radps = 8.726646259971648;
  double imu_accel_range_mps2 = 156.9064;
  std::array<Vec3, kSensorUnits> imu_mount_body_m{};        ///< per unit, unit A first
  std::array<Vec3, kSensorUnits> imu_misalignment_rad{};    ///< per unit, unit A first

  // [sensors.gnss]
  double gnss_rate_hz = 10.0;
  Vec3 gnss_position_sigma_m{0.5, 0.5, 1.0};
  double gnss_velocity_sigma_mps = 0.05;
  Vec3 gnss_position_bias_sigma_m{0.3, 0.3, 0.5};
  double gnss_position_range_m = 10000.0;
  double gnss_velocity_range_mps = 200.0;
  /// Per receiver, unit A first.
  std::array<Vec3, kSensorUnits> gnss_antennas_body_m{
      Vec3{0.0, 0.0, 2.8}, Vec3{0.4, 0.0, 2.6}, Vec3{-0.2, 0.34641016151377546, 2.6}};
  std::array<double, kSensorUnits> gnss_latency_s{0.05, 0.05, 0.05};
  /// Unit A's antenna (gnss_antennas_body_m[0]): the one the stage-2 filter uses.
  Vec3 gnss_antenna_body_m{0.0, 0.0, 2.8};

  // [sensors.altimeter]
  double altimeter_rate_hz = 100.0;
  double altimeter_max_range_m = 100.0;
  double altimeter_max_incidence_rad = 0.5235987755982988;
  double altimeter_sigma_m = 0.02;
  double altimeter_bias_sigma_m = 0.02;
  double altimeter_dropout_probability = 0.0;
  /// Per altimeter, unit A first.
  std::array<Vec3, kSensorUnits> altimeter_mounts_body_m{
      Vec3{0.0, 0.0, -3.0}, Vec3{0.3, 0.0, -3.0}, Vec3{-0.15, 0.25980762113533157, -3.0}};
  /// Unit A's mount (altimeter_mounts_body_m[0]): the one the stage-2 filter uses.
  Vec3 altimeter_mount_body_m{0.0, 0.0, -3.0};

  // [sensors.legs]
  double leg_closure_compression_m = 0.002;

  // [sensors.chamber_pressure]
  double chamber_pressure_sigma_pa = 5000.0;

  // [landing]
  double max_touchdown_speed_mps = 2.0;
  double max_touchdown_lateral_mps = 0.5;
  double max_touchdown_tilt_rad = 0.17453292519943295;

  /// Mass at liftoff, kg.
  [[nodiscard]] double wet_mass_kg() const noexcept { return dry_mass_kg + propellant_kg; }
  /// Principal inertia interpolated linearly in mass between the dry and full values.
  [[nodiscard]] Vec3 inertia_at(double mass_kg) const noexcept;
};

/// Executive settings ([executive] in fsw.toml).
struct ExecutiveConfig {
  double cycle_budget_s = 0.010;      ///< GNC cycle time budget; exceeding it is an overrun.
  double handshake_timeout_s = 30.0;  ///< Wait for SimHello before exiting with code 3.
  double lockstep_timeout_s = 2.0;    ///< Silence from the sim after the handshake, exit code 4.
  double shutdown_linger_s = 0.3;     ///< Keep answering duplicate SimShutdown this long.
};

/// Navigation filter tuning ([estimator]).
struct EstimatorConfig {
  double attitude_correction_tau_s = 5.0;   ///< Time constant of the gravity tilt correction.
  double accel_gate_mps2 = 0.3;             ///< Correct only while | |f| - g | is below this.
  double accel_process_sigma_mps2 = 0.15;   ///< Kalman process noise on world acceleration.
  double initial_position_sigma_m = 2.0;    ///< Kalman initial 1-sigma position.
  double initial_velocity_sigma_mps = 0.5;  ///< Kalman initial 1-sigma velocity.
  double altimeter_min_cos_tilt = 0.8;      ///< Ignore the altimeter beyond this tilt.
  /// Innovation gates, applied in cycles with a usable IMU sample: chi-square limit on a GNSS
  /// position fix (3 degrees of freedom) and on an altimeter sample (1).
  double gnss_gate_chi2 = 50.0;
  double altimeter_gate_chi2 = 100.0;
};

/// Attitude controller ([attitude]): PD on tilt error with rate damping.
struct AttitudeConfig {
  double kp_per_s2 = 6.0;          ///< Angular acceleration per rad of tilt error.
  double kd_per_s = 4.5;           ///< Angular acceleration per rad/s of rate error.
  double max_tilt_cmd_rad = 0.15;  ///< Largest tilt the outer loop may request.
  double min_thrust_n = 2000.0;    ///< Thrust floor used to compute the gimbal authority.
  /// Bandwidth of the offset-torque observer behind the gimbal trim, rad/s (critically
  /// damped; docs/fsw/README.md, "Gimbal trim"). 0 disables the trim.
  double trim_observer_radps = 1.0;
  double trim_limit_rad = 0.05;  ///< Clamp on the trim per gimbal axis.
};

/// Vertical controller ([vertical]): PID on altitude with gravity and mass feedforward.
struct VerticalConfig {
  double kp_per_s2 = 1.2;
  double ki_per_s3 = 0.25;
  double kd_per_s = 2.0;
  double integrator_limit_mps2 = 2.0;  ///< Clamp on the integral contribution.
  double accel_limit_mps2 = 5.0;       ///< Clamp on the commanded vertical acceleration.
  double min_cos_tilt = 0.7;           ///< Floor on cos(tilt) in the tilt compensation.
};

/// Horizontal position hold ([horizontal]): PD producing a tilt (lateral acceleration) command.
struct HorizontalConfig {
  double kp_per_s2 = 0.25;
  double kd_per_s = 0.8;
  double accel_limit_mps2 = 1.5;
};

/// Guidance profile ([guidance]).
struct GuidanceConfig {
  double spool_up_s = 0.8;                ///< Hold the reference on the pad while thrust builds.
  double ascent_speed_mps = 2.5;          ///< Cruise climb rate.
  double ascent_accel_mps2 = 1.0;         ///< Reference acceleration/deceleration limit.
  double hover_capture_altitude_m = 0.3;  ///< |h - target| to enter HOVER...
  double hover_capture_speed_mps = 0.3;   ///< ...together with |vz| below this.
  double descent_speed_mps = 2.0;         ///< Largest descent rate in DESCENT.
  double abort_descent_speed_mps = 3.0;   ///< Largest descent rate in ABORT.
  double descent_gain_per_s = 0.5;        ///< Descent rate per metre of height (flare).
  double touchdown_speed_mps = 0.5;       ///< Descent rate held for the last metre.
  double descent_accel_mps2 = 1.0;        ///< Rate limit on the descent-speed reference.
};

/// Touchdown detection and post-landing safing ([touchdown]).
struct TouchdownConfig {
  double height_m = 0.15;        ///< Estimated base height below which contact is possible.
  double speed_mps = 0.25;       ///< |vz| below which the vehicle is considered stopped.
  int confirm_cycles = 5;        ///< Consecutive cycles both conditions must hold.
  double landed_settle_s = 5.0;  ///< LANDED to IDLE after this long with the engine off.
  /// Stalled-descent touchdown (docs/fsw/README.md, "Touchdown assessment"): in a descending
  /// mode, touchdown is also confirmed when, for `stall_time_s`, the estimated base height is
  /// below `stall_height_m`, |vz| is below `speed_mps` and the height reference has run more
  /// than `stall_ref_below_m` below the estimate, over a window in which the measured thrust
  /// has fallen short of the estimated weight by `stall_thrust_margin` g0 `stall_time_s` of
  /// velocity (GroundStallDetector). The ground is then what stops the vehicle,
  /// so the height estimate is biased high (a GNSS-only height after the altimeter's rejection).
  double stall_height_m = 1.5;
  double stall_ref_below_m = 0.5;
  double stall_time_s = 1.0;
  /// The thrust deficit (check_fsw_against_vehicle: margin x g0 x stall_time_s > 2 speed_mps,
  /// so a vehicle in the air cannot hold the other conditions while gathering it).
  double stall_thrust_margin = 0.06;
};

/// The arrest that begins every descent to land where the vehicle is ([abort]; docs/fsw/README.md,
/// "Abort"): on entry to ABORT (and its restart on a source change) or DESCENT faster than
/// `arrest_enter_speed_mps` horizontally, the horizontal velocity is nulled first, then the
/// stage-1 descent follows from where the vehicle stopped.
struct AbortConfig {
  double arrest_enter_speed_mps = 0.5;  ///< Arrest when |v_h| at entry is above this...
  double arrest_exit_speed_mps = 0.2;   ///< ...until |v_h| is below this...
  double arrest_timeout_s = 10.0;       ///< ...or for this long at most.
  double arrest_gain_per_s = 1.0;       ///< Lateral acceleration per m/s of horizontal speed.
  double arrest_accel_limit_mps2 = 2.5;  ///< Clamp on that lateral acceleration.
  double arrest_max_tilt_rad = 0.28;     ///< Tilt the arrest may command (~16 deg).
  double arrest_descent_speed_mps = 1.0;    ///< Largest descent rate while arresting.
  double arrest_descent_accel_mps2 = 2.0;   ///< Rate limit on the descent reference meanwhile.
  /// The lower-height rule (docs/fdir.md section 4.3, AbortHeightRule): the window of new fixes
  /// over which GNSS minus altimeter height is averaged...
  int height_disagree_fixes = 10;
  double height_disagree_gate_m = 4.0;  ///< ...the gate on that mean...
  /// ...and the bound of the rule: below this flown height the source never changes (FDIR-14).
  double commit_height_m = 8.0;
};

/// Fault detection thresholds ([faults]).
struct FaultConfig {
  double max_tilt_rad = 0.35;             ///< ATTITUDE_LIMIT above this tilt in flight.
  double gnss_timeout_s = 1.0;            ///< GNSS_LOST after this long without a new fix.
  double pressure_tolerance = 0.25;       ///< ENGINE_PRESSURE: |p/p_max - throttle| above...
  double pressure_persist_s = 0.5;        ///< ...for this long.
  double altimeter_check_below_m = 80.0;  ///< ALTIMETER_INVALID only checked below this height.
  double altimeter_persist_s = 0.5;
  /// IMU_INVALID after this many consecutive unusable IMU samples. Shorter dropouts are
  /// bridged with the gimbal centred (see docs/fsw/README.md, FDIR).
  int imu_persist_cycles = 10;
};

/// LAND_AT guidance ([divert]; docs/fsw/guidance.md). The plan keeps margin for the tracker:
/// a narrower throttle band and a smaller tilt than the vehicle allows.
struct DivertSettings {
  double gate_height_m = 8.0;       ///< Base height of the terminal gate above the pad.
  double gate_radius_m = 1.0;       ///< DIVERT -> TERMINAL_DESCENT within this horizontally...
  double gate_speed_mps = 0.5;      ///< ...and slower than this,
  double gate_timeout_s = 10.0;     ///< ...within this long of the plan's end (else abandon).
  double plan_throttle_min = 0.42;  ///< Thrust band of the plan, fraction of max_thrust_n.
  double plan_throttle_max = 0.85;
  double plan_max_tilt_rad = 0.17453292519943295;  ///< 10 deg.
  double glide_slope_rad = 0.17453292519943295;    ///< 10 deg above the gate.
  double max_lateral_jerk_mps3 = 2.0;              ///< Rate limit of the planned horizontal thrust.
  double thrust_lead_s = 0.7;                      ///< Horizontal feedforward lead.
  double tracker_max_tilt_rad = 0.28;              ///< Tilt the tracker may command (~16 deg).
  /// Cycles from a first plan's request to its handoff (K; docs/fsw/guidance.md).
  int first_plan_handoff_cycles = 25;
  int replan_handoff_cycles = 10;         ///< The same for a re-plan.
  int planner_stack_kib = 256;            ///< Stack of the planner thread.
  int planner_nice = 1;                   ///< Niceness the planner thread adds (lower priority).
  double replan_period_s = 2.0;
  /// LAUNCH is refused (NAV_NOT_READY) unless the horizontal position estimate is within a
  /// pad's landing-zone radius plus this margin of the pad centre (docs/icd.md 8.1).
  double launch_pad_margin_m = 1.0;
};

/// Leg touchdown switches ([legs], docs/fdir.md section 3.8): LegSensors and TouchdownJudge
/// (legs.hpp). The stuck-closed keys are the fsw FDIR PR's leg disqualification; this PR reads
/// stuck_closed_height_m only as the height below which the legs may confirm a touchdown the
/// estimate has not.
struct LegsConfig {
  int debounce_cycles = 5;
  double stuck_closed_height_m = 1.0;
  double stuck_closed_after_liftoff_s = 2.0;
  int legs_required = 2;
  double touchdown_disagree_s = 0.5;
};

/// Mirror of fsw/config/fsw.toml.
/// Triplex replica mode (docs/fdir.md sections 5.4 and 10).
struct ReplicaConfig {
  /// Sim silence before LOCKSTEP_LOST in replica mode: longer than the voter's 5 s omission
  /// timeout, during which a replica may wait for its frame while another one stalls.
  double lockstep_timeout_s = 20.0;
};

struct FswConfig {
  ExecutiveConfig executive;
  ReplicaConfig replica;
  EstimatorConfig estimator;
  AttitudeConfig attitude;
  VerticalConfig vertical;
  HorizontalConfig horizontal;
  GuidanceConfig guidance;
  TouchdownConfig touchdown;
  AbortConfig abort;
  FaultConfig faults;
  LegsConfig legs;
  DivertSettings divert;
};

/// One landing pad of config/site.toml (docs/icd.md section 11).
struct Pad {
  std::uint8_t id = 0;
  std::string name;
  Vec3 position_m;  ///< ENU pad center, z = 0.
  double landing_zone_radius_m = 0.0;
};

/// Mirror of config/site.toml (schema_version 1).
struct SiteConfig {
  std::string name;
  int schema_version = 1;
  std::uint8_t launch_pad_id = 0;
  std::vector<Pad> pads;  ///< Filled at init only; never resized in flight.

  /// The pad with this id, or nullptr.
  [[nodiscard]] const Pad* pad(std::uint8_t id) const noexcept;
};

/// Longest site or pad name (docs/icd.md section 11.2).
inline constexpr std::size_t kMaxSiteNameLength = 32;

/// The site and pad name rule shared with crates/hs-site (docs/icd.md section 11.2):
/// 1 to kMaxSiteNameLength printable ASCII characters (0x20-0x7E), not all spaces.
[[nodiscard]] bool valid_site_name(std::string_view name) noexcept;

/// Largest comparison window and persistence count of the management sections.
inline constexpr int kMaxManagementCount = 1000;

/// Mirror of config/nav.toml (schema_version 3): navigation filter tuning
/// (docs/nav.md section 9). The defaults document the shipped file.
struct NavConfig {
  int schema_version = 3;
  struct Alignment {
    int frames = 100;
    double initial_yaw_rad = 0.0;
    Vec3 position_sigma_m{0.1, 0.1, 0.05};
    double velocity_sigma_mps = 0.02;
    double tilt_sigma_rad = 5.0e-4;
    double yaw_sigma_rad = 0.05;
    Vec3 gnss_bias_sigma_m{0.3, 0.3, 0.5};
    double altimeter_bias_sigma_m = 0.02;
  } alignment;
  struct Process {
    double accel_bias_random_walk_mps2_rts = 1.0e-5;
    double gyro_bias_random_walk_radps_rts = 1.0e-6;
    double gnss_bias_random_walk_m_rts = 0.025;          ///< 0: a random constant
    double altimeter_bias_random_walk_m_rts = 0.003;     ///< 0: a random constant
  } process;
  struct Fusion {
    int lag_frames = 7;
    double max_gnss_latency_s = 0.06;
    double gnss_outage_degraded_s = 1.0;
  } fusion;
  struct Gating {
    double gnss_position_chi2 = 16.266236196238129;
    double gnss_velocity_chi2 = 16.266236196238129;
    double altimeter_chi2 = 10.827566170662733;
    double zupt_chi2 = 16.266236196238129;
  } gating;
  struct Altimeter {
    double min_range_m = 0.2;
    double max_tilt_rad = 0.5235987755982988;
  } altimeter;
  struct Zupt {
    int window_frames = 10;
    double max_specific_force_error_mps2 = 0.05;
    double max_rate_radps = 0.01;
    double max_base_height_m = 0.2;
    double max_speed_mps = 0.1;
    double sigma_mps = 0.01;
  } zupt;
  struct Recovery {
    int gnss_reject_limit = 5;
    int altimeter_reject_limit = 20;
    int confirm_fixes = 3;
    int max_imu_hold_frames = 10;
    double reset_attitude_sigma_rad = 0.05;
  } recovery;
  struct Management {
    bool enabled = false;
  } management;
  struct ImuManagement {
    int window_frames = 10;
    double accel_threshold_mps2 = 0.08;
    double gyro_threshold_radps = 0.005;
    int isolate_frames = 5;
    int implausible_isolate_frames = 3;
    double set_change_misalignment_rad = 0.002;
  } imu_management;
  struct GnssManagement {
    int window_fixes = 5;
    Vec3 position_threshold_m{3.0, 3.0, 6.0};
    double velocity_threshold_mps = 0.3;
    int isolate_fixes = 3;
    int implausible_isolate_fixes = 3;
    int calibration_fixes = 20;
    Vec3 calibration_limit_m{2.0, 2.0, 3.5};
    Vec3 set_change_sigma_m{0.1, 0.1, 0.2};
    double tie_break_separation = 0.25;
  } gnss_management;
  struct AltimeterManagement {
    int window_samples = 10;
    double threshold_m = 0.25;
    int isolate_samples = 5;
    int implausible_isolate_samples = 3;
    double set_change_sigma_m = 0.02;
    double tie_break_separation = 0.25;
  } altimeter_management;
  struct Monitor {
    double gnss_bias_limit_sigmas = 5.0;
    double altimeter_bias_limit_sigmas = 5.0;
    int nis_window = 20;
    double gnss_nis_limit = 8.0;
    double altimeter_nis_limit = 4.0;
  } monitor;
};

/// SensorFrame period the nav filter is configured for [us] (docs/nav.md section 9.2).
inline constexpr std::int64_t kNavFramePeriodUs = 10000;

/// round(seconds * 1e6), halves away from zero (docs/nav.md section 1), saturated to the
/// std::int64_t range (NaN: 0). Section 9.2 bounds the configured durations to 3600 s.
[[nodiscard]] std::int64_t seconds_to_us(double seconds) noexcept;

/// Loads config/nav.toml strictly and applies the checks of docs/nav.md section 9.2,
/// the same as crates/hs-navcfg and tools/nav: among them (lag_frames - 1) x
/// kNavFramePeriodUs >= max_gnss_latency_s. Returns an error message on failure.
[[nodiscard]] std::optional<std::string> load_nav_config(const std::string& path, NavConfig& out);

/// Loads and validates config/site.toml with the same checks as crates/hs-site
/// (docs/icd.md section 11.2). Returns an error message on failure.
[[nodiscard]] std::optional<std::string> load_site_config(const std::string& path, SiteConfig& out);

/// Loads and validates config/vehicle.toml. Returns an error message on failure.
[[nodiscard]] std::optional<std::string> load_vehicle_config(const std::string& path,
                                                             VehicleConfig& out);

/// Loads and validates fsw/config/fsw.toml. Returns an error message on failure. Besides each
/// key's range it checks the trim observer against the attitude crossover (at least
/// kTrimObserverCrossoverRatio below) and the [divert] section against the rest of the file: the
/// plan's tilt below the tracker's, the tracker's below the ATTITUDE_LIMIT fault, and each plan
/// handoff late enough for its work bound at kPlannerUnitBoundUs per unit; and the [abort] and
/// stall-touchdown keys against the rest (check_abort, in config.cpp's anonymous namespace;
/// tested by FswConfig.AbortAndStallCrossChecks).
[[nodiscard]] std::optional<std::string> load_fsw_config(const std::string& path, FswConfig& out);

/// Time per planner work unit that the [divert] handoff check assumes, µs: above the slowest
/// unit measured on the development host (0.29 ms; docs/fsw/guidance.md).
inline constexpr double kPlannerUnitBoundUs = 400.0;
/// Work bounds of a first plan's search and of a re-plan, units (PdgSearchSettings::max_units
/// and its window search with 4 solves; flight_computer.cpp checks them against the planner).
inline constexpr int kFirstPlanMaxUnits = 615;
inline constexpr int kReplanMaxUnits = 164;

/// The gimbal trim observer must sit at least this factor below the attitude crossover.
inline constexpr double kTrimObserverCrossoverRatio = 4.0;
/// The trim clamp may use at most this fraction of the gimbal limit (the rest is the PD's).
inline constexpr double kTrimLimitGimbalFraction = 0.5;

/// Crossover of the attitude PD's normalised loop (kp + kd s) / s^2, rad/s.
[[nodiscard]] double attitude_crossover_radps(const AttitudeConfig& a) noexcept;

/// Checks fsw.toml against the vehicle: the plan's thrust band must lie inside the engine's
/// throttle range, and the trim clamp within half the gimbal limit. Returns an error message
/// on failure.
[[nodiscard]] std::optional<std::string> check_fsw_against_vehicle(const FswConfig& fsw,
                                                                   const VehicleConfig& vehicle);

}  // namespace hoverslam
