#pragma once

// Guidance: turns the flight mode and the navigation state into reference trajectories for
// the controllers, and detects touchdown.
//
//   ASCENT   spool-up hold on the pad, then a speed- and acceleration-limited climb to the
//            target height (a smooth trapezoidal profile, no reference steps)
//   HOVER    hold the target height and the launch point
//   DESCENT  descent rate proportional to height, between touchdown_speed and descent_speed,
//            rate-limited; the reference keeps going down at touchdown speed until contact
//   ABORT    the same profile with the faster abort descent rate, holding the abort point
//
// DESCENT and ABORT, entered from a moving state, first arrest the horizontal velocity
// (AbortArrest): meanwhile the hold point follows the vehicle and the descent reference is
// limited to [abort] arrest_descent_speed_mps; the hold point then stays where the arrest ended.

#include <array>
#include <cstdint>

#include "hoverslam/config.hpp"
#include "hoverslam/linalg.hpp"
#include "hoverslam/msgs/messages.hpp"
#include "hoverslam/state_access.hpp"

namespace hoverslam {

struct GuidanceOutput {
  bool engine_on = false;       ///< Engine commanded on.
  bool control_active = false;  ///< Run the controllers (else zero gimbal, throttle 0).
  bool integrate = false;       ///< Vertical integrator enabled (off on the pad).
  double height_ref_m = 0.0;    ///< Base height above the pad.
  double vz_ref_mps = 0.0;
  double az_ref_mps2 = 0.0;  ///< Feedforward vertical acceleration of the reference.
  Vec3 hold_position_m;      ///< Horizontal hold point (x, y; z unused).
};

class Guidance {
  friend struct ::hoverslam::StateAccess;  // The replica state digest (replica.cpp).
 public:
  explicit Guidance(const GuidanceConfig& config, const AbortConfig& abort = {}) noexcept
      : config_(config), abort_(abort) {}

  /// While set, DESCENT and ABORT arrest (AbortArrest): the hold point follows the vehicle
  /// and the descent reference is limited to `arrest_descent_speed_mps`, rate-limited at
  /// `arrest_descent_accel_mps2`, or at the stage-1 `descent_accel_mps2` when `limited`
  /// (AbortArrest::limited()).
  void set_arrest(bool arresting, bool limited = false) noexcept {
    arresting_ = arresting;
    arrest_limited_ = limited;
  }

  /// Call every cycle. `entered` is true in the first cycle of `mode`. `height` and
  /// `vz` are the estimated base height and vertical speed, `position` the CoM estimate.
  [[nodiscard]] GuidanceOutput update(msgs::FlightMode mode, bool entered, double time_in_mode_s,
                                      double target_height_m, double height, double vz,
                                      const Vec3& position, double dt) noexcept;

  /// Speed- and acceleration-limited step of a 1-D reference toward `target`.
  /// Updates `pos` and `vel` in place and returns the reference acceleration.
  [[nodiscard]] static double shape(double target, double max_speed, double max_accel, double dt,
                                    double& pos, double& vel) noexcept;

 private:
  void descend(double max_speed, double accel_mps2, double dt) noexcept;
  /// DESCENT and ABORT: the mode's descent, or the arrest's.
  void land_here(double mode_speed_mps, const Vec3& position, double dt) noexcept;

  GuidanceConfig config_;
  AbortConfig abort_;
  bool arresting_ = false;
  bool arrest_limited_ = false;
  double height_ref_ = 0.0;
  double vz_ref_ = 0.0;
  double az_ref_ = 0.0;
  Vec3 hold_;
};

/// The arrest that begins a descent to land where the vehicle is ([abort] in fsw.toml).
///
/// It starts on a (re)start of DESCENT or ABORT (the mode's first cycle, or ABORT's restart
/// on a change of the estimate source) when the horizontal speed is above
/// `arrest_enter_speed_mps`, and ends when it is below `arrest_exit_speed_mps` or after
/// `arrest_timeout_s`. Meanwhile the lateral command is a pure velocity null,
/// a = -arrest_gain_per_s v_h clamped to `arrest_accel_limit_mps2`, with no position term: a
/// position hold tuned for hover (ω ≈ 0.5 rad/s, 1.5 m/s², 8.6°) entered at divert speed
/// overshoots the point it holds and lands on the swing back (docs/fsw/README.md, "Abort").
///
/// A restart above the entry speed starts a new arrest even while one runs (its timeout
/// restarts); a mode change between DESCENT and ABORT below the entry speed keeps the running
/// arrest, with its start time.
///
/// The arrest is *limited* while the IMU is lost or after ENGINE_PRESSURE or ATTITUDE_LIMIT
/// (the caller's `limit` flag, latched until the arrest ends): it then asks no more of the
/// vehicle than the stage-1 ABORT did, the hover hold's tilt and the stage-1 descent rate limit
/// (FlightComputer::control, Guidance::land_here).
class AbortArrest {
  friend struct ::hoverslam::StateAccess;  // The replica state digest (replica.cpp).
 public:
  explicit AbortArrest(const AbortConfig& config) noexcept : config_(config) {}

  /// One cycle. `land_here` is true in DESCENT and ABORT, `restart` on their (re)start,
  /// `horizontal_mps` the estimated horizontal speed, `limit` whether the arrest must keep to
  /// the stage-1 limits from now on. Returns whether the arrest is active.
  bool update(bool land_here, bool restart, double horizontal_mps, double met_s,
              bool limit = false) noexcept;
  [[nodiscard]] bool active() const noexcept { return active_; }
  [[nodiscard]] bool limited() const noexcept { return active_ && limited_; }
  /// Lateral acceleration command for the horizontal velocity `v` (z ignored), at most
  /// `accel_limit_mps2` (the arrest's own limit when negative).
  [[nodiscard]] Vec3 lateral_accel(const Vec3& v, double accel_limit_mps2 = -1.0) const noexcept;

 private:
  AbortConfig config_;
  bool active_ = false;
  bool limited_ = false;
  double start_met_s_ = 0.0;
};

/// Stalled-descent touchdown ([touchdown] stall_* in fsw.toml): while descending, the
/// estimated base height below `stall_height_m`, |vz| below `speed_mps`, the height
/// reference more than `stall_ref_below_m` below the estimate and the measured thrust below
/// (1 - `stall_thrust_margin`) of the estimated weight, for `stall_time_s`.
///
/// The descent reference keeps going down at touchdown speed until contact, so in the air it
/// stays within the vertical loop's tracking error of the estimate (a few cm, see the tests).
/// It only runs away from the estimate while something other than the controller stops the
/// descent: the ground under a height estimate biased high, or an engine whose minimum thrust
/// exceeds the weight (a light vehicle at the throttle floor). The thrust condition excludes
/// the second: with the thrust that far below the weight, a vehicle in the air accelerates
/// down by more than the |vz| window allows over the hold time (check_fsw_against_vehicle). That is the case where the
/// height-based detector (TouchdownDetector) never confirms: a GNSS-only height reading
/// 0.35-0.9 m high on the ground kept the engine running for a minute in the stage-3
/// relay-fault campaign.
class GroundStallDetector {
  friend struct ::hoverslam::StateAccess;  // The replica state digest (replica.cpp).
 public:
  explicit GroundStallDetector(const TouchdownConfig& config) noexcept : config_(config) {}
  void reset() noexcept { held_s_ = 0.0; }
  [[nodiscard]] bool update(bool descending, double height, double vz, double height_ref,
                            double thrust_n, double weight_n, double dt) noexcept;

 private:
  TouchdownConfig config_;
  double held_s_ = 0.0;
};

/// Touchdown: base height below `height_m` and |vz| below `speed_mps` for `confirm_cycles`
/// consecutive cycles while descending (DESCENT or ABORT).
class TouchdownDetector {
  friend struct ::hoverslam::StateAccess;  // The replica state digest (replica.cpp).
 public:
  explicit TouchdownDetector(const TouchdownConfig& config) noexcept : config_(config) {}
  void reset() noexcept { count_ = 0; }
  /// Returns true once confirmed (and keeps returning true while the condition holds).
  [[nodiscard]] bool update(bool descending, double height, double vz) noexcept;

 private:
  TouchdownConfig config_;
  int count_ = 0;
};

/// Touchdown assessment inputs (docs/icd.md section 7.1, HARD_IMPACT): the sink rate and the
/// horizontal speed at contact, from the estimates.
///
/// Contact is a cycle in the touchdown zone (base height below `kZoneM` while descending) in
/// which the descent is arrested: |vz| below `TouchdownConfig::speed_mps` with the lowest foot
/// below `TouchdownConfig::height_m`. The lowest foot is the lowest of the vehicle.toml legs
/// (`leg_count` on the footprint circle from `first_leg_azimuth_rad`) rotated by the estimated
/// attitude, so a tilted vehicle that lands on one leg, with its base centre still above
/// `height_m`, is in contact too (the caller passes the identity attitude when the attitude is
/// not observable: the feet are then at the base height). Until issue #20 the lowest foot was
/// taken on the footprint circle (base height - r sin(tilt)), up to r sin(tilt) (1 - cos 45
/// deg) below the lowest of four legs (7.7 cm at 10 deg); in the wind sweep |vz| decides the
/// latch and the circle never moved it (docs/sil.md).
///
/// * horizontal speed: the largest estimated horizontal speed over the contact cycle and the
///   `kLookbackCycles` before it, frozen while the vehicle stays on its feet. The descent is
///   arrested 1-4 cycles after the first foot touches (sweep on the filter: all 160 landings
///   that reach contact); the look-back reaches back to that foot
///   fall without reaching up into the approach, where gusts may
///   push the speed over the limit before guidance brakes it (docs/sil.md, wind sweep). What
///   the vehicle does on its legs afterwards (rocking, pivoting about a planted foot) is not
///   an approach speed; tilt at confirmation and the GNSS tip-over check judge it.
/// * the contact is released when the lowest foot is clearly airborne again (more than
///   `kReleaseM` above `height_m`) or the base leaves the zone: an estimate glitch that looked
///   arrested and low for a cycle or two, or a bounce, then does not hide the next contact.
///   The released contact's horizontal speed is kept (largest over the contacts of the
///   descent), so a soft re-contact after a hop does not hide a harder first one either; a
///   glitch's contact is kept too, which errs on the side of reporting.
///   No contact is latched on a cycle on which the estimate source changed (filter to backup
///   or back, docs/icd.md section 9.1): the source step is such a glitch.
/// * sink rate: the largest estimated sink rate in the zone, never frozen, so a fall after
///   a glitch is still caught.
class ImpactMonitor {
  friend struct ::hoverslam::StateAccess;  // The replica state digest (replica.cpp).
 public:
  /// Touchdown zone: the assessment tracks the approach below this base height [m].
  static constexpr double kZoneM = 1.0;
  /// Cycles before contact whose horizontal speed counts as the speed at contact.
  static constexpr int kLookbackCycles = 5;
  /// The contact is released when the lowest foot rises this far above `height_m` [m].
  static constexpr double kReleaseM = 0.10;

  /// The legs are those of `vehicle` (`leg_count`, clamped to VehicleConfig::kMinLegs to
  /// kMaxLegs as the config reader bounds it).
  ImpactMonitor(const TouchdownConfig& config, const VehicleConfig& vehicle) noexcept;

  void reset() noexcept;
  /// One cycle: estimated base height [m], attitude (body to world), vertical speed (up
  /// positive) and horizontal speed [m/s]. `may_latch` false (a cycle on which the estimate
  /// source changed, so the height and the vertical speed step) samples the cycle but latches
  /// no contact.
  void update(bool descending, double height_m, const Quat& attitude, double vz_mps,
              double horizontal_mps, bool may_latch = true) noexcept;
  /// Height of the lowest foot [m] for a base-centre height and an attitude: the base height
  /// plus the lowest world-z offset of the legs (body points on the base plane).
  [[nodiscard]] double lowest_foot_m(double height_m, const Quat& attitude) const noexcept;

  [[nodiscard]] bool contact() const noexcept { return contact_; }
  /// Largest sink rate in the zone so far this descent [m/s] (0 before the zone).
  [[nodiscard]] double sink_mps() const noexcept { return sink_max_; }
  /// Largest horizontal speed at any contact so far this descent, and of the latest cycles
  /// (at the current contact, its frozen value; before it, the look-back window) [m/s].
  [[nodiscard]] double horizontal_mps() const noexcept;

 private:
  TouchdownConfig config_;
  std::array<Vec3, VehicleConfig::kMaxLegs> legs_{};  ///< Feet from the base centre, body.
  int leg_count_ = 0;
  bool contact_ = false;
  double sink_max_ = 0.0;
  double released_max_ = 0.0;  ///< Largest horizontal speed of the released contacts.
  std::array<double, kLookbackCycles + 1> recent_{};  ///< Horizontal speed, ring buffer.
  int recent_count_ = 0;
  int recent_next_ = 0;

  [[nodiscard]] double window_max_mps() const noexcept;
  /// Ends the contact, if any, keeping its horizontal speed in `released_max_`.
  void release() noexcept;
};

}  // namespace hoverslam
