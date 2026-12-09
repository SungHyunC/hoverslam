#include "hoverslam/replica.hpp"

#include <algorithm>
#include <array>
#include <bit>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <string_view>
#include <type_traits>
#include <utility>

#include "hoverslam/command_handler.hpp"
#include "hoverslam/command_sequence.hpp"
#include "hoverslam/controllers.hpp"
#include "hoverslam/estimator.hpp"
#include "hoverslam/event_queue.hpp"
#include "hoverslam/fault_monitor.hpp"
#include "hoverslam/flight_computer.hpp"
#include "hoverslam/flight_mode_machine.hpp"
#include "hoverslam/guidance.hpp"
#include "hoverslam/guidance/divert.hpp"
#include "hoverslam/guidance/land_at.hpp"
#include "hoverslam/guidance/pdg.hpp"
#include "hoverslam/guidance/pdg_planner.hpp"
#include "hoverslam/guidance/plan_worker.hpp"
#include "hoverslam/guidance/tracker.hpp"
#include "hoverslam/linalg.hpp"
#include "hoverslam/msgs/messages.hpp"
#include "hoverslam/nav/management.hpp"
#include "hoverslam/nav/nav_filter.hpp"
#include "hoverslam/nav_estimator.hpp"
#include "hoverslam/sensor_units.hpp"
#include "hoverslam/transport.hpp"

namespace hoverslam {
namespace {

template <typename T>
struct IsStdArray : std::false_type {};
template <typename T, std::size_t N>
struct IsStdArray<std::array<T, N>> : std::true_type {};

template <typename T>
struct IsOptional : std::false_type {};
template <typename T>
struct IsOptional<std::optional<T>> : std::true_type {};

template <typename T>
struct IsWindow : std::false_type {};
template <std::size_t M>
struct IsWindow<nav::Window<M>> : std::true_type {};

template <typename T>
struct IsKindManager : std::false_type {};
template <std::size_t M, std::size_t R>
struct IsKindManager<nav::KindManager<M, R>> : std::true_type {};

template <typename T>
struct IsEpochAssembler : std::false_type {};
template <typename V>
struct IsEpochAssembler<nav::EpochAssembler<V>> : std::true_type {};

template <typename T>
concept Message = requires { T::kApid; typename T::Buffer; };

template <typename T>
concept MatrixLike = requires(T& m) {
  m.data;
  m(0, 0);
};

template <typename T>
[[nodiscard]] constexpr auto as_unsigned(T value) noexcept {
  if constexpr (std::is_enum_v<T>) {
    return static_cast<std::make_unsigned_t<std::underlying_type_t<T>>>(
        static_cast<std::underlying_type_t<T>>(value));
  } else {
    return static_cast<std::make_unsigned_t<T>>(value);
  }
}

/// Serialises into the digest (docs/fdir.md section 5.3): doubles by their bits, integers at
/// their width, enums as their representation, bools as one byte, little-endian.
class DigestVisitor {
 public:
  explicit DigestVisitor(StateDigest& digest) noexcept : d_(&digest) {}

  template <typename T>
  void scalar(const T& x) noexcept {
    if constexpr (std::is_same_v<T, bool>) {
      d_->le<std::uint8_t>(x ? 1U : 0U);
    } else if constexpr (std::is_same_v<T, double>) {
      d_->le(std::bit_cast<std::uint64_t>(x));
    } else if constexpr (std::is_same_v<T, float>) {
      d_->le(std::bit_cast<std::uint32_t>(x));
    } else {
      d_->le(as_unsigned(x));
    }
  }
  void presence(bool present) noexcept { d_->le<std::uint8_t>(present ? 1U : 0U); }
  /// A message struct: its canonical wire encoding (field by field, no padding).
  template <typename M>
  void message(const M& m) noexcept {
    typename M::Buffer buf{};
    msgs::encode_into(m, msgs::PacketMeta{}, buf);
    for (const std::uint8_t b : buf) {
      d_->byte(b);
    }
  }

 private:
  StateDigest* d_;
};

/// Counts scalars, or flips one bit of scalar `target`.
class FlipVisitor {
 public:
  FlipVisitor(std::size_t target, unsigned bit, bool doubles_only) noexcept
      : target_(target), bit_(bit), doubles_only_(doubles_only) {}

  template <typename T>
  void scalar(T& x) noexcept {
    using U = std::remove_const_t<T>;
    if (doubles_only_ && !std::is_same_v<U, double>) {
      return;
    }
    if (count_++ != target_ || done_) {
      return;
    }
    if constexpr (!std::is_const_v<T>) {
      done_ = true;
      if constexpr (std::is_same_v<U, bool>) {
        x = !x;
      } else if constexpr (std::is_same_v<U, double>) {
        x = std::bit_cast<double>(std::bit_cast<std::uint64_t>(x) ^ (1ULL << (bit_ % 64U)));
      } else if constexpr (std::is_same_v<U, float>) {
        x = std::bit_cast<float>(std::bit_cast<std::uint32_t>(x) ^ (1U << (bit_ % 32U)));
      } else if constexpr (std::is_enum_v<U>) {
        using R = std::underlying_type_t<U>;
        const auto mask = static_cast<std::make_unsigned_t<R>>(1ULL << (bit_ % (8U * sizeof(R))));
        x = static_cast<U>(static_cast<R>(as_unsigned(x) ^ mask));
      } else {
        x = static_cast<U>(as_unsigned(x) ^
                           static_cast<std::make_unsigned_t<U>>(1ULL << (bit_ % (8U * sizeof(U)))));
      }
    }
  }
  void presence(bool /*present*/) noexcept {}
  template <typename M>
  void message(const M& /*m*/) noexcept {}

  [[nodiscard]] std::size_t count() const noexcept { return count_; }
  [[nodiscard]] bool done() const noexcept { return done_; }

 private:
  std::size_t target_;
  unsigned bit_;
  bool doubles_only_;
  std::size_t count_ = 0;
  bool done_ = false;
};

/// Sets every scalar to a value fixed by its byte offset in the flight computer, and every
/// message to its default: the golden digest (tests/test_replica.cpp) then depends on which
/// members the field lists hash, in which order and at which type, and on nothing else. The
/// value follows the member, not its place in a list, so two swapped fields move the digest.
class FillVisitor {
 public:
  explicit FillVisitor(const FlightComputer& fc) noexcept
      : base_(std::bit_cast<std::uintptr_t>(&fc)) {}

  template <typename T>
  void scalar(T& x) noexcept {
    using U = std::remove_const_t<T>;
    if constexpr (!std::is_const_v<T>) {
      const std::uint64_t k = std::bit_cast<std::uintptr_t>(&x) - base_;
      if constexpr (std::is_same_v<U, bool>) {
        x = (k & 1U) != 0;
      } else if constexpr (std::is_floating_point_v<U>) {
        x = static_cast<U>(k) + static_cast<U>(0.25);
      } else if constexpr (std::is_enum_v<U>) {
        x = static_cast<U>(static_cast<std::underlying_type_t<U>>(k & 0x7FU));
      } else {
        x = static_cast<U>(k);
      }
    }
  }
  void presence(bool /*present*/) noexcept {}
  template <typename M>
  void message(M& m) noexcept {
    if constexpr (!std::is_const_v<M>) {
      m = M{};
    }
  }

 private:
  std::uintptr_t base_;
};

/// Every double and float finite.
class FiniteVisitor {
 public:
  template <typename T>
  void scalar(const T& x) noexcept {
    if constexpr (std::is_floating_point_v<T>) {
      ok_ = ok_ && std::isfinite(x);
    }
  }
  void presence(bool /*present*/) noexcept {}
  template <typename M>
  void message(const M& /*m*/) noexcept {}
  [[nodiscard]] bool ok() const noexcept { return ok_; }

 private:
  bool ok_ = true;
};

/// The index of the double at `target` among a region's doubles (the order flip_region uses).
class WordOfVisitor {
 public:
  explicit WordOfVisitor(const void* target) noexcept : target_(target) {}
  template <typename T>
  void scalar(const T& x) noexcept {
    if constexpr (std::is_same_v<std::remove_const_t<T>, double>) {
      if (!found_.has_value() && static_cast<const void*>(&x) == target_) {
        found_ = count_;
      }
      ++count_;
    }
  }
  void presence(bool /*present*/) noexcept {}
  template <typename M>
  void message(const M& /*m*/) noexcept {}
  [[nodiscard]] std::optional<std::size_t> found() const noexcept { return found_; }

 private:
  const void* target_;
  std::size_t count_ = 0;
  std::optional<std::size_t> found_;
};

/// The size of T, pinned (the tripwire below). The compiler prints both sizes on a mismatch.
template <typename T, std::size_t Pinned>
[[nodiscard]] constexpr bool pinned() noexcept {
  static_assert(sizeof(T) == Pinned,
                "a registered state class changed: hash or exclude the member in replica.cpp, "
                "then pin its new size (docs/fdir.md section 5.3)");
  return true;
}

}  // namespace

/// Friend of every registered class: the field lists of the state objects.
struct StateAccess {
  template <typename V, typename T>
  static void field(V& v, T& x) noexcept {
    using U = std::remove_const_t<T>;
    if constexpr (std::is_arithmetic_v<U> || std::is_enum_v<U>) {
      v.scalar(x);
    } else if constexpr (IsStdArray<U>::value) {
      for (auto& e : x) {
        field(v, e);
      }
    } else if constexpr (IsOptional<U>::value) {
      v.presence(x.has_value());
      if (x.has_value()) {
        field(v, *x);
      }
    } else if constexpr (Message<U>) {
      v.message(x);
    } else if constexpr (MatrixLike<U>) {
      field(v, x.data);
    } else {
      members(v, x);
    }
  }

  template <typename V, typename... T>
  static void fields(V& v, T&... x) noexcept {
    (field(v, x), ...);
  }

  // NOLINTNEXTLINE(readability-function-cognitive-complexity): one branch per type.
  template <typename V, typename S>
  static void members(V& v, S& s) noexcept {
    using U = std::remove_const_t<S>;
    if constexpr (std::is_same_v<U, Vec3>) {
      fields(v, s.x, s.y, s.z);
    } else if constexpr (std::is_same_v<U, Quat>) {
      fields(v, s.w, s.x, s.y, s.z);
    } else if constexpr (std::is_same_v<U, NavState>) {
      fields(v, s.position_m, s.velocity_mps, s.attitude, s.body_rate_radps, s.accel_world_mps2,
             s.position_sigma_m, s.velocity_sigma_mps, s.imu_outage_cycles, s.initialized);
    } else if constexpr (std::is_same_v<U, EstimateError>) {
      fields(v, s.position_m, s.velocity_mps, s.roll_rad);
    } else if constexpr (std::is_same_v<U, GateStats>) {
      fields(v, s.gnss_tested, s.gnss_rejected, s.gnss_max_d2, s.altimeter_tested,
             s.altimeter_rejected, s.altimeter_max_d2);
    } else if constexpr (std::is_same_v<U, nav::State>) {
      fields(v, s.p, s.v, s.q, s.ba, s.bg, s.bp, s.bh);  // The 20 nominal states.
    } else if constexpr (std::is_same_v<U, nav::Record>) {
      fields(v, s.tick, s.met_us, s.status, s.fused_met_us, s.state, s.covariance, s.counts);
    } else if constexpr (std::is_same_v<U, nav::GatedUpdate>) {
      fields(v, s.kind, s.d2);
    } else if constexpr (std::is_same_v<U, nav::Frame>) {
      fields(v, s.tick, s.met_us, s.imu_specific_force_mps2, s.imu_angular_rate_radps,
             s.imu_valid, s.gnss_position_m, s.gnss_velocity_mps, s.gnss_valid, s.gnss_fix_count,
             s.gnss_time_met_us, s.altimeter_range_m, s.altimeter_valid, s.altimeter_count,
             s.altimeter_time_met_us);
    } else if constexpr (std::is_same_v<U, SensorSample>) {
      fields(v, s.imu_specific_force_mps2, s.imu_angular_rate_radps, s.imu_valid, s.imu_count,
             s.gnss_position_m, s.gnss_velocity_mps, s.gnss_valid, s.gnss_fix_count,
             s.gnss_time_met_us, s.altimeter_range_m, s.altimeter_valid, s.altimeter_count,
             s.altimeter_time_met_us, s.leg_contact, s.engine_chamber_pressure_pa,
             s.gimbal_angle_meas_rad);
    } else if constexpr (std::is_same_v<U, nav::ManagementEvent>) {
      fields(v, s.code, s.value);
    } else if constexpr (std::is_same_v<U, nav::ManagementRecord>) {
      fields(v, s.set_status, s.health, s.isolation, s.statistic, s.excluded, s.gnss_calibrated,
             s.gnss_calibration_m, s.monitor_flags, s.events, s.event_count, s.fused);
    } else if constexpr (std::is_same_v<U, nav::EventList>) {
      fields(v, s.events_, s.size_);
    } else if constexpr (IsWindow<U>::value) {
      // The live entries, oldest first: a slot outside them is never read again before it is
      // overwritten. Clamped, so a corrupted size cannot read past the ring.
      fields(v, s.head_, s.size_);
      const std::size_t n = std::min<std::size_t>(s.size_, nav::kMaxWindow);
      for (std::size_t i = 0; i < n; ++i) {
        field(v, element(s.entries_, (s.head_ + i) % nav::kMaxWindow));
      }
    } else if constexpr (IsKindManager<U>::value) {
      // Not kind_, thresholds_, window_, isolate_after_, implausible_after_, gate_,
      // separation_: configuration.
      fields(v, s.isolated_, s.reason_, s.health_, s.statistic_, s.excluded_, s.implausible_run_,
             s.odd_run_, s.absent_run_, s.windows_, s.disagree_, s.tie_windows_, s.tie_unit_,
             s.tie_run_);
    } else if constexpr (IsEpochAssembler<U>::value) {
      // Not timeout_us_: configuration. The pending samples, each its time and value.
      for (auto& pending : s.pending_) {
        v.presence(pending.has_value());
        if (pending.has_value()) {
          fields(v, pending->t, pending->value);
        }
      }
      fields(v, s.last_time_, s.last_epoch_);
    } else if constexpr (std::is_same_v<U, nav::ManagedFilter::Fix>) {
      fields(v, s.p, s.v);
    } else if constexpr (std::is_same_v<U, nav::NavFilter::Epoch>) {
      fields(v, s.met_us, s.imu_f, s.imu_w, s.held, s.zupt, s.has_gnss, s.has_altimeter,
             s.gnss_time_us, s.gnss_position, s.gnss_velocity, s.altimeter_range);
    } else if constexpr (std::is_same_v<U, AxisKalman>) {
      fields(v, s.p_, s.v_, s.ppp_, s.ppv_, s.pvv_);
    } else if constexpr (std::is_same_v<U, CommandHandler::Pending>) {
      fields(v, s.cmd, s.source);
    } else if constexpr (std::is_same_v<U, CommandHandler::SourceState>) {
      fields(v, s.any, s.last_seq, s.last_opcode, s.last_reason, s.last_value);
    } else if constexpr (std::is_same_v<U, FaultMonitor::Filter>) {
      fields(v, s.active, s.true_s, s.false_s);
    } else if constexpr (std::is_same_v<U, GuidanceOutput>) {
      fields(v, s.engine_on, s.control_active, s.integrate, s.height_ref_m, s.vz_ref_mps,
             s.az_ref_mps2, s.hold_position_m);
    } else if constexpr (std::is_same_v<U, guidance::LandAtCommand>) {
      // Not plan_wait_ns: a host measurement (docs/fdir.md section 5.3).
      fields(v, s.thrust_dir_world, s.throttle, s.max_tilt_rad, s.at_gate, s.abandon, s.units,
             s.planner_overrun);
    } else if constexpr (std::is_same_v<U, guidance::PdgInput>) {
      fields(v, s.position_m, s.velocity_mps, s.mass_kg, s.target_position_m,
             s.target_velocity_mps, s.thrust_accel_mps2, s.glide_slope_from_s);
    } else if constexpr (std::is_same_v<U, guidance::PdgTrajectory>) {
      fields(v, s.tf_s, s.dt_s, s.position_m, s.velocity_mps, s.mass_kg, s.thrust_accel_mps2,
             s.propellant_kg, s.cost, s.terminal_position_slack_m, s.terminal_velocity_slack_mps,
             s.glide_slope_slack_m, s.ceiling_slack_m, s.final_mass_slack);
    } else if constexpr (std::is_same_v<U, guidance::PdgViolations>) {
      fields(v, s.thrust_low_n, s.thrust_high_n, s.tilt_rad, s.glide_slope_m, s.ceiling_m,
             s.terminal_position_m, s.terminal_velocity_mps);
    } else if constexpr (std::is_same_v<U, guidance::PdgPlan>) {
      fields(v, s.feasible, s.reasons, s.t0_s, s.input, s.trajectory, s.violations, s.converged,
             s.solves, s.iterations, s.units);
    } else if constexpr (std::is_same_v<U, guidance::PlanRequest>) {
      fields(v, s.input, s.t0_s, s.window, s.tf_lo_s, s.tf_hi_s, s.evaluations, s.anchor_tf_s);
    } else {
      static_assert(!sizeof(U*), "StateAccess: no field list for this type");
    }
  }

  // ---- The registered objects (docs/fdir.md section 5.3), in registration order. ----

  /// 1. The mode, its timers and the liftoff time; the cycle count and MET.
  template <typename V, typename F>
  static void mode(V& v, F& fc) noexcept {
    auto& m = fc.modes_;
    fields(v, m.mode_, m.entry_met_s_, m.target_altitude_m_, m.hover_duration_s_,
           m.transitions_);
    fields(v, fc.cycles_, fc.met_s_, fc.seen_transitions_, fc.crashed_, fc.target_pad_id_,
           fc.imu_degraded_, fc.fallback_latched_);
  }
  /// 2. The command handler: queued commands, the last sequence numbers, the sequence
  /// cursor and the stamps and controls applied.
  template <typename V, typename F>
  static void command_handler(V& v, F& fc, const ReplicaState* r) noexcept {
    auto& c = fc.commands_;
    fields(v, c.queue_, c.head_, c.count_, c.uplink_, c.sequence_, fc.sequence_.index_);
    if (r != nullptr) {
      fields(v, r->last_stamp_seq, r->last_control_seq, r->isolated_mask);
    }
  }
  /// 3. The fault monitor: active faults, persistence timers and counters (the filters and
  /// latches of faults 11-15 among them), and the navigation redundancy (IMU or GNSS SIMPLEX,
  /// which abandons a divert).
  template <typename V, typename F>
  static void fault_monitor(V& v, F& fc) noexcept {
    auto& f = fc.faults_;
    fields(v, f.filters_, f.mask_, f.since_fix_s_, f.imu_bad_cycles_, f.nav_invalid_cycles_,
           f.nav_redundancy_low_);
  }
  /// 4. The event queue and the event and telemetry sequence counters.
  template <typename V, typename F>
  static void event_queue(V& v, F& fc, const ReplicaState* r) noexcept {
    auto& e = fc.events_;
    fields(v, e.buffer_, e.head_, e.size_, e.next_id_, e.dropped_);
    if (r != nullptr) {
      field(v, r->seq_counts);
    }
  }
  /// 5. Measurement management (docs/nav.md section 12.12): per kind the validity runs, the
  /// pair windows, the latched isolations and reasons, the health, the tie-break's windows,
  /// unit and run; the pending samples and last epoch times; the sample counts; the carried
  /// angular rates; the fused fix and altimeter sample; the calibration; the NIS windows and
  /// monitor flags; and the frame's events and record (SensorHealth's source).
  template <typename V, typename F>
  static void measurement_management(V& v, F& fc) noexcept {
    auto& m = fc.estimator_.filter_;
    fields(v, m.imu_, m.gnss_, m.alt_, m.gnss_epochs_, m.alt_epochs_, m.prev_imu_count_,
           m.prev_gnss_count_, m.prev_alt_count_, m.omega_, m.omega_prev_);
    fields(v, m.fused_gnss_valid_, m.fused_gnss_count_, m.fused_gnss_time_, m.fused_gnss_,
           m.fused_alt_valid_, m.fused_alt_count_, m.fused_alt_time_, m.fused_alt_range_);
    fields(v, m.calibrated_, m.calibration_changed_, m.cal_sum_, m.cal_n_, m.calibration_,
           m.gnss_nis_, m.alt_nis_, m.flags_, m.frame_imu_, m.events_, m.record_);
  }
  /// 6. The leg sensors: the last switches and the touchdown debounce count; the debounced
  /// legs (debounce counts, the debounced, armed, disqualified and excluded masks); the
  /// touchdown judge (the stopped-cycle count, the estimate-only time, the TOUCHDOWN_DISAGREE
  /// latch and its event); the descent's leg-contact latch, its LEG_CONTACT event and the
  /// leaning-on-the-legs count.
  template <typename V, typename F>
  static void leg_sensors(V& v, F& fc) noexcept {
    fields(v, fc.leg_contact_, fc.touchdown_.count_);
    auto& l = fc.legs_;
    fields(v, l.closed_cycles_, l.debounced_, l.armed_, l.disqualified_, l.excluded_);
    auto& j = fc.judge_;
    fields(v, j.stopped_cycles_, j.estimate_only_s_, j.disagree_, j.raised_);
    fields(v, fc.leg_contact_seen_, fc.leg_contact_reported_, fc.tilted_on_legs_,
           fc.liftoff_met_s_);
  }
  /// 7. The navigation filter: nominal state, covariance, the fixed-lag buffer, the counts,
  /// the status, divergence and recovery; the estimator's selection and output.
  template <typename V, typename F>
  static void nav_filter(V& v, F& fc) noexcept {
    auto& n = fc.estimator_.filter_.nav_;
    fields(v, n.status_, n.align_sum_, n.align_n_, n.initialized_, n.x_, n.p_, n.fused_met_us_,
           n.init_met_us_, n.last_pos_time_us_, n.last_f_, n.last_w_, n.buffer_, n.head_,
           n.size_, n.counts_, n.prev_gnss_count_, n.prev_alt_count_, n.have_prev_,
           n.prev_met_us_, n.still_run_, n.imu_hold_, n.invalid_, n.confirming_, n.confirm_,
           n.reject_run_, n.alt_reject_run_, n.record_, n.output_accel_, n.last_reset_shift_m_,
           n.gated_, n.gated_size_);
    auto& e = fc.estimator_;
    fields(v, e.output_, e.error_, e.shown_, e.on_backup_, e.finite_);
    fields(v, fc.last_fix_count_, fc.nav_resets_, fc.reset_reported_, fc.reset_event_met_s_,
           fc.tipped_fixes_);
  }
  /// 8. The backup estimator.
  template <typename V, typename F>
  static void backup_estimator(V& v, F& fc) noexcept {
    auto& b = fc.estimator_.backup_;
    fields(v, b.state_, b.axis_x_, b.axis_y_, b.axis_z_, b.ref_accel_world_,
           b.last_gnss_velocity_, b.thrust_n_, b.mass_kg_, b.model_force_, b.model_alpha_bias_,
           b.gimbal_bias_rad_, b.recovery_s_, b.since_last_fix_s_, b.last_fix_count_,
           b.have_fix_, b.corrected_, b.gates_, b.imu_lost_);
    // The backup's input (the fused frame with management on) and the fused altimeter count
    // it last read.
    fields(v, fc.estimator_.backup_input_, fc.estimator_.backup_altimeter_count_);
  }
  /// 9. The actuator-model dead reckoning: the engine model and the last command.
  template <typename V, typename F>
  static void dead_reckoning(V& v, F& fc) noexcept {
    fields(v, fc.expected_throttle_, fc.engine_on_time_s_, fc.thrust_est_n_, fc.output_);
  }
  /// 10. The controllers' integrators and the gimbal trim.
  template <typename V, typename F>
  static void controllers(V& v, F& fc) noexcept {
    auto& a = fc.attitude_;
    fields(v, fc.vertical_.integral_, a.previous_, a.trim_, a.bias_est_rad_, a.torque_est_nm_,
           a.rate_est_radps_, a.observing_, a.integrate_trim_, fc.land_at_.tracker_.integral_);
  }
  /// 11. Guidance: references, the abort arrest, the lower-height rule, LAND_AT and the divert (state, active plan, the plan taken,
  /// the pending request and its handoff cycle).
  template <typename V, typename F>
  static void guidance_state(V& v, F& fc) noexcept {
    auto& g = fc.guidance_;
    fields(v, g.height_ref_, g.vz_ref_, g.az_ref_, g.hold_, g.arresting_, g.arrest_limited_,
           fc.guidance_out_, fc.land_cmd_);
    fields(v, fc.arrest_.active_, fc.arrest_.limited_, fc.arrest_.start_met_s_);
    auto& h = fc.height_rule_;
    fields(v, h.diffs_, h.count_, h.next_, h.mean_, h.engaged_, h.committed_, h.offset_,
           h.bound_);
    auto& l = fc.land_at_;
    fields(v, l.terminal_duration_s_, l.active_, l.terminal_started_, l.pad_id_, l.pad_,
           l.plan_id_, l.next_plan_id_, l.arrived_s_, l.time_to_go_s_, l.height_ref_, l.vz_ref_,
           l.az_ref_);
    auto& d = l.divert_;
    fields(v, d.phase_, d.hold_, d.first_start_s_, d.active_, d.last_, d.due_cycle_,
           d.outstanding_, d.has_active_, d.replanning_, d.has_completed_, d.next_replan_s_,
           d.replans_, d.replans_rejected_, d.overruns_);
    if constexpr (std::is_const_v<F>) {
      // The request's inputs, a copy taken under the worker's lock.
      guidance::PlanRequest request;
      const bool pending = d.worker_.pending_request(request);
      v.presence(pending);
      if (pending) {
        field(v, request);
      }
    }
  }
  /// 12. The touchdown detector, the ground-stall detector (its window and the thrust deficit
  /// over it) and the ImpactMonitor.
  template <typename V, typename F>
  static void touchdown(V& v, F& fc) noexcept {
    auto& i = fc.impact_;
    fields(v, fc.touchdown_.count_, fc.stall_.held_s_, fc.stall_.deficit_mps_, i.leg_count_,
           i.contact_, i.sink_max_, i.released_max_,
           i.recent_, i.recent_count_, i.recent_next_);
  }
  /// 13. The propellant estimate.
  template <typename V, typename F>
  static void propellant(V& v, F& fc) noexcept {
    field(v, fc.mass_kg_);
  }

  // ---- The tripwire (docs/fdir.md section 5.3). ----
  //
  // Every class a field list above reads, and every struct the lists descend into, with its
  // size on the CI toolchain (x86-64, libstdc++). A member added or removed changes the size
  // and stops the build here: hash it (its field list above) or exclude it (the list below,
  // with the reason), then pin the new size. A field dropped from a list or two fields
  // swapped leave the sizes alone; the golden digest (tests/test_replica.cpp) catches those.
  //
  // Not hashed, on purpose:
  //   configuration, constant after construction: FlightComputer vehicle_, config_, site_;
  //     FlightModeMachine timings_; SequenceCursor entries_; FaultMonitor config_, settle_s_;
  //     NavFilter params_, lag_, alignment_frames_, zupt_window_, reject_limit_,
  //     alt_reject_limit_, confirm_fixes_, max_hold_, degraded_after_us_, cos_max_tilt_;
  //     ManagedFilter params_, on_, limits_, rot_units_ (the units' misalignment
  //     rotations); KindManager kind_, thresholds_, window_, isolate_after_,
  //     implausible_after_, gate_, separation_; EpochAssembler timeout_us_;
  //     CascadedEstimator vehicle_, config_; VerticalController and PlanTracker config_, g0_,
  //     max_thrust_n_, throttle_min_, throttle_max_; AttitudeController config_,
  //     gimbal_limit_rad_, gimbal_rate_limit_radps_, lever_z_m_; HorizontalController (all
  //     configuration: it keeps no state); Guidance config_, abort_; AbortArrest, AbortHeightRule,
  //     GroundStallDetector, TouchdownDetector config_; ImpactMonitor config_, legs_;
  //     LegSensors config_, leg_count_; TouchdownJudge touchdown_, legs_;
  //     LandAtGuidance config_, g0_; DivertGuidance config_, initial_latency_s_, lookahead_s_;
  //   host measurements (5.3): FlightComputer timing_; NavEstimator filter_time_,
  //     filter_gnss_time_; LandAtCommand plan_wait_ns;
  //   a test hook, never set in flight: FlightComputer nav_status_override_;
  //   rewritten by ReplicaLink::begin_cycle before every step: DivertGuidance
  //     wait_for_plans_, decision_;
  //   the planner thread (PlanWorker, all of it): its request is hashed through
  //     pending_request() (object 11) and its result enters the state only at the stamped
  //     take; the rest is threading, host statistics and the stack.
  // Every other member is hashed in the object named in its field list.
#if defined(__x86_64__) && defined(__GLIBCXX__)
  static_assert(pinned<FlightComputer, 1158424>());
  static_assert(pinned<FlightModeMachine, 64>());
  static_assert(pinned<CommandHandler, 240>());
  static_assert(pinned<CommandHandler::Pending, 24>());
  static_assert(pinned<CommandHandler::SourceState, 16>());
  static_assert(pinned<SequenceCursor, 24>());
  static_assert(pinned<FaultMonitor, 552>());
  static_assert(pinned<FaultMonitor::Filter, 24>());
  static_assert(pinned<EventQueue, 920>());
  static_assert(pinned<NavEstimator, 502864>());
  static_assert(pinned<nav::NavFilter, 15976>());
  static_assert(pinned<nav::NavFilter::Epoch, 128>());
  static_assert(pinned<nav::State, 160>());
  static_assert(pinned<nav::Record, 3128>());
  static_assert(pinned<nav::GatedUpdate, 16>());
  static_assert(pinned<nav::ManagedFilter, 467912>());
  static_assert(pinned<nav::ManagedFilter::ImuKind, 168320>());
  static_assert(pinned<nav::ManagedFilter::GnssKind, 216320>());
  static_assert(pinned<nav::ManagedFilter::AltKind, 48280>());
  static_assert(pinned<nav::EpochAssembler<nav::ManagedFilter::Fix>, 264>());
  static_assert(pinned<nav::EpochAssembler<double>, 144>());
  static_assert(pinned<nav::ManagedFilter::Fix, 48>());
  static_assert(pinned<nav::Window<1>, 8016>());
  static_assert(pinned<nav::EventList, 184>());
  static_assert(pinned<nav::ManagementEvent, 16>());
  static_assert(pinned<nav::ManagementRecord, 560>());
  static_assert(pinned<nav::Frame, 160>());
  static_assert(pinned<SensorSample, 176>());
  static_assert(pinned<NavState, 184>());
  static_assert(pinned<EstimateError, 56>());
  static_assert(pinned<GateStats, 32>());
  static_assert(pinned<CascadedEstimator, 1440>());
  static_assert(pinned<AxisKalman, 40>());
  static_assert(pinned<VerticalController, 88>());
  static_assert(pinned<AttitudeController, 160>());
  static_assert(pinned<HorizontalController, 24>());
  static_assert(pinned<guidance::PlanTracker, 136>());
  static_assert(pinned<Guidance, 224>());
  static_assert(pinned<GuidanceOutput, 56>());
  static_assert(pinned<AbortArrest, 104>());
  static_assert(pinned<AbortHeightRule, 536>());
  static_assert(pinned<GroundStallDetector, 80>());
  static_assert(pinned<LegSensors, 96>());
  static_assert(pinned<TouchdownJudge, 128>());
  static_assert(pinned<TouchdownDetector, 72>());
  static_assert(pinned<ImpactMonitor, 336>());
  static_assert(pinned<guidance::LandAtGuidance, 650008>());
  static_assert(pinned<guidance::LandAtCommand, 64>());
  static_assert(pinned<guidance::DivertGuidance, 649344>());
  static_assert(pinned<guidance::PlanWorker, 645024>());
  static_assert(pinned<guidance::PlanRequest, 184>());
  static_assert(pinned<guidance::PdgInput, 136>());
  static_assert(pinned<guidance::PdgPlan, 1976>());
  static_assert(pinned<guidance::PdgTrajectory, 1728>());
  static_assert(pinned<guidance::PdgViolations, 80>());
  static_assert(pinned<Vec3, 24>());
  static_assert(pinned<Quat, 32>());
#endif

  template <typename V, typename F>
  static void object(std::size_t index, V& v, F& fc, const ReplicaState* r) noexcept {
    switch (index) {
      case 0: mode(v, fc); break;
      case 1: command_handler(v, fc, r); break;
      case 2: fault_monitor(v, fc); break;
      case 3: event_queue(v, fc, r); break;
      case 4: measurement_management(v, fc); break;
      case 5: leg_sensors(v, fc); break;
      case 6: nav_filter(v, fc); break;
      case 7: backup_estimator(v, fc); break;
      case 8: dead_reckoning(v, fc); break;
      case 9: controllers(v, fc); break;
      case 10: guidance_state(v, fc); break;
      case 11: touchdown(v, fc); break;
      case 12: propellant(v, fc); break;
      default: break;
    }
  }

  /// The named fields an X3 case may flip (sil_triplex.py asks hs-fsw --region-word for their
  /// word): persistent values the cycle carries forward, so that a flip leaves a trace. A
  /// name resolves through the field's address, so a change of the layout cannot move it.
  static const double* named_field(msgs::InjectRegion r, std::string_view name,
                                   const FlightComputer& fc) noexcept {
    switch (r) {
      case msgs::InjectRegion::kNavState:
        return name == "x.p.x" ? fc.estimator_.filter_.nav_.x_.p.data() : nullptr;
      case msgs::InjectRegion::kNavCovariance:
        return name == "p.0.0" ? fc.estimator_.filter_.nav_.p_.data.data() : nullptr;
      case msgs::InjectRegion::kBackupEstimator:
        return name == "axis_x.p" ? &fc.estimator_.backup_.axis_x_.p_ : nullptr;
      case msgs::InjectRegion::kController:
        return name == "vertical.integral" ? &fc.vertical_.integral_ : nullptr;
      case msgs::InjectRegion::kGuidance:
        return name == "land_at.pad.x" ? &fc.land_at_.pad_.x : nullptr;
    }
    return nullptr;
  }

  template <typename V>
  static void region(msgs::InjectRegion r, V& v, FlightComputer& fc) noexcept {
    switch (r) {
      case msgs::InjectRegion::kNavState: field(v, fc.estimator_.filter_.nav_.x_); break;
      case msgs::InjectRegion::kNavCovariance: field(v, fc.estimator_.filter_.nav_.p_); break;
      case msgs::InjectRegion::kBackupEstimator: backup_estimator(v, fc); break;
      case msgs::InjectRegion::kController: controllers(v, fc); break;
      case msgs::InjectRegion::kGuidance: guidance_state(v, fc); break;
    }
  }
};

void digest_object(std::size_t index, const FlightComputer& fc, const ReplicaState& replica,
                   StateDigest& digest) noexcept {
  DigestVisitor v(digest);
  StateAccess::object(index, v, fc, &replica);
}

std::uint64_t state_digest(const FlightComputer& fc, const ReplicaState& replica) noexcept {
  StateDigest digest;
  for (std::size_t i = 0; i < kStateObjects.size(); ++i) {
    digest_object(i, fc, replica, digest);
  }
  return digest.value();
}

std::size_t object_words(std::size_t index, FlightComputer& fc) noexcept {
  FlipVisitor v(SIZE_MAX, 0, false);
  StateAccess::object(index, v, fc, nullptr);
  return v.count();
}

void fill_object(std::size_t index, FlightComputer& fc) noexcept {
  FillVisitor v(fc);
  StateAccess::object(index, v, fc, nullptr);
}

bool flip_object(std::size_t index, FlightComputer& fc, std::size_t word, unsigned bit) noexcept {
  FlipVisitor v(word, bit, false);
  StateAccess::object(index, v, fc, nullptr);
  return v.done();
}

bool state_finite(const FlightComputer& fc) noexcept {
  FiniteVisitor v;
  for (std::size_t i = 0; i < kStateObjects.size(); ++i) {
    StateAccess::object(i, v, fc, nullptr);
  }
  return v.ok();
}

std::size_t region_words(FlightComputer& fc, msgs::InjectRegion region) noexcept {
  FlipVisitor v(SIZE_MAX, 0, true);
  StateAccess::region(region, v, fc);
  return v.count();
}

bool flip_region(FlightComputer& fc, msgs::InjectRegion region, std::uint32_t word,
                 std::uint8_t bit) noexcept {
  FlipVisitor v(word, bit, true);
  StateAccess::region(region, v, fc);
  return v.done();
}

std::optional<std::size_t> region_word(FlightComputer& fc, msgs::InjectRegion region,
                                       std::string_view field) noexcept {
  const double* target = StateAccess::named_field(region, field, fc);
  if (target == nullptr) {
    return std::nullopt;
  }
  WordOfVisitor v(target);
  StateAccess::region(region, v, fc);
  return v.found();
}

// ---------------------------------------------------------------- ReplicaLink

msgs::PacketMeta ReplicaLink::meta(std::uint16_t& counter, std::uint64_t tick,
                                   std::uint64_t met_us) noexcept {
  msgs::PacketMeta m{};
  m.seq_count = counter;
  m.tick = tick;
  m.met_us = met_us;
  counter = static_cast<std::uint16_t>((counter + 1U) & msgs::kSeqCountMask);
  return m;
}

bool ReplicaLink::handle(Link link, std::span<const std::uint8_t> datagram, Transport& transport,
                         std::uint64_t tick, std::uint64_t met_us) noexcept {
  const std::optional<std::uint16_t> apid = msgs::peek_apid(datagram);
  if (!apid.has_value()) {
    return false;
  }
  if (link == Link::kTest) {
    if (*apid == msgs::ReplicaInjectFault::kApid) {
      on_inject(datagram);
    }
    return true;  // Nothing else is accepted on the test port.
  }
  if (*apid == msgs::CommandStamp::kApid) {
    on_stamp(datagram, transport, tick, met_us);
    return true;
  }
  if (*apid == msgs::ReplicaControl::kApid) {
    on_control(datagram, transport, tick, met_us);
    return true;
  }
  return false;
}

void ReplicaLink::on_stamp(std::span<const std::uint8_t> datagram, Transport& transport,
                           std::uint64_t tick, std::uint64_t met_us) noexcept {
  msgs::CommandStamp s{};
  msgs::PacketMeta m{};
  if (msgs::decode(datagram, s, m) != msgs::DecodeError::kOk) {
    return;  // The voter repeats it.
  }
  const bool known =
      s.stamp_seq <= state_.last_stamp_seq ||
      std::ranges::any_of(stamps_,
                          [&](const Stamp& h) { return h.used && h.msg.stamp_seq == s.stamp_seq; });
  if (!known) {
    auto* free = std::ranges::find_if(stamps_, [](const Stamp& h) { return !h.used; });
    if (free == stamps_.end()) {
      return;  // No ack: the voter holds and repeats it.
    }
    free->used = true;
    free->msg = s;
  }
  msgs::CommandStampAck ack{};
  ack.channel = static_cast<msgs::ChannelId>(channel_);
  ack.stamp_seq = s.stamp_seq;
  msgs::CommandStampAck::Buffer buf{};
  msgs::encode_into(ack, meta(seq_stamp_ack_, tick, met_us), buf);
  transport.send_to_sim(buf);
}

void ReplicaLink::on_control(std::span<const std::uint8_t> datagram, Transport& transport,
                             std::uint64_t tick, std::uint64_t met_us) noexcept {
  msgs::ReplicaControl c{};
  msgs::PacketMeta m{};
  if (msgs::decode(datagram, c, m) != msgs::DecodeError::kOk ||
      static_cast<std::uint8_t>(c.channel) != channel_) {
    return;
  }
  const bool known =
      c.control_seq <= state_.last_control_seq ||
      std::ranges::any_of(controls_, [&](const Control& h) {
        return h.used && h.msg.control_seq == c.control_seq;
      });
  if (!known) {
    auto* free = std::ranges::find_if(controls_, [](const Control& h) { return !h.used; });
    if (free == controls_.end()) {
      return;
    }
    free->used = true;
    free->msg = c;
  }
  msgs::ReplicaControlAck ack{};
  ack.channel = static_cast<msgs::ChannelId>(channel_);
  ack.control_seq = c.control_seq;
  msgs::ReplicaControlAck::Buffer buf{};
  msgs::encode_into(ack, meta(seq_control_ack_, tick, met_us), buf);
  transport.send_to_sim(buf);
}

void ReplicaLink::on_inject(std::span<const std::uint8_t> datagram) noexcept {
  msgs::ReplicaInjectFault f{};
  msgs::PacketMeta m{};
  if (msgs::decode(datagram, f, m) != msgs::DecodeError::kOk || f.inject_seq <= last_inject_seq_) {
    return;
  }
  auto* free = std::ranges::find_if(injects_, [](const Inject& h) { return !h.used; });
  if (free == injects_.end()) {
    return;
  }
  last_inject_seq_ = f.inject_seq;
  free->used = true;
  free->msg = f;
}

ReplicaLink::Action ReplicaLink::begin_cycle(std::uint64_t tick, FlightComputer& fc,
                                             bool realtime) noexcept {
  using Decision = guidance::DivertGuidance::HandoffDecision;
  due_count_ = 0;
  // Real time, a handoff with no stamp is late: the voter stamps every handoff it votes.
  Decision decision = realtime ? Decision::kLate : Decision::kHost;
  // Stamps in sequence order.
  for (;;) {
    Stamp* next = nullptr;
    for (Stamp& s : stamps_) {
      if (s.used && s.msg.apply_tick <= tick &&
          (next == nullptr || s.msg.stamp_seq < next->msg.stamp_seq)) {
        next = &s;
      }
    }
    if (next == nullptr) {
      break;
    }
    const msgs::CommandStamp& s = next->msg;
    state_.last_stamp_seq = std::max(state_.last_stamp_seq, s.stamp_seq);
    switch (s.kind) {
      case msgs::StampKind::kCommand:
        if (due_count_ < due_.size()) {
          const std::size_t n = std::min<std::size_t>(s.command_length, kMaxCommandBytes);
          std::copy_n(s.command_bytes.begin(), n, due_.at(due_count_).begin());
          due_length_.at(due_count_) = n;
          ++due_count_;
        }
        break;
      case msgs::StampKind::kPlanTake:
        if (s.plan_due_tick == tick) {
          decision = Decision::kTake;
        }
        break;
      case msgs::StampKind::kPlanLate:
        if (s.plan_due_tick == tick) {
          decision = Decision::kLate;
        }
        break;
    }
    next->used = false;
  }
  fc.set_wait_for_plans(!realtime);
  fc.set_handoff_decision(decision);

  for (Control& c : controls_) {
    if (!c.used || c.msg.isolated_apply_tick > tick) {
      continue;
    }
    state_.last_control_seq = std::max(state_.last_control_seq, c.msg.control_seq);
    const auto mask = static_cast<std::uint8_t>(c.msg.isolated_mask | state_.isolated_mask);
    if (mask != state_.isolated_mask) {
      state_.isolated_mask = mask;
      fc.channel_isolated(mask);
    }
    c.used = false;
  }

  Action action = Action::kNone;
  for (Inject& i : injects_) {
    if (!i.used || i.msg.apply_tick != tick) {
      continue;
    }
    i.used = false;
    switch (i.msg.kind) {
      case msgs::InjectKind::kCrash: action = Action::kCrash; break;
      case msgs::InjectKind::kHang: action = Action::kHang; break;
      case msgs::InjectKind::kBitFlip:
        static_cast<void>(flip_region(fc, i.msg.region, i.msg.word_index, i.msg.bit));
        break;
      case msgs::InjectKind::kNone: break;
    }
  }
  return action;
}

std::span<const std::uint8_t> ReplicaLink::due_command(std::size_t i) const noexcept {
  if (i >= due_count_) {
    return {};
  }
  return std::span<const std::uint8_t>(due_.at(i)).first(due_length_.at(i));
}

bool ReplicaLink::end_cycle(const msgs::ActuatorCommand& command, const FlightComputer& fc,
                            const msgs::PacketMeta& meta_in, std::uint32_t divider,
                            std::uint32_t exec_time_us, std::uint32_t planner_wait_us,
                            std::uint32_t overruns,
                            const std::array<std::uint16_t, 7>& seq_counts) noexcept {
  const bool command_finite =
      std::isfinite(command.throttle) &&
      std::ranges::all_of(command.gimbal_angle_cmd_rad, [](double a) { return std::isfinite(a); });
  if (!command_finite || !state_finite(fc)) {
    return false;
  }
  state_.seq_counts = seq_counts;
  last_digest_ = state_digest(fc, state_);
  msgs::ReplicaStatus st{};
  st.channel = static_cast<msgs::ChannelId>(channel_);
  st.state_digest = last_digest_;
  st.last_stamp_seq = state_.last_stamp_seq;
  st.last_control_seq = state_.last_control_seq;
  st.role = msgs::ReplicaRole::kLive;
  const std::int64_t due = fc.land_at().divert().plan_due_cycle();
  st.plan_due_tick = due < 0 ? 0U : static_cast<std::uint64_t>(due) * divider;
  st.plan_ready = fc.land_at().divert().plan_ready();
  st.planner_wait_us = planner_wait_us;
  st.exec_time_us = exec_time_us;
  st.overruns = overruns;
  msgs::encode_into(st, meta(seq_status_, meta_in.tick, meta_in.met_us), status_);
  return true;
}

}  // namespace hoverslam
