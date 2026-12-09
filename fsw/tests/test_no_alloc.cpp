// Proof of the real-time rule "no heap allocation inside the GNC cycle after init".
//
// This test binary replaces the global operator new/delete with counting versions. After
// init (configs, sequence file, executive, transport), it flies 10,000 lockstep cycles
// through the complete executive path (decode SensorFrame, commands from the sequence file
// and the uplink, estimator, FDIR, modes, guidance, control, encode ActuatorCommand,
// TelemetryState and TelemetryEvents) against the test plant, and asserts that not a single
// allocation happened. A second run drives the off-nominal paths (sensor faults, degraded
// descent, command errors, abort, hard impact, shutdown). A third run covers powered-descent
// guidance: the first plan with its time-of-flight search, re-plans, the tracker, and
// infeasible and invalid requests. Built as its own executable so the hook does not affect
// other tests. Without a heap, the navigation filter's 19 x 19 temporaries live on the stack: a
// last test measures the stack a LAND_AT flight's cycles and the filter steps use.

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <memory>
#include <new>
#include <optional>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <pthread.h>

#include "hoverslam/config.hpp"
#include "hoverslam/estimator.hpp"
#include "hoverslam/executive.hpp"
#include "hoverslam/flight_computer.hpp"
#include "hoverslam/guidance/divert.hpp"
#include "hoverslam/guidance/pdg.hpp"
#include "hoverslam/guidance/pdg_planner.hpp"
#include "hoverslam/guidance/tracker.hpp"
#include "hoverslam/linalg.hpp"
#include "hoverslam/msgs/messages.hpp"
#include "hoverslam/nav/management.hpp"
#include "hoverslam/nav/nav_filter.hpp"
#include "support/fakes.hpp"
#include "support/plant.hpp"
#include "support/repo_config.hpp"

namespace {

std::atomic<bool> g_counting{false};
std::atomic<std::size_t> g_allocations{0};

void* counted_alloc(std::size_t size, std::size_t align) {
  if (g_counting.load(std::memory_order_relaxed)) {
    g_allocations.fetch_add(1, std::memory_order_relaxed);
  }
  if (size == 0) {
    size = 1;
  }
  void* p = align > alignof(std::max_align_t)
                ? std::aligned_alloc(align, (size + align - 1) / align * align)
                : std::malloc(size);
  if (p == nullptr) {
    throw std::bad_alloc();
  }
  return p;
}

}  // namespace

// Replacement global allocation functions ([replacement.functions]).
void* operator new(std::size_t size) {
  return counted_alloc(size, 0);
}
void* operator new[](std::size_t size) {
  return counted_alloc(size, 0);
}
void* operator new(std::size_t size, std::align_val_t a) {
  return counted_alloc(size, static_cast<std::size_t>(a));
}
void* operator new[](std::size_t size, std::align_val_t a) {
  return counted_alloc(size, static_cast<std::size_t>(a));
}
void* operator new(std::size_t size, const std::nothrow_t&) noexcept {
  try {
    return counted_alloc(size, 0);
  } catch (...) {
    return nullptr;
  }
}
void* operator new[](std::size_t size, const std::nothrow_t&) noexcept {
  try {
    return counted_alloc(size, 0);
  } catch (...) {
    return nullptr;
  }
}
void operator delete(void* p) noexcept {
  std::free(p);
}
void operator delete[](void* p) noexcept {
  std::free(p);
}
void operator delete(void* p, std::size_t) noexcept {
  std::free(p);
}
void operator delete[](void* p, std::size_t) noexcept {
  std::free(p);
}
void operator delete(void* p, std::align_val_t) noexcept {
  std::free(p);
}
void operator delete[](void* p, std::align_val_t) noexcept {
  std::free(p);
}
void operator delete(void* p, std::size_t, std::align_val_t) noexcept {
  std::free(p);
}
void operator delete[](void* p, std::size_t, std::align_val_t) noexcept {
  std::free(p);
}

namespace hoverslam {
namespace {

using testing::FakeClock;
using testing::FakeTransport;

TEST(NoAllocation, HookCountsAllocations) {
  g_allocations = 0;
  g_counting = true;
  auto p = std::make_unique<int>(3);
  std::vector<int> v(10);
  volatile int sink = *p + v[3];  // keep the optimizer from eliding the allocations
  (void)sink;
  g_counting = false;
  EXPECT_GE(g_allocations.load(), 1U);
}

TEST(NoAllocation, TenThousandLockstepCyclesAllocateNothing) {
  // --- init (allocation allowed) ---
  const VehicleConfig vehicle = testing::repo_vehicle();
  const FswConfig config = testing::repo_fsw_config();
  const std::vector<SequenceEntry> sequence = testing::hover_demo_sequence();
  auto fc = std::make_unique<FlightComputer>(vehicle, config, testing::repo_nav_params(vehicle),
                                             sequence, testing::repo_site());
  auto clock = std::make_unique<FakeClock>();
  auto transport = std::make_unique<FakeTransport>(*clock);
  auto exec = std::make_unique<Executive>(*fc, *transport, *clock, config.executive);
  testing::PlantOptions options;
  options.noise = true;
  auto plant = std::make_unique<testing::Plant>(vehicle, options);
  transport->inject_msg(Link::kLockstep, testing::good_hello(), msgs::PacketMeta{});
  ASSERT_FALSE(exec->poll_once().has_value());

  msgs::Command noop{};
  noop.opcode = msgs::CommandOpcode::kNoop;
  constexpr int kCycles = 10'000;
  int engine_on_cycles = 0;
  int lost = 0;

  // --- the real-time part: count every allocation ---
  g_allocations = 0;
  g_counting = true;
  for (int i = 0; i < kCycles; ++i) {
    if (i % 100 == 50) {
      noop.cmd_seq += 1;  // exercise the uplink path (and acks) once a second
      transport->inject_msg(Link::kUplink, noop, msgs::PacketMeta{});
      (void)exec->poll_once();
    }
    transport->inject_msg(Link::kLockstep, plant->sense(), plant->meta());
    (void)exec->poll_once();
    const std::optional<msgs::ActuatorCommand> cmd = transport->last<msgs::ActuatorCommand>();
    if (!cmd.has_value()) {
      ++lost;
      continue;
    }
    engine_on_cycles += cmd->engine_on ? 1 : 0;
    plant->advance(*cmd);
  }
  g_counting = false;
  const std::size_t allocations = g_allocations.load();

  std::printf(
      "[no-alloc] %d cycles, %zu allocations, %d engine-on cycles, landed=%d, "
      "telemetry %llu, events %llu\n",
      kCycles, allocations, engine_on_cycles, plant->touched_down() ? 1 : 0,
      static_cast<unsigned long long>(exec->counters().telemetry_sent),
      static_cast<unsigned long long>(exec->counters().events_sent));
  EXPECT_EQ(allocations, 0U);
  EXPECT_EQ(lost, 0);
  EXPECT_EQ(exec->stats().count(), static_cast<std::uint64_t>(kCycles));
  // The run covered a whole flight, so every mode's code path was exercised.
  EXPECT_GT(engine_on_cycles, 2000);
  EXPECT_TRUE(plant->touched_down());
  EXPECT_EQ(fc->mode(), msgs::FlightMode::kIdle);
  EXPECT_GE(exec->counters().events_sent, 100U);  // mode changes, acks, info
}

// The LAND_AT flight path: the divert-demo sequence (LAND_AT from the hover), the first plan,
// re-plans, the tracker, TERMINAL_DESCENT, the GuidancePlan downlink, and an UNKNOWN_OPCODE
// nack on the uplink.
TEST(NoAllocation, LandAtFlightAllocatesNothing) {
  // --- init (allocation allowed) ---
  const VehicleConfig vehicle = testing::repo_vehicle();
  const FswConfig config = testing::repo_fsw_config();
  const std::vector<SequenceEntry> sequence = testing::sequence("divert_demo.toml");
  auto fc = std::make_unique<FlightComputer>(vehicle, config, testing::repo_nav_params(vehicle),
                                             sequence, testing::repo_site());
  auto clock = std::make_unique<FakeClock>();
  auto transport = std::make_unique<FakeTransport>(*clock);
  auto exec = std::make_unique<Executive>(*fc, *transport, *clock, config.executive);
  testing::PlantOptions options;
  options.noise = true;
  options.seed = 9;
  options.wind_mps = Vec3{2.0, -1.0, 0.0};
  auto plant = std::make_unique<testing::Plant>(vehicle, options);
  transport->inject_msg(Link::kLockstep, testing::good_hello(), msgs::PacketMeta{});
  ASSERT_FALSE(exec->poll_once().has_value());
  msgs::Command noop{};
  noop.cmd_seq = 1;
  noop.opcode = msgs::CommandOpcode::kNoop;
  msgs::Command::Buffer unknown = msgs::encode(noop, msgs::PacketMeta{});
  unknown[msgs::kHeaderSize + 4] = 0x7F;
  msgs::wire::write_crc(unknown);

  constexpr int kCycles = 5'000;
  bool saw_terminal = false;
  int lost = 0;

  // --- the real-time part: count every allocation ---
  g_allocations = 0;
  g_counting = true;
  for (int i = 0; i < kCycles; ++i) {
    if (i == 2'000) {
      transport->inject(Link::kUplink, unknown);
      (void)exec->poll_once();
    }
    transport->inject_msg(Link::kLockstep, plant->sense(), plant->meta());
    (void)exec->poll_once();
    const std::optional<msgs::ActuatorCommand> cmd = transport->last<msgs::ActuatorCommand>();
    if (!cmd.has_value()) {
      ++lost;
      continue;
    }
    saw_terminal = saw_terminal || fc->mode() == msgs::FlightMode::kTerminalDescent;
    plant->advance(*cmd);
  }
  g_counting = false;
  const std::size_t allocations = g_allocations.load();
  std::printf("[no-alloc LAND_AT] %d cycles, %zu allocations, plans sent %llu, landed=%d\n",
              kCycles, allocations, static_cast<unsigned long long>(exec->counters().plans_sent),
              plant->touched_down() ? 1 : 0);
  EXPECT_EQ(allocations, 0U);
  EXPECT_EQ(lost, 0);
  EXPECT_TRUE(saw_terminal);
  EXPECT_TRUE(plant->touched_down());
  EXPECT_EQ(fc->target_pad_id(), 2);
  EXPECT_GE(exec->counters().plans_sent, 10U);
  EXPECT_EQ(exec->counters().unknown_opcodes, 1U);
  EXPECT_LT(std::hypot(plant->position().x - 40.0, plant->position().y - 30.0), 1.0);
}

/// Event and command bookkeeping for the off-nominal run, without allocating.
struct EventTally {
  std::array<int, 6> by_kind{};      // EventKind 0..5
  std::array<int, 16> info_codes{};  // indexed by msgs::InfoCode
  std::array<int, 8> nack_reasons{};
};

void tally_events(const FakeTransport& t, std::size_t from, EventTally& tally) {
  for (std::size_t i = from; i < t.sent(); ++i) {
    const auto& p = t.packet(i);
    if (p.apid() != msgs::TelemetryEvent::kApid) {
      continue;
    }
    msgs::TelemetryEvent e{};
    msgs::PacketMeta meta{};
    if (msgs::decode(p.view(), e, meta) != msgs::DecodeError::kOk) {
      continue;
    }
    element(tally.by_kind, static_cast<std::size_t>(e.kind) % tally.by_kind.size()) += 1;
    if (e.kind == msgs::EventKind::kInfo) {
      element(tally.info_codes, static_cast<std::size_t>(e.code) % tally.info_codes.size()) += 1;
    }
    if (e.kind == msgs::EventKind::kCmdNack) {
      element(tally.nack_reasons, static_cast<std::size_t>(e.nack_reason) % 8U) += 1;
    }
  }
}

// Review request: the off-nominal paths must be allocation-free too. One counted run drives
// short IMU dropouts, a permanent IMU loss in hover (IMU_INVALID, degraded descent), uplink
// errors (duplicate, stale, invalid in mode, QUEUE_FULL), duplicate and stale SensorFrames, an
// operator ABORT on a second flight with a receiver jump and an altimeter offset in its
// descent (NAV_INVALID, the gated backup, NAV_RESET), an engine failure and hard impact on a
// third, and a SimShutdown with its acknowledgement.
TEST(NoAllocation, OffNominalPathsAllocateNothing) {
  // --- init (allocation allowed) ---
  const VehicleConfig vehicle = testing::repo_vehicle();
  const FswConfig config = testing::repo_fsw_config();
  const std::vector<SequenceEntry> sequence = testing::hover_demo_sequence();
  auto fc = std::make_unique<FlightComputer>(vehicle, config, testing::repo_nav_params(vehicle),
                                             sequence, testing::repo_site());
  auto clock = std::make_unique<FakeClock>();
  auto transport = std::make_unique<FakeTransport>(*clock);
  auto exec = std::make_unique<Executive>(*fc, *transport, *clock, config.executive);
  testing::PlantOptions options;
  options.noise = true;
  options.seed = 4;
  auto plant = std::make_unique<testing::Plant>(vehicle, options);
  transport->inject_msg(Link::kLockstep, testing::good_hello(), msgs::PacketMeta{});
  ASSERT_FALSE(exec->poll_once().has_value());

  constexpr int kCycles = 10'000;
  EventTally tally;
  int lost = 0;
  bool saw_abort = false;
  bool saw_landed_after_abort = false;
  auto uplink = [&](std::uint32_t seq, msgs::CommandOpcode op) {
    msgs::Command c{};
    c.cmd_seq = seq;
    c.opcode = op;
    if (op == msgs::CommandOpcode::kLaunch) {
      c.target_altitude_m = 10.0F;
      c.hover_duration_s = 3.0F;
    }
    transport->inject_msg(Link::kUplink, c, msgs::PacketMeta{});
    (void)exec->poll_once();
  };

  // --- the real-time part: count every allocation ---
  g_allocations = 0;
  g_counting = true;
  for (int i = 0; i < kCycles; ++i) {
    const std::size_t sent_before = transport->sent();
    // Flight 1 (sequence file): short dropouts on the way up, then the IMU dies in hover.
    if (i >= 300 && i < 1200) {
      plant->set_imu_valid(i % 200 >= 5);
    }
    if (i == 1500) {
      plant->set_imu_valid(false);
    }
    if (i == 3000) {
      plant->set_imu_valid(true);
    }
    // Uplink errors during the ascent of flight 1.
    switch (i) {
      case 400:
        uplink(1, msgs::CommandOpcode::kNoop);
        break;
      case 401:
        uplink(1, msgs::CommandOpcode::kNoop);  // duplicate: re-acked
        break;
      case 402:
        uplink(2, msgs::CommandOpcode::kDisarm);  // INVALID_IN_MODE
        break;
      case 403:
        uplink(1, msgs::CommandOpcode::kNoop);  // STALE_SEQUENCE
        break;
      case 404:
        for (std::uint32_t s = 3; s < 12; ++s) {
          uplink(s, msgs::CommandOpcode::kNoop);  // the ninth is QUEUE_FULL
        }
        break;
      // Flight 2: ARM, LAUNCH, operator ABORT on the way up; in the descent the receiver jumps
      // and the altimeter reads 8 m long (NAV_INVALID, the gated backup, NAV_RESET).
      case 3600:
        uplink(20, msgs::CommandOpcode::kArm);
        break;
      case 3700:
        uplink(21, msgs::CommandOpcode::kLaunch);
        break;
      case 4300:
        uplink(22, msgs::CommandOpcode::kAbort);
        break;
      // Flight 3: the engine fails in the climb; the vehicle falls (hard impact).
      case 6000:
        uplink(23, msgs::CommandOpcode::kArm);
        break;
      case 6100:
        uplink(24, msgs::CommandOpcode::kLaunch);
        break;
      default:
        break;
    }
    if (i == 4400) {
      plant->set_gnss_offset(Vec3{15.0, 0.0, 8.0});
      plant->set_altimeter_offset(8.0);
    }
    if (i == 5200) {  // on the pad: the filter recovers before flight 3
      plant->set_gnss_offset(Vec3{});
      plant->set_altimeter_offset(0.0);
    }
    if (i == 6700) {
      plant->set_engine_failed(true);
    }

    const msgs::SensorFrame frame = plant->sense();
    const msgs::PacketMeta meta = plant->meta();
    if (i == 600) {
      msgs::PacketMeta old = meta;
      old.tick -= 20;  // stale: dropped
      transport->inject_msg(Link::kLockstep, frame, old);
      (void)exec->poll_once();
    }
    transport->inject_msg(Link::kLockstep, frame, meta);
    (void)exec->poll_once();
    if (i == 500) {
      transport->inject_msg(Link::kLockstep, frame, meta);  // duplicate: cached answer
      (void)exec->poll_once();
    }
    const std::optional<msgs::ActuatorCommand> cmd = transport->last<msgs::ActuatorCommand>();
    tally_events(*transport, sent_before, tally);
    if (!cmd.has_value()) {
      ++lost;
      continue;
    }
    saw_abort = saw_abort || fc->mode() == msgs::FlightMode::kAbort;
    saw_landed_after_abort =
        saw_landed_after_abort || (i > 4300 && fc->mode() == msgs::FlightMode::kLanded);
    plant->advance(*cmd);
  }
  msgs::SimShutdown shutdown{};
  shutdown.reason = msgs::ShutdownReason::kComplete;
  shutdown.final_tick = plant->tick();
  transport->inject_msg(Link::kLockstep, shutdown, msgs::PacketMeta{});
  (void)exec->poll_once();
  g_counting = false;
  const std::size_t allocations = g_allocations.load();

  const auto kind = [&](msgs::EventKind k) {
    return element(tally.by_kind, static_cast<std::size_t>(k));
  };
  const auto info = [&](msgs::InfoCode c) {
    return element(tally.info_codes, static_cast<std::size_t>(c));
  };
  const auto nack = [&](msgs::NackReason r) {
    return element(tally.nack_reasons, static_cast<std::size_t>(r));
  };
  std::printf(
      "[no-alloc off-nominal] %d cycles, %zu allocations, faults raised %d cleared %d, nacks %d, "
      "imu degraded %d, hard impact %d, duplicate frames %llu, stale %llu\n",
      kCycles, allocations, kind(msgs::EventKind::kFaultRaised),
      kind(msgs::EventKind::kFaultCleared), kind(msgs::EventKind::kCmdNack),
      info(msgs::InfoCode::kImuDegraded), info(msgs::InfoCode::kHardImpact),
      static_cast<unsigned long long>(exec->counters().duplicate_frames),
      static_cast<unsigned long long>(exec->counters().stale_frames));
  EXPECT_EQ(allocations, 0U);
  EXPECT_EQ(lost, 0);
  // Every off-nominal path really ran.
  EXPECT_GE(kind(msgs::EventKind::kFaultRaised), 2);  // IMU_INVALID, ENGINE_PRESSURE
  EXPECT_GE(kind(msgs::EventKind::kFaultCleared), 1);
  EXPECT_EQ(nack(msgs::NackReason::kInvalidInMode), 1);
  EXPECT_EQ(nack(msgs::NackReason::kStaleSequence), 1);
  EXPECT_EQ(nack(msgs::NackReason::kQueueFull), 1);
  EXPECT_EQ(info(msgs::InfoCode::kImuDegraded), 1);
  EXPECT_EQ(info(msgs::InfoCode::kHardImpact), 1);
  EXPECT_GE(info(msgs::InfoCode::kNavReset), 2);  // flight 1 (IMU back) and flight 2
  EXPECT_GT(fc->estimator().backup_gates().gnss_rejected, 0U);
  EXPECT_GT(fc->estimator().backup_gates().altimeter_rejected, 0U);
  EXPECT_GE(info(msgs::InfoCode::kTouchdown), 2);  // flight 1 (degraded) and flight 2 (abort)
  EXPECT_TRUE(saw_abort);
  EXPECT_TRUE(saw_landed_after_abort);
  EXPECT_EQ(exec->counters().duplicate_frames, 1U);
  EXPECT_EQ(exec->counters().stale_frames, 1U);
  EXPECT_EQ(fc->mode(), msgs::FlightMode::kAbort);  // after the hard impact: never LANDED
  EXPECT_EQ(exec->phase(), Executive::Phase::kLinger);
  EXPECT_TRUE(transport->last<msgs::FswShutdownAck>().has_value());
}

TEST(NoAllocation, GuidancePlanningReplanningAndTrackingAllocateNothing) {
  using guidance::DivertConfig;
  using guidance::DivertGuidance;
  using guidance::DivertPhase;
  const VehicleConfig v = testing::repo_vehicle();
  DivertConfig cfg;
  cfg.limits.g0_mps2 = v.g0_mps2;
  cfg.limits.isp_s = v.isp_s;
  cfg.limits.thrust_min_n = 0.45 * v.max_thrust_n;
  cfg.limits.thrust_max_n = 0.85 * v.max_thrust_n;
  cfg.limits.min_final_mass_kg = v.dry_mass_kg + v.propellant_reserve_kg;
  auto divert = std::make_unique<DivertGuidance>(cfg);
  auto planner = std::make_unique<guidance::PdgPlanner>(cfg.limits, cfg.weights, cfg.search);
  guidance::PlanTracker tracker(guidance::TrackerConfig{}, v.g0_mps2, v.max_thrust_n,
                                v.throttle_min, v.throttle_max);
  const Vec3 start{0.0, 0.0, 23.0};
  const Vec3 gate{40.0, 10.0, 11.0};
  double mass = v.dry_mass_kg + v.propellant_reserve_kg + 120.0;

  g_allocations = 0;
  g_counting = true;
  divert->begin(start, mass, gate, Vec3{}, 0.0);
  // The vehicle follows the reference exactly (perfect tracking, slightly off in velocity so
  // that the re-plans have something to correct).
  Vec3 pos = start;
  Vec3 vel{};
  double t = 0.0;
  int cycles = 0;
  double throttle_sum = 0.0;
  for (; cycles < 3000 && divert->phase() != DivertPhase::kArrived; ++cycles) {
    const guidance::DivertStatus st = divert->update(t, pos, vel, mass);
    const guidance::TrackerOutput out =
        tracker.update(st.reference, pos, vel, mass, Vec3{0.0, 0.0, 1.0}, true, 0.01);
    throttle_sum += out.throttle;
    pos = st.reference.position_m;
    vel = st.reference.velocity_mps * 1.01;
    mass = std::min(mass, st.reference.mass_kg);
    t += 0.01;
  }
  // Infeasible (too far) and invalid requests, run to completion.
  guidance::PdgInput far;
  far.position_m = Vec3{0.0, 0.0, 23.0};
  far.mass_kg = mass;
  far.target_position_m = Vec3{900.0, 0.0, 11.0};
  planner->request(far, 0.0);
  while (!planner->step(4)) {
  }
  const bool far_feasible = planner->plan().feasible;
  guidance::PdgInput bad = far;
  bad.velocity_mps.x = std::numeric_limits<double>::quiet_NaN();
  planner->request(bad, 0.0);
  while (!planner->step(4)) {
  }
  const std::uint8_t bad_reasons = planner->plan().reasons;
  g_counting = false;
  const std::size_t allocations = g_allocations.load();

  std::printf("[no-alloc guidance] %d cycles, %zu allocations, re-plans %d (%d rejected)\n", cycles,
              allocations, divert->replans(), divert->replans_rejected());
  EXPECT_EQ(allocations, 0U);
  EXPECT_EQ(divert->phase(), DivertPhase::kArrived);
  EXPECT_GE(divert->replans(), 1);
  EXPECT_GT(throttle_sum, 0.0);
  EXPECT_FALSE(far_feasible);
  EXPECT_NE(bad_reasons & guidance::kPdgInvalidInput, 0);
}

TEST(NoAllocation, ThePlannerThreadAllocatesNothingAfterInit) {
  // The thread and its stack are created at init (start_planner_thread); after that neither
  // the loop's handoffs nor the planner thread's solves allocate (the hook counts every thread).
  using guidance::DivertConfig;
  using guidance::DivertGuidance;
  using guidance::DivertPhase;
  const VehicleConfig v = testing::repo_vehicle();
  DivertConfig cfg;
  cfg.limits.g0_mps2 = v.g0_mps2;
  cfg.limits.isp_s = v.isp_s;
  cfg.limits.thrust_min_n = 0.45 * v.max_thrust_n;
  cfg.limits.thrust_max_n = 0.85 * v.max_thrust_n;
  cfg.limits.min_final_mass_kg = v.dry_mass_kg + v.propellant_reserve_kg;
  auto divert = std::make_unique<DivertGuidance>(cfg);
  ASSERT_TRUE(divert->start_planner_thread(256U * 1024U, 10));
  const Vec3 start{0.0, 0.0, 23.0};
  double mass = v.dry_mass_kg + v.propellant_reserve_kg + 120.0;

  g_allocations = 0;
  g_counting = true;
  for (int flight = 0; flight < 2; ++flight) {
    // The second flight is cancelled while its first plan is being solved.
    divert->begin(start, mass, Vec3{40.0, 10.0, 11.0}, Vec3{}, 0.0);
    Vec3 pos = start;
    Vec3 vel{};
    double t = 0.0;
    for (int cycles = 0; cycles < 3000 && divert->phase() != DivertPhase::kArrived; ++cycles) {
      if (flight == 1 && cycles == 5) {
        divert->cancel();
        break;
      }
      const guidance::DivertStatus st = divert->update(t, pos, vel, mass);
      pos = st.reference.position_m;
      vel = st.reference.velocity_mps * 1.01;
      mass = std::min(mass, st.reference.mass_kg);
      t += 0.01;
    }
  }
  divert->stop_planner_thread();
  g_counting = false;
  const std::size_t allocations = g_allocations.load();
  const guidance::PlanWorkerStats s = divert->worker().stats();
  std::printf("[no-alloc planner thread] %zu allocations, %d plans, %d abandoned, re-plans %d\n",
              allocations, s.solved, s.abandoned, divert->replans());
  EXPECT_EQ(allocations, 0U);
  EXPECT_GE(s.solved, 3);
}

// --- Stack use ---------------------------------------------------------------------------------

/// The stack one GNC cycle may use. A LAND_AT flight's cycles, and a fault flight's, use about
/// 33 kB in Debug and in release, 31 kB of it the navigation filter's step (docs/fsw/README.md);
/// 64 KiB leaves room for both and catches a large array put on the stack.
constexpr std::size_t kStackBudgetBytes = std::size_t{64} << 10U;

#if defined(__SANITIZE_ADDRESS__)
constexpr bool kAddressSanitizer = true;
#elif defined(__has_feature)
#if __has_feature(address_sanitizer)
constexpr bool kAddressSanitizer = true;
#else
constexpr bool kAddressSanitizer = false;
#endif
#else
constexpr bool kAddressSanitizer = false;
#endif

/// Runs `body` on a thread whose stack, `size` bytes of our own, is painted first, and returns how
/// deep the thread used it: the stack grows down, so the lowest byte that changed marks the
/// deepest use. glibc keeps the thread's descriptor and static TLS at the top of a stack it is
/// given, so the figure includes them and the thread's start-up frames: it bounds the stack `body`
/// needs from above. Returns `size` if the thread could not run.
template <typename F>
std::size_t peak_stack_bytes(F& body, std::size_t size) {
  constexpr unsigned char kPaint = 0xA5;
  constexpr std::size_t kPage = 4096;
  void* const stack = std::aligned_alloc(kPage, size);
  if (stack == nullptr) {
    return size;
  }
  std::memset(stack, kPaint, size);
  pthread_attr_t attr;
  pthread_t thread;
  void* (*const start)(void*) = [](void* arg) -> void* {
    (*static_cast<F*>(arg))();
    return nullptr;
  };
  bool ok = pthread_attr_init(&attr) == 0;
  ok = ok && pthread_attr_setstack(&attr, stack, size) == 0;
  ok = ok && pthread_create(&thread, &attr, start, &body) == 0;
  ok = ok && pthread_join(thread, nullptr) == 0;
  pthread_attr_destroy(&attr);
  const auto* bytes = static_cast<const unsigned char*>(stack);
  std::size_t untouched = 0;
  while (untouched < size && bytes[untouched] == kPaint) {
    ++untouched;
  }
  std::free(stack);
  return ok ? size - untouched : size;
}

// The stack of the GNC cycle, measured on a whole LAND_AT flight (the divert-demo sequence, with
// the first plan, re-plans, the tracker and TERMINAL_DESCENT) and on a fault flight (an ABORT
// switched onto the backup by NAV_INVALID, the filter's resets, the fallback descent), and of
// the navigation filter's steps alone over the LAND_AT flight's frames. ASan's redzones make
// every frame larger than in flight, so the ASan build only flies the flights.
TEST(StackUse, LandAtFlightCyclesAndFilterSteps) {
  const VehicleConfig vehicle = testing::repo_vehicle();
  const FswConfig config = testing::repo_fsw_config();
  const std::vector<SequenceEntry> sequence = testing::sequence("divert_demo.toml");
  const nav::Params nav_params = testing::repo_nav_params(vehicle);
  auto fc = std::make_unique<FlightComputer>(vehicle, config, nav_params, sequence,
                                             testing::repo_site());
  auto clock = std::make_unique<FakeClock>();
  auto transport = std::make_unique<FakeTransport>(*clock);
  auto exec = std::make_unique<Executive>(*fc, *transport, *clock, config.executive);
  testing::PlantOptions options;
  options.noise = true;
  options.seed = 9;
  options.wind_mps = Vec3{2.0, -1.0, 0.0};
  auto plant = std::make_unique<testing::Plant>(vehicle, options);
  transport->inject_msg(Link::kLockstep, testing::good_hello(), msgs::PacketMeta{});
  ASSERT_FALSE(exec->poll_once().has_value());

  constexpr int kCycles = 5'000;
  std::vector<nav::Frame> frames;
  frames.reserve(kCycles);
  int lost = 0;
  bool saw_terminal = false;
  auto flight = [&] {
    for (int i = 0; i < kCycles; ++i) {
      const msgs::SensorFrame frame = plant->sense();
      const msgs::PacketMeta meta = plant->meta();
      frames.push_back(nav::make_frame(frame, meta));
      transport->inject_msg(Link::kLockstep, frame, meta);
      (void)exec->poll_once();
      const std::optional<msgs::ActuatorCommand> cmd = transport->last<msgs::ActuatorCommand>();
      if (!cmd.has_value()) {
        ++lost;
        continue;
      }
      saw_terminal = saw_terminal || fc->mode() == msgs::FlightMode::kTerminalDescent;
      plant->advance(*cmd);
    }
  };
  auto filter = std::make_unique<nav::NavFilter>(nav_params);
  std::uint32_t gnss_updates = 0;
  auto filter_steps = [&] {
    for (const nav::Frame& f : frames) {
      gnss_updates = filter->step(f).counts.at(static_cast<std::size_t>(nav::Counter::kGnssPosAccepted));
    }
  };

  // The fault path: a hover-demo flight the operator aborts 2 s into HOVER, whose receiver then
  // jumps (15, 0, 8) m for good. NAV_INVALID switches the ABORT onto the backup, the filter
  // resets to the receiver, and the fallback descent flies the backup to touchdown.
  const std::vector<SequenceEntry> hover_sequence = testing::hover_demo_sequence();
  auto fault_fc = std::make_unique<FlightComputer>(vehicle, config, nav_params, hover_sequence,
                                                   testing::repo_site());
  auto fault_clock = std::make_unique<FakeClock>();
  auto fault_transport = std::make_unique<FakeTransport>(*fault_clock);
  auto fault_exec =
      std::make_unique<Executive>(*fault_fc, *fault_transport, *fault_clock, config.executive);
  testing::PlantOptions fault_options;
  fault_options.noise = true;
  fault_options.seed = 42;
  auto fault_plant = std::make_unique<testing::Plant>(vehicle, fault_options);
  fault_transport->inject_msg(Link::kLockstep, testing::good_hello(), msgs::PacketMeta{});
  ASSERT_FALSE(fault_exec->poll_once().has_value());
  int fault_lost = 0;
  bool abort_on_filter = false;    // an ABORT cycle flew the filter ...
  bool switched_in_abort = false;  // ... and a later one the backup
  auto fault_flight = [&] {
    double hover_start_s = -1.0;
    double abort_sent_s = -1.0;
    for (int i = 0; i < kCycles; ++i) {
      const double t = fault_plant->time_s();
      if (hover_start_s < 0.0 && fault_fc->mode() == msgs::FlightMode::kHover) {
        hover_start_s = t;
      }
      if (abort_sent_s < 0.0 && hover_start_s >= 0.0 && t - hover_start_s >= 2.0) {
        msgs::Command abort{};
        abort.cmd_seq = 1;
        abort.opcode = msgs::CommandOpcode::kAbort;
        fault_transport->inject_msg(Link::kUplink, abort, msgs::PacketMeta{});
        (void)fault_exec->poll_once();
        abort_sent_s = t;
      }
      if (abort_sent_s >= 0.0 && t - abort_sent_s >= 1.0) {
        fault_plant->set_gnss_offset(Vec3{15.0, 0.0, 8.0});
      }
      fault_transport->inject_msg(Link::kLockstep, fault_plant->sense(), fault_plant->meta());
      (void)fault_exec->poll_once();
      const std::optional<msgs::ActuatorCommand> cmd =
          fault_transport->last<msgs::ActuatorCommand>();
      if (!cmd.has_value()) {
        ++fault_lost;
        continue;
      }
      if (fault_fc->mode() == msgs::FlightMode::kAbort) {
        abort_on_filter = abort_on_filter || !fault_fc->estimator().on_backup();
        switched_in_abort =
            switched_in_abort || (abort_on_filter && fault_fc->estimator().on_backup());
      }
      fault_plant->advance(*cmd);
    }
  };

  constexpr std::size_t kThreadStack = std::size_t{8} << 20U;  // the main thread's default
  const std::size_t cycle_bytes = peak_stack_bytes(flight, kThreadStack);
  EXPECT_EQ(lost, 0);
  EXPECT_TRUE(saw_terminal);
  EXPECT_TRUE(plant->touched_down());
  const std::size_t fault_bytes = peak_stack_bytes(fault_flight, kThreadStack);
  const std::uint32_t resets =
      fault_fc->estimator().record().counts.at(static_cast<std::size_t>(nav::Counter::kNavResets));
  EXPECT_EQ(fault_lost, 0);
  EXPECT_TRUE(switched_in_abort);
  EXPECT_GT(resets, 0U);
  EXPECT_TRUE(fault_plant->touched_down());
  if (kAddressSanitizer) {
    GTEST_SKIP() << "ASan's redzones enlarge every frame: stack use is measured in Debug and release";
  }
  const std::size_t filter_bytes = peak_stack_bytes(filter_steps, kThreadStack);
  std::printf(
      "[stack] LAND_AT flight, %d cycles: %zu bytes; the fault flight (ABORT, NAV_INVALID, "
      "the backup, %u resets): %zu bytes; nav filter steps alone (%zu frames, %u GNSS "
      "positions accepted): %zu bytes; a 19 x 19 covariance is %zu bytes\n",
      kCycles, cycle_bytes, resets, fault_bytes, frames.size(), gnss_updates, filter_bytes,
      sizeof(nav::Covariance));
  RecordProperty("cycle_stack_bytes", std::to_string(cycle_bytes));
  RecordProperty("fault_cycle_stack_bytes", std::to_string(fault_bytes));
  RecordProperty("filter_stack_bytes", std::to_string(filter_bytes));
  EXPECT_GT(gnss_updates, 100U);
  EXPECT_LT(cycle_bytes, kStackBudgetBytes);
  EXPECT_LT(fault_bytes, kStackBudgetBytes);
  EXPECT_LT(filter_bytes, kStackBudgetBytes);
}

// Measurement management on (docs/nav.md section 12), on a LAND_AT flight whose units fail
// one after another: from MET 14 s (in HOVER) unit C is out in every kind (gyro 1e300 rad/s,
// GNSS and altimeter NaN), so it is isolated as implausible; from MET 15 s receiver B reads
// 4 m east and altimeter B 1 m long, so the pair disagrees and the tie-break (with state_at at
// every epoch) isolates B: GNSS and the altimeters fly simplex, the divert-demo LAND_AT at
// MET 16 s goes on to the target. Every cycle counted for allocations, and the cycle's stack
// measured, as for management off.
TEST(StackUse, ManagementOnWithIsolationsAndTheTieBreak) {
  const VehicleConfig vehicle = testing::repo_vehicle();
  const FswConfig config = testing::repo_fsw_config();
  // The divert demo, with LAUNCH waiting for NOMINAL and the GNSS calibration (FDIR-9 refuses
  // it before) and LAND_AT 4 s later than the file's; the faults strike during the divert.
  // Unit C of each kind goes bad, then B's receiver jumps 4 m and B's altimeter 1 m: the
  // tie-break isolates both B units before GNSS_DISAGREE or ALTIMETER_DISAGREE could raise
  // (FDIR-7), and the vehicle lands with no abort.
  std::vector<SequenceEntry> sequence = testing::sequence("divert_demo.toml");
  sequence.at(1).wait_nav_nominal = true;
  sequence.at(2).met_us += 4'000'000;
  nav::Params nav_params = testing::repo_nav_params(vehicle);
  nav_params.management.enabled = true;
  auto fc = std::make_unique<FlightComputer>(vehicle, config, nav_params, sequence,
                                             testing::repo_site());
  auto clock = std::make_unique<FakeClock>();
  auto transport = std::make_unique<FakeTransport>(*clock);
  auto exec = std::make_unique<Executive>(*fc, *transport, *clock, config.executive);
  testing::PlantOptions options;
  options.noise = true;
  options.seed = 9;
  auto plant = std::make_unique<testing::Plant>(vehicle, options);
  transport->inject_msg(Link::kLockstep, testing::good_hello(), msgs::PacketMeta{});
  ASSERT_FALSE(exec->poll_once().has_value());

  constexpr int kCycles = 6'000;
  constexpr double kNan = std::numeric_limits<double>::quiet_NaN();
  int lost = 0;
  bool saw_abort = false;
  bool saw_landed = false;
  auto flight = [&] {
    // Counted on the measuring thread only: its creation is not the GNC cycle's.
    g_allocations = 0;
    g_counting = true;
    for (int i = 0; i < kCycles; ++i) {
      msgs::SensorFrame frame = plant->sense();
      const double t = plant->time_s();
      if (t >= 22.0) {
        frame.imu_angular_rate_radps.at(6) = 1e300;
        frame.gnss_position_m.at(6) = kNan;
        frame.altimeter_range_m.at(2) = kNan;
      }
      if (t >= 23.0) {
        frame.gnss_position_m.at(3) += 4.0;
        frame.altimeter_range_m.at(1) += 1.0;
      }
      transport->inject_msg(Link::kLockstep, frame, plant->meta());
      (void)exec->poll_once();
      const std::optional<msgs::ActuatorCommand> cmd = transport->last<msgs::ActuatorCommand>();
      if (!cmd.has_value()) {
        ++lost;
        continue;
      }
      saw_abort = saw_abort || fc->mode() == msgs::FlightMode::kAbort;
      saw_landed = saw_landed || fc->mode() == msgs::FlightMode::kLanded;
      plant->advance(*cmd);
    }
    g_counting = false;
  };

  constexpr std::size_t kThreadStack = std::size_t{8} << 20U;
  const std::size_t cycle_bytes = peak_stack_bytes(flight, kThreadStack);
  const std::size_t allocations = g_allocations.load();
  const nav::ManagementRecord& m = fc->estimator().management();
  std::printf("[stack, management on] LAND_AT flight with isolations and the tie-break, %d "
              "cycles: %zu allocations, %zu bytes of stack\n",
              kCycles, allocations, cycle_bytes);
  EXPECT_EQ(allocations, 0U);
  EXPECT_EQ(lost, 0);
  EXPECT_FALSE(saw_abort);
  EXPECT_TRUE(saw_landed);
  EXPECT_TRUE(plant->touched_down());
  EXPECT_EQ(m.isolation.at(0).at(2), msgs::IsolationReason::kImplausible);
  EXPECT_EQ(m.isolation.at(1).at(2), msgs::IsolationReason::kImplausible);
  EXPECT_EQ(m.isolation.at(2).at(2), msgs::IsolationReason::kImplausible);
  EXPECT_EQ(m.isolation.at(1).at(1), msgs::IsolationReason::kTieBreak);
  EXPECT_EQ(m.isolation.at(2).at(1), msgs::IsolationReason::kTieBreak);
  EXPECT_EQ(m.set_status.at(1), msgs::SensorSetStatus::kSimplex);
  EXPECT_EQ(m.set_status.at(2), msgs::SensorSetStatus::kSimplex);
  if (kAddressSanitizer) {
    GTEST_SKIP() << "ASan's redzones enlarge every frame: stack use is measured in Debug and release";
  }
  RecordProperty("managed_cycle_stack_bytes", std::to_string(cycle_bytes));
  EXPECT_LT(cycle_bytes, kStackBudgetBytes);
}

}  // namespace
}  // namespace hoverslam
