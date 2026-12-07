// Proof of the real-time rule "no heap allocation inside the GNC cycle after init".
//
// This test binary replaces the global operator new/delete with counting versions. After
// init (configs, sequence file, executive, transport), it flies 10,000 lockstep cycles
// through the complete executive path (decode SensorFrame, commands from the sequence file
// and the uplink, estimator, FDIR, modes, guidance, control, encode ActuatorCommand,
// TelemetryState and TelemetryEvents) against the test plant, and asserts that not a single
// allocation happened. Built as its own executable so the hook does not affect other tests.

#include <atomic>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <new>
#include <vector>

#include <gtest/gtest.h>

#include "hoverslam/config.hpp"
#include "hoverslam/estimator.hpp"
#include "hoverslam/executive.hpp"
#include "hoverslam/flight_computer.hpp"
#include "hoverslam/msgs/messages.hpp"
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
  CascadedEstimator estimator(vehicle, config.estimator);
  auto fc = std::make_unique<FlightComputer>(vehicle, config, estimator, sequence);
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

}  // namespace
}  // namespace hoverslam
