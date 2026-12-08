// Every flight-mode transition, the full (mode x opcode) command matrix, and the
// MODE_CHANGE event emitted per transition.

#include <array>
#include <optional>
#include <vector>

#include <gtest/gtest.h>

#include "hoverslam/event_queue.hpp"
#include "hoverslam/flight_mode_machine.hpp"
#include "hoverslam/msgs/messages.hpp"

namespace hoverslam {
namespace {

using msgs::CommandOpcode;
using msgs::FlightMode;
using msgs::NackReason;

msgs::Command cmd(CommandOpcode op) {
  msgs::Command c{};
  c.opcode = op;
  if (op == CommandOpcode::kLaunch) {
    c.target_altitude_m = 20.0F;
    c.hover_duration_s = 10.0F;
  }
  if (op == CommandOpcode::kLandAt) {
    c.pad_id = 2;
  }
  return c;
}

class ModeMachineTest : public ::testing::Test {
 protected:
  FlightModeMachine m{ModeTimings{}};
  EventQueue events;
  double t = 0.0;

  /// Pops one event and checks it is MODE_CHANGE from -> to.
  void expect_transition(FlightMode from, FlightMode to) {
    const std::optional<msgs::TelemetryEvent> e = events.pop();
    ASSERT_TRUE(e.has_value()) << "no event for " << msgs::to_string(to);
    EXPECT_EQ(e->kind, msgs::EventKind::kModeChange);
    EXPECT_EQ(e->mode_from, from);
    EXPECT_EQ(e->mode_to, to);
    EXPECT_EQ(m.mode(), to);
  }

  ModeConditions at(double height, double vz = 0.0) const {
    ModeConditions c;
    c.met_s = t;
    c.height_m = height;
    c.vertical_speed_mps = vz;
    return c;
  }

  NackReason exec(CommandOpcode op) { return m.execute(cmd(op), t, events); }

  /// Drives the machine into `target` through legal transitions, discarding events.
  void drive_to(FlightMode target) {
    m.complete_boot(t, events);
    if (target == FlightMode::kIdle) {
      return drain();
    }
    if (target == FlightMode::kLanded) {
      drive_to(FlightMode::kDescent);
      ModeConditions c = at(0.0);
      c.touchdown = true;
      m.update(c, events);
      return drain();
    }
    ASSERT_EQ(exec(CommandOpcode::kArm), NackReason::kNone);
    if (target == FlightMode::kArmed) {
      return drain();
    }
    ASSERT_EQ(exec(CommandOpcode::kLaunch), NackReason::kNone);
    if (target == FlightMode::kAscent) {
      return drain();
    }
    if (target == FlightMode::kAbort) {
      ASSERT_EQ(exec(CommandOpcode::kAbort), NackReason::kNone);
      return drain();
    }
    m.update(at(20.0), events);  // capture
    if (target == FlightMode::kHover) {
      return drain();
    }
    if (target == FlightMode::kDivert || target == FlightMode::kTerminalDescent) {
      ASSERT_EQ(exec(CommandOpcode::kLandAt), NackReason::kNone);
      if (target == FlightMode::kTerminalDescent) {
        ModeConditions c = at(8.0);
        c.at_gate = true;
        m.update(c, events);
      }
      drain();
      ASSERT_EQ(m.mode(), target);
      return;
    }
    t += 10.0;
    m.update(at(20.0), events);  // hover timer
    drain();
    ASSERT_EQ(m.mode(), target);
  }

  void drain() {
    while (events.pop().has_value()) {
    }
  }
};

TEST_F(ModeMachineTest, BootToIdle) {
  EXPECT_EQ(m.mode(), FlightMode::kBoot);
  m.complete_boot(0.0, events);
  expect_transition(FlightMode::kBoot, FlightMode::kIdle);
  m.complete_boot(0.0, events);  // idempotent
  EXPECT_TRUE(events.empty());
}

TEST_F(ModeMachineTest, NominalFlightEmitsOneEventPerTransition) {
  m.complete_boot(t, events);
  expect_transition(FlightMode::kBoot, FlightMode::kIdle);
  EXPECT_EQ(exec(CommandOpcode::kArm), NackReason::kNone);
  expect_transition(FlightMode::kIdle, FlightMode::kArmed);
  EXPECT_EQ(exec(CommandOpcode::kLaunch), NackReason::kNone);
  expect_transition(FlightMode::kArmed, FlightMode::kAscent);
  EXPECT_DOUBLE_EQ(m.target_altitude_m(), 20.0);
  EXPECT_DOUBLE_EQ(m.hover_duration_s(), 10.0);

  // ASCENT -> HOVER needs both altitude and speed captured.
  m.update(at(10.0, 2.5), events);
  m.update(at(19.9, 0.5), events);
  EXPECT_TRUE(events.empty());
  m.update(at(19.8, 0.1), events);
  expect_transition(FlightMode::kAscent, FlightMode::kHover);

  // HOVER -> DESCENT after the hover duration.
  const double hover_start = t;
  t = hover_start + 9.99;
  m.update(at(20.0), events);
  EXPECT_TRUE(events.empty());
  t = hover_start + 10.0;
  m.update(at(20.0), events);
  expect_transition(FlightMode::kHover, FlightMode::kDescent);

  // DESCENT -> LANDED on confirmed touchdown only.
  m.update(at(0.1, -0.5), events);
  EXPECT_TRUE(events.empty());
  ModeConditions td = at(0.0);
  td.touchdown = true;
  m.update(td, events);
  expect_transition(FlightMode::kDescent, FlightMode::kLanded);

  // LANDED -> IDLE (safe) after the settle time.
  const double landed = t;
  t = landed + 4.9;
  m.update(at(0.0), events);
  EXPECT_TRUE(events.empty());
  t = landed + 5.0;
  m.update(at(0.0), events);
  expect_transition(FlightMode::kLanded, FlightMode::kIdle);
  EXPECT_EQ(m.transition_count(), 7U);
}

TEST_F(ModeMachineTest, DisarmReturnsToIdle) {
  drive_to(FlightMode::kArmed);
  EXPECT_EQ(exec(CommandOpcode::kDisarm), NackReason::kNone);
  expect_transition(FlightMode::kArmed, FlightMode::kIdle);
}

TEST_F(ModeMachineTest, AbortCommandFromEachAirborneMode) {
  for (const FlightMode from : {FlightMode::kAscent, FlightMode::kHover, FlightMode::kDescent,
                                FlightMode::kDivert, FlightMode::kTerminalDescent}) {
    m = FlightModeMachine{ModeTimings{}};
    drive_to(from);
    EXPECT_EQ(exec(CommandOpcode::kAbort), NackReason::kNone) << msgs::to_string(from);
    expect_transition(from, FlightMode::kAbort);
  }
}

TEST_F(ModeMachineTest, AbortFaultFromEachAirborneMode) {
  // In DIVERT and TERMINAL_DESCENT too: IMU loss there is no different from HOVER (icd.md 9).
  for (const FlightMode from : {FlightMode::kAscent, FlightMode::kHover, FlightMode::kDescent,
                                FlightMode::kDivert, FlightMode::kTerminalDescent}) {
    m = FlightModeMachine{ModeTimings{}};
    drive_to(from);
    ModeConditions c = at(5.0);
    c.abort_fault = true;
    m.update(c, events);
    expect_transition(from, FlightMode::kAbort);
  }
}

TEST_F(ModeMachineTest, AbortFaultIsIgnoredOnTheGround) {
  for (const FlightMode mode : {FlightMode::kIdle, FlightMode::kArmed, FlightMode::kLanded}) {
    m = FlightModeMachine{ModeTimings{}};
    drive_to(mode);
    ModeConditions c = at(0.0);
    c.abort_fault = true;
    m.update(c, events);
    EXPECT_EQ(m.mode(), mode);
    EXPECT_TRUE(events.empty());
  }
}

TEST_F(ModeMachineTest, AbortEndsInLandedThenIdle) {
  drive_to(FlightMode::kAbort);
  m.update(at(5.0, -2.0), events);
  EXPECT_EQ(m.mode(), FlightMode::kAbort);
  ModeConditions td = at(0.0);
  td.touchdown = true;
  m.update(td, events);
  expect_transition(FlightMode::kAbort, FlightMode::kLanded);
  t += 5.0;
  m.update(at(0.0), events);
  expect_transition(FlightMode::kLanded, FlightMode::kIdle);
}

TEST_F(ModeMachineTest, PropellantLowStartsDescentFromAscentAndHover) {
  for (const FlightMode from : {FlightMode::kAscent, FlightMode::kHover}) {
    m = FlightModeMachine{ModeTimings{}};
    drive_to(from);
    ModeConditions c = at(10.0, 1.0);
    c.propellant_low = true;
    m.update(c, events);
    expect_transition(from, FlightMode::kDescent);
  }
}

TEST_F(ModeMachineTest, LandAtEndsTheClimbOrHoverAndItsTimer) {
  for (const FlightMode from : {FlightMode::kAscent, FlightMode::kHover}) {
    m = FlightModeMachine{ModeTimings{}};
    drive_to(from);
    ASSERT_EQ(exec(CommandOpcode::kLandAt), NackReason::kNone);
    expect_transition(from, FlightMode::kDivert);
    // Neither the hover capture nor the hover timer applies any more.
    t += 100.0;
    m.update(at(20.0), events);
    EXPECT_EQ(m.mode(), FlightMode::kDivert);
    EXPECT_TRUE(events.empty());
  }
}

TEST_F(ModeMachineTest, DivertTransitions) {
  struct Case {
    const char* what;
    void (*set)(ModeConditions&);
    FlightMode to;
  };
  const std::array<Case, 6> cases{{
      {"gate", [](ModeConditions& c) { c.at_gate = true; }, FlightMode::kTerminalDescent},
      {"abandon", [](ModeConditions& c) { c.divert_abandon = true; }, FlightMode::kDescent},
      {"nav degraded", [](ModeConditions& c) { c.nav_degraded = true; }, FlightMode::kDescent},
      {"propellant low", [](ModeConditions& c) { c.propellant_low = true; }, FlightMode::kDescent},
      {"nav invalid", [](ModeConditions& c) { c.nav_invalid = true; }, FlightMode::kAbort},
      // Giving up wins over the gate captured in the same cycle.
      {"abandon and gate",
       [](ModeConditions& c) {
         c.at_gate = true;
         c.nav_degraded = true;
       },
       FlightMode::kDescent},
  }};
  for (const Case& k : cases) {
    m = FlightModeMachine{ModeTimings{}};
    drive_to(FlightMode::kDivert);
    ModeConditions c = at(15.0);
    k.set(c);
    m.update(c, events);
    expect_transition(FlightMode::kDivert, k.to);
    EXPECT_TRUE(events.empty()) << k.what;
  }
}

TEST_F(ModeMachineTest, TerminalDescentIgnoresPropellantLowAndNavDegraded) {
  drive_to(FlightMode::kTerminalDescent);
  ModeConditions c = at(5.0, -1.0);
  c.propellant_low = true;
  c.nav_degraded = true;
  c.divert_abandon = true;
  m.update(c, events);
  EXPECT_EQ(m.mode(), FlightMode::kTerminalDescent);
  EXPECT_TRUE(events.empty());
  ModeConditions td = at(0.0);
  td.touchdown = true;
  m.update(td, events);
  expect_transition(FlightMode::kTerminalDescent, FlightMode::kLanded);
}

TEST_F(ModeMachineTest, ZeroHoverDurationDescendsImmediately) {
  m.complete_boot(t, events);
  ASSERT_EQ(exec(CommandOpcode::kArm), NackReason::kNone);
  msgs::Command launch = cmd(CommandOpcode::kLaunch);
  launch.hover_duration_s = 0.0F;
  ASSERT_EQ(m.execute(launch, t, events), NackReason::kNone);
  m.update(at(20.0), events);
  EXPECT_EQ(m.mode(), FlightMode::kHover);
  m.update(at(20.0), events);
  EXPECT_EQ(m.mode(), FlightMode::kDescent);
}

/// Every (mode, opcode) pair: accepted exactly where docs/icd.md section 8.1 allows it,
/// otherwise rejected with INVALID_IN_MODE and no state change or event. (The flight
/// computer's pad, nav and reachability checks of LAND_AT come before the mode machine.)
TEST_F(ModeMachineTest, CommandMatrix) {
  struct Row {
    FlightMode mode;
    std::array<bool, 6> allowed;  // NOOP, ARM, DISARM, LAUNCH, ABORT, LAND_AT
  };
  const std::array<Row, 9> rows{{
      {FlightMode::kIdle, {true, true, false, false, false, false}},
      {FlightMode::kArmed, {true, false, true, true, false, false}},
      {FlightMode::kAscent, {true, false, false, false, true, true}},
      {FlightMode::kHover, {true, false, false, false, true, true}},
      {FlightMode::kDescent, {true, false, false, false, true, false}},
      {FlightMode::kLanded, {true, false, false, false, false, false}},
      {FlightMode::kAbort, {true, false, false, false, false, false}},
      {FlightMode::kDivert, {true, false, false, false, true, false}},
      {FlightMode::kTerminalDescent, {true, false, false, false, true, false}},
  }};
  const std::array<CommandOpcode, 6> ops{CommandOpcode::kNoop,   CommandOpcode::kArm,
                                         CommandOpcode::kDisarm, CommandOpcode::kLaunch,
                                         CommandOpcode::kAbort,  CommandOpcode::kLandAt};
  for (const Row& row : rows) {
    for (std::size_t i = 0; i < ops.size(); ++i) {
      m = FlightModeMachine{ModeTimings{}};
      drive_to(row.mode);
      ASSERT_EQ(m.mode(), row.mode);
      const char* what = msgs::to_string(ops[i]).data();
      EXPECT_EQ(m.valid_in_mode(ops[i]), row.allowed[i])
          << msgs::to_string(row.mode) << " " << what;
      const NackReason r = exec(ops[i]);
      if (row.allowed[i] && ops[i] == CommandOpcode::kLandAt) {
        EXPECT_EQ(r, NackReason::kNone) << msgs::to_string(row.mode);
        EXPECT_EQ(m.mode(), FlightMode::kDivert);
      } else if (row.allowed[i]) {
        EXPECT_EQ(r, NackReason::kNone) << msgs::to_string(row.mode) << " " << what;
      } else {
        EXPECT_EQ(r, NackReason::kInvalidInMode) << msgs::to_string(row.mode) << " " << what;
        EXPECT_EQ(m.mode(), row.mode);
        EXPECT_TRUE(events.empty());
      }
      drain();
    }
  }
  // BOOT accepts only NOOP.
  m = FlightModeMachine{ModeTimings{}};
  EXPECT_EQ(exec(CommandOpcode::kArm), NackReason::kInvalidInMode);
  EXPECT_EQ(exec(CommandOpcode::kNoop), NackReason::kNone);
}

TEST(ModeMachine, AirborneModes) {
  EXPECT_TRUE(FlightModeMachine::is_airborne(FlightMode::kAscent));
  EXPECT_TRUE(FlightModeMachine::is_airborne(FlightMode::kHover));
  EXPECT_TRUE(FlightModeMachine::is_airborne(FlightMode::kDescent));
  EXPECT_TRUE(FlightModeMachine::is_airborne(FlightMode::kAbort));
  EXPECT_TRUE(FlightModeMachine::is_airborne(FlightMode::kDivert));
  EXPECT_TRUE(FlightModeMachine::is_airborne(FlightMode::kTerminalDescent));
  EXPECT_FALSE(FlightModeMachine::is_airborne(FlightMode::kIdle));
  EXPECT_FALSE(FlightModeMachine::is_airborne(FlightMode::kArmed));
  EXPECT_FALSE(FlightModeMachine::is_airborne(FlightMode::kLanded));
  EXPECT_FALSE(FlightModeMachine::is_airborne(FlightMode::kBoot));
}

}  // namespace
}  // namespace hoverslam
