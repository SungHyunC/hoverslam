// Event queue, command handler (sequence numbers, acks/nacks, duplicates, queue overflow)
// and the sequence-file loader.

#include <filesystem>
#include <fstream>
#include <optional>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "hoverslam/command_handler.hpp"
#include "hoverslam/command_sequence.hpp"
#include "hoverslam/event_queue.hpp"
#include "hoverslam/msgs/messages.hpp"
#include "support/repo_config.hpp"
#include <unistd.h>

namespace hoverslam {
namespace {

using msgs::CommandOpcode;
using msgs::CommandSource;
using msgs::EventKind;
using msgs::NackReason;

msgs::Command make(std::uint32_t seq, CommandOpcode op, float alt = 0.0F, float dur = 0.0F) {
  msgs::Command c{};
  c.cmd_seq = seq;
  c.opcode = op;
  c.target_altitude_m = alt;
  c.hover_duration_s = dur;
  return c;
}

std::vector<msgs::TelemetryEvent> drain(EventQueue& q) {
  std::vector<msgs::TelemetryEvent> out;
  while (auto e = q.pop()) {
    out.push_back(*e);
  }
  return out;
}

// --- EventQueue ----------------------------------------------------------------------------

TEST(EventQueue, FifoWithMonotonicIds) {
  EventQueue q;
  EXPECT_TRUE(q.empty());
  q.info(msgs::InfoCode::kTouchdown, msgs::Severity::kInfo, 0.5F);
  q.mode_change(msgs::FlightMode::kIdle, msgs::FlightMode::kArmed, msgs::Severity::kInfo);
  q.fault(msgs::FaultCode::kGnssLost, true, msgs::Severity::kError, 1.5F);
  q.fault(msgs::FaultCode::kGnssLost, false, msgs::Severity::kError, 0.0F);
  const auto events = drain(q);
  ASSERT_EQ(events.size(), 4U);
  for (std::uint32_t i = 0; i < 4; ++i) {
    EXPECT_EQ(events[i].event_id, i);
  }
  EXPECT_EQ(events[0].kind, EventKind::kInfo);
  EXPECT_EQ(events[0].code, msgs::InfoCode::kTouchdown);
  EXPECT_EQ(events[1].kind, EventKind::kModeChange);
  EXPECT_EQ(events[1].mode_to, msgs::FlightMode::kArmed);
  EXPECT_EQ(events[2].kind, EventKind::kFaultRaised);
  EXPECT_EQ(events[2].fault, msgs::FaultCode::kGnssLost);
  EXPECT_EQ(events[3].kind, EventKind::kFaultCleared);
  EXPECT_EQ(q.dropped(), 0);
}

TEST(EventQueue, OverflowDropsOldestAndCounts) {
  EventQueue q;
  for (int i = 0; i < 40; ++i) {
    q.info(msgs::InfoCode::kLockstepGap, msgs::Severity::kInfo, static_cast<float>(i));
  }
  EXPECT_EQ(q.size(), EventQueue::kCapacity);
  EXPECT_EQ(q.dropped(), 8);
  const auto events = drain(q);
  EXPECT_EQ(events.front().event_id, 8U);  // ids 0..7 were dropped: the ground sees the gap
  EXPECT_EQ(events.back().event_id, 39U);
  EXPECT_EQ(q.next_id(), 40U);
}

// --- validate_arguments --------------------------------------------------------------------

TEST(CommandArguments, LaunchRanges) {
  EXPECT_EQ(validate_arguments(make(1, CommandOpcode::kLaunch, 20.0F, 10.0F)), NackReason::kNone);
  EXPECT_EQ(validate_arguments(make(1, CommandOpcode::kLaunch, 1.0F, 0.0F)), NackReason::kNone);
  EXPECT_EQ(validate_arguments(make(1, CommandOpcode::kLaunch, 50.0F, 60.0F)), NackReason::kNone);
  EXPECT_EQ(validate_arguments(make(1, CommandOpcode::kLaunch, 0.5F, 10.0F)),
            NackReason::kBadArgument);
  EXPECT_EQ(validate_arguments(make(1, CommandOpcode::kLaunch, 51.0F, 10.0F)),
            NackReason::kBadArgument);
  EXPECT_EQ(validate_arguments(make(1, CommandOpcode::kLaunch, 20.0F, 61.0F)),
            NackReason::kBadArgument);
  EXPECT_EQ(validate_arguments(make(1, CommandOpcode::kLaunch, 20.0F, -1.0F)),
            NackReason::kBadArgument);
  EXPECT_EQ(validate_arguments(make(1, CommandOpcode::kLaunch, NAN, 10.0F)),
            NackReason::kBadArgument);
}

TEST(CommandArguments, LandAtNamesAPadAndNothingElse) {
  msgs::Command c = make(1, CommandOpcode::kLandAt);
  EXPECT_EQ(validate_arguments(c), NackReason::kBadArgument) << "pad 0 is no pad";
  c.pad_id = 2;
  EXPECT_EQ(validate_arguments(c), NackReason::kNone);
  c.pad_id = 255;
  EXPECT_EQ(validate_arguments(c), NackReason::kNone) << "existence is the mode machine's job";
  c.target_altitude_m = 5.0F;
  EXPECT_EQ(validate_arguments(c), NackReason::kBadArgument);
  for (const auto op : {CommandOpcode::kNoop, CommandOpcode::kArm, CommandOpcode::kDisarm,
                        CommandOpcode::kAbort}) {
    msgs::Command other = make(1, op);
    other.pad_id = 1;
    EXPECT_EQ(validate_arguments(other), NackReason::kBadArgument) << msgs::to_string(op);
  }
  msgs::Command launch = make(1, CommandOpcode::kLaunch, 20.0F, 10.0F);
  launch.pad_id = 2;
  EXPECT_EQ(validate_arguments(launch), NackReason::kBadArgument);
}

TEST(CommandArguments, UnusedArgumentsMustBeZero) {
  for (const auto op :
       {CommandOpcode::kNoop, CommandOpcode::kArm, CommandOpcode::kDisarm, CommandOpcode::kAbort}) {
    EXPECT_EQ(validate_arguments(make(1, op)), NackReason::kNone);
    EXPECT_EQ(validate_arguments(make(1, op, 1.0F)), NackReason::kBadArgument);
    EXPECT_EQ(validate_arguments(make(1, op, 0.0F, 1.0F)), NackReason::kBadArgument);
  }
}

// --- CommandHandler ------------------------------------------------------------------------

struct Recorder {
  std::vector<msgs::Command> executed;
  NackReason result = NackReason::kNone;
  NackReason operator()(const msgs::Command& c) {
    executed.push_back(c);
    return result;
  }
};

TEST(CommandHandler, AcksInArrivalOrder) {
  CommandHandler h;
  EventQueue q;
  Recorder r;
  EXPECT_TRUE(h.enqueue(make(1, CommandOpcode::kArm), CommandSource::kUplink, q));
  EXPECT_TRUE(h.enqueue(make(2, CommandOpcode::kLaunch, 20.0F, 10.0F), CommandSource::kUplink, q));
  EXPECT_TRUE(q.empty());  // Nothing happens until the next cycle processes the queue.
  h.process([&](const msgs::Command& c) { return r(c); }, q);
  ASSERT_EQ(r.executed.size(), 2U);
  EXPECT_EQ(r.executed[1].opcode, CommandOpcode::kLaunch);
  const auto events = drain(q);
  ASSERT_EQ(events.size(), 2U);
  EXPECT_EQ(events[0].kind, EventKind::kCmdAck);
  EXPECT_EQ(events[0].cmd_seq, 1U);
  EXPECT_EQ(events[0].cmd_opcode, CommandOpcode::kArm);
  EXPECT_EQ(events[0].cmd_source, CommandSource::kUplink);
  EXPECT_EQ(events[1].cmd_seq, 2U);
  EXPECT_EQ(h.last_uplink_seq(), 2U);
}

TEST(CommandHandler, ExecutorNackIsReported) {
  CommandHandler h;
  EventQueue q;
  Recorder r;
  r.result = NackReason::kInvalidInMode;
  ASSERT_TRUE(h.enqueue(make(5, CommandOpcode::kDisarm), CommandSource::kUplink, q));
  h.process([&](const msgs::Command& c) { return r(c); }, q);
  const auto events = drain(q);
  ASSERT_EQ(events.size(), 1U);
  EXPECT_EQ(events[0].kind, EventKind::kCmdNack);
  EXPECT_EQ(events[0].nack_reason, NackReason::kInvalidInMode);
  EXPECT_EQ(events[0].severity, msgs::Severity::kWarning);
  EXPECT_EQ(h.last_uplink_seq(), 5U);  // nacks count as processed
}

TEST(CommandHandler, BadArgumentsNeverReachTheExecutor) {
  CommandHandler h;
  EventQueue q;
  Recorder r;
  ASSERT_TRUE(h.enqueue(make(1, CommandOpcode::kLaunch, 99.0F, 10.0F), CommandSource::kUplink, q));
  h.process([&](const msgs::Command& c) { return r(c); }, q);
  EXPECT_TRUE(r.executed.empty());
  const auto events = drain(q);
  ASSERT_EQ(events.size(), 1U);
  EXPECT_EQ(events[0].nack_reason, NackReason::kBadArgument);
}

TEST(CommandHandler, DuplicateReEmitsOriginalOutcomeWithoutExecuting) {
  CommandHandler h;
  EventQueue q;
  Recorder r;
  r.result = NackReason::kInvalidInMode;
  ASSERT_TRUE(h.enqueue(make(7, CommandOpcode::kArm), CommandSource::kUplink, q));
  h.process([&](const msgs::Command& c) { return r(c); }, q);
  r.result = NackReason::kNone;  // Even if it would now succeed...
  ASSERT_TRUE(h.enqueue(make(7, CommandOpcode::kArm), CommandSource::kUplink, q));
  h.process([&](const msgs::Command& c) { return r(c); }, q);
  EXPECT_EQ(r.executed.size(), 1U);  // ...the retransmission is not executed again.
  const auto events = drain(q);
  ASSERT_EQ(events.size(), 2U);
  EXPECT_EQ(events[1].kind, EventKind::kCmdNack);
  EXPECT_EQ(events[1].nack_reason, NackReason::kInvalidInMode);
  EXPECT_EQ(events[1].cmd_seq, 7U);
}

TEST(CommandHandler, LowerSequenceIsStale) {
  CommandHandler h;
  EventQueue q;
  Recorder r;
  ASSERT_TRUE(h.enqueue(make(10, CommandOpcode::kNoop), CommandSource::kUplink, q));
  ASSERT_TRUE(h.enqueue(make(9, CommandOpcode::kArm), CommandSource::kUplink, q));
  h.process([&](const msgs::Command& c) { return r(c); }, q);
  EXPECT_EQ(r.executed.size(), 1U);
  const auto events = drain(q);
  ASSERT_EQ(events.size(), 2U);
  EXPECT_EQ(events[1].nack_reason, NackReason::kStaleSequence);
  EXPECT_EQ(events[1].cmd_opcode, CommandOpcode::kArm);
  EXPECT_EQ(h.last_uplink_seq(), 10U);
}

TEST(CommandHandler, SourcesHaveSeparateSequenceSpaces) {
  CommandHandler h;
  EventQueue q;
  Recorder r;
  ASSERT_TRUE(h.enqueue(make(5, CommandOpcode::kNoop), CommandSource::kUplink, q));
  ASSERT_TRUE(h.enqueue(make(1, CommandOpcode::kArm), CommandSource::kSequence, q));
  h.process([&](const msgs::Command& c) { return r(c); }, q);
  EXPECT_EQ(r.executed.size(), 2U);
  const auto events = drain(q);
  EXPECT_EQ(events[1].kind, EventKind::kCmdAck);
  EXPECT_EQ(events[1].cmd_source, CommandSource::kSequence);
  EXPECT_EQ(h.last_uplink_seq(), 5U);  // sequence commands do not move last_cmd_seq
}

TEST(CommandHandler, QueueFullNacksImmediatelyAndAllowsRetry) {
  CommandHandler h;
  EventQueue q;
  Recorder r;
  for (std::uint32_t i = 1; i <= CommandHandler::kQueueCapacity; ++i) {
    ASSERT_TRUE(h.enqueue(make(i, CommandOpcode::kNoop), CommandSource::kUplink, q));
  }
  EXPECT_FALSE(h.enqueue(make(9, CommandOpcode::kNoop), CommandSource::kUplink, q));
  auto events = drain(q);
  ASSERT_EQ(events.size(), 1U);
  EXPECT_EQ(events[0].nack_reason, NackReason::kQueueFull);
  EXPECT_EQ(events[0].cmd_seq, 9U);
  h.process([&](const msgs::Command& c) { return r(c); }, q);
  EXPECT_EQ(h.last_uplink_seq(), 8U);
  // The retry of the overflowed command is fresh, not a duplicate.
  ASSERT_TRUE(h.enqueue(make(9, CommandOpcode::kNoop), CommandSource::kUplink, q));
  h.process([&](const msgs::Command& c) { return r(c); }, q);
  EXPECT_EQ(r.executed.size(), 9U);
  EXPECT_EQ(h.queued(), 0U);
}

// --- Sequence files --------------------------------------------------------------------------

std::string write_temp(const std::string& name, const std::string& text) {
  const auto p = std::filesystem::temp_directory_path() /
                 ("hs_seq_" + std::to_string(::getpid()) + "_" + name);
  std::ofstream(p) << text;
  return p.string();
}

TEST(CommandSequence, LoadsHoverDemo) {
  const std::vector<SequenceEntry> s = testing::hover_demo_sequence();
  ASSERT_EQ(s.size(), 2U);
  EXPECT_EQ(s[0].met_us, 1'000'000U);
  EXPECT_EQ(s[0].command.opcode, CommandOpcode::kArm);
  EXPECT_EQ(s[1].command.opcode, CommandOpcode::kLaunch);
  EXPECT_FLOAT_EQ(s[1].command.target_altitude_m, 20.0F);
  EXPECT_FLOAT_EQ(s[1].command.hover_duration_s, 10.0F);
  // LAUNCH is nacked unless nav_status is NOMINAL (ICD 8.1): the demo waits for it.
  EXPECT_FALSE(s[0].wait_nav_nominal);
  EXPECT_TRUE(s[1].wait_nav_nominal);
}

TEST(CommandSequence, WaitNavNominalHoldsTheEntryAndTheOnesAfterIt) {
  std::vector<SequenceEntry> s;
  const auto error = load_command_sequence(
      write_temp("wait", "[[command]]\nmet_us = 1\ncmd_seq = 1\nopcode = \"ARM\"\n"
                         "[[command]]\nmet_us = 2\ncmd_seq = 2\nopcode = \"LAUNCH\"\n"
                         "target_altitude_m = 5.0\nhover_duration_s = 1.0\n"
                         "wait_nav_nominal = true\n"
                         "[[command]]\nmet_us = 2\ncmd_seq = 3\nopcode = \"NOOP\"\n"
                         "wait_nav_nominal = false\n"),
      s);
  ASSERT_FALSE(error.has_value()) << *error;
  ASSERT_EQ(s.size(), 3U);
  SequenceCursor cursor(s);
  const auto arm = cursor.next_due(5, false);  // not waiting: released by MET alone
  ASSERT_TRUE(arm.has_value());
  EXPECT_EQ(arm->opcode, CommandOpcode::kArm);
  EXPECT_FALSE(cursor.next_due(100, false).has_value());  // LAUNCH waits, NOOP behind it
  EXPECT_FALSE(cursor.next_due(1, true).has_value());     // NOMINAL, but not yet due
  const auto launch = cursor.next_due(100, true);
  ASSERT_TRUE(launch.has_value());
  EXPECT_EQ(launch->opcode, CommandOpcode::kLaunch);
  const auto noop = cursor.next_due(100, false);
  ASSERT_TRUE(noop.has_value());
  EXPECT_EQ(noop->opcode, CommandOpcode::kNoop);
}

TEST(CommandSequence, CursorReleasesEntriesByMet) {
  const std::vector<SequenceEntry> s = testing::hover_demo_sequence();
  SequenceCursor cursor(s);
  EXPECT_FALSE(cursor.next_due(999'999).has_value());
  const auto arm = cursor.next_due(1'000'000);
  ASSERT_TRUE(arm.has_value());
  EXPECT_EQ(arm->opcode, CommandOpcode::kArm);
  EXPECT_FALSE(cursor.next_due(1'500'000).has_value());
  EXPECT_TRUE(cursor.next_due(5'000'000).has_value());
  EXPECT_EQ(cursor.remaining(), 0U);
}

TEST(CommandSequence, LandAtTakesAPadId) {
  std::vector<SequenceEntry> s;
  const auto error = load_command_sequence(
      write_temp("land_at", "[[command]]\nmet_us = 5\ncmd_seq = 1\nopcode = \"LAND_AT\"\n"
                            "pad_id = 2\n"),
      s);
  ASSERT_FALSE(error.has_value()) << *error;
  ASSERT_EQ(s.size(), 1U);
  EXPECT_EQ(s[0].command.opcode, CommandOpcode::kLandAt);
  EXPECT_EQ(s[0].command.pad_id, 2);
}

TEST(CommandSequence, EmptyFileIsValid) {
  std::vector<SequenceEntry> s{SequenceEntry{}};
  EXPECT_FALSE(load_command_sequence(write_temp("empty.toml", "# nothing\n"), s).has_value());
  EXPECT_TRUE(s.empty());
}

TEST(CommandSequence, RejectsInvalidFiles) {
  struct Case {
    const char* name;
    const char* text;
    const char* message;
  };
  const Case cases[] = {
      {"unsorted",
       "[[command]]\nmet_us = 2\ncmd_seq = 1\nopcode = \"ARM\"\n"
       "[[command]]\nmet_us = 1\ncmd_seq = 2\nopcode = \"NOOP\"\n",
       "sorted"},
      {"seq",
       "[[command]]\nmet_us = 1\ncmd_seq = 2\nopcode = \"ARM\"\n"
       "[[command]]\nmet_us = 2\ncmd_seq = 2\nopcode = \"NOOP\"\n",
       "strictly increasing"},
      {"opcode", "[[command]]\nmet_us = 1\ncmd_seq = 1\nopcode = \"EXPLODE\"\n", "opcode"},
      {"args", "[[command]]\nmet_us = 1\ncmd_seq = 1\nopcode = \"ARM\"\ntarget_altitude_m = 3.0\n",
       "arguments"},
      {"launch_missing", "[[command]]\nmet_us = 1\ncmd_seq = 1\nopcode = \"LAUNCH\"\n",
       "LAUNCH needs"},
      {"launch_range",
       "[[command]]\nmet_us = 1\ncmd_seq = 1\nopcode = \"LAUNCH\"\ntarget_altitude_m = 80.0\n"
       "hover_duration_s = 1.0\n",
       "out of range"},
      {"key", "[[command]]\nmet_us = 1\ncmd_seq = 1\nopcode = \"ARM\"\nwhen = 3\n", "unknown key"},
      {"pad_type", "[[command]]\nmet_us = 1\ncmd_seq = 1\nopcode = \"LAND_AT\"\npad_id = 2.5\n",
       "pad_id"},
      {"pad_range", "[[command]]\nmet_us = 1\ncmd_seq = 1\nopcode = \"LAND_AT\"\npad_id = 256\n",
       "pad_id"},
      {"pad_missing", "[[command]]\nmet_us = 1\ncmd_seq = 1\nopcode = \"LAND_AT\"\n", "arguments"},
      {"pad_on_arm", "[[command]]\nmet_us = 1\ncmd_seq = 1\nopcode = \"ARM\"\npad_id = 1\n",
       "arguments"},
      {"wait_type", "[[command]]\nmet_us = 1\ncmd_seq = 1\nopcode = \"ARM\"\nwait_nav_nominal = 1\n",
       "wait_nav_nominal"},
      {"top", "[settings]\nx = 1\n", "unknown top-level key"},
      {"met", "[[command]]\nmet_us = -1\ncmd_seq = 1\nopcode = \"ARM\"\n", "met_us"},
      {"syntax", "[[command]\n", "line"},
  };
  for (const Case& c : cases) {
    std::vector<SequenceEntry> s;
    const auto error = load_command_sequence(write_temp(c.name, c.text), s);
    ASSERT_TRUE(error.has_value()) << c.name;
    EXPECT_NE(error->find(c.message), std::string::npos) << c.name << ": " << *error;
  }
  std::vector<SequenceEntry> s;
  EXPECT_TRUE(load_command_sequence("/nonexistent/seq.toml", s).has_value());
}

}  // namespace
}  // namespace hoverslam
