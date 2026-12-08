// Lockstep executive against an in-memory transport and clock (docs/icd.md, sections 6-8).

#include <chrono>
#include <cstdint>
#include <optional>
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

namespace hoverslam {
namespace {

using msgs::FlightMode;
using msgs::HandshakeStatus;
using std::chrono::milliseconds;
using testing::FakeClock;
using testing::FakeTransport;

class ExecutiveTest : public ::testing::Test {
 protected:
  VehicleConfig vehicle = testing::repo_vehicle();
  FswConfig config = testing::repo_fsw_config();
  std::vector<SequenceEntry> sequence;
  FlightComputer fc{vehicle, config, testing::repo_nav_params(vehicle), sequence,
                    testing::repo_site()};
  FakeClock clock;
  FakeTransport transport{clock};
  Executive exec{fc, transport, clock, config.executive};
  testing::Plant plant{vehicle, testing::PlantOptions{}};

  void hello(const msgs::SimHello& h = testing::good_hello()) {
    transport.inject_msg(Link::kLockstep, h, msgs::PacketMeta{});
    (void)exec.poll_once();
  }

  /// Sends the plant's current SensorFrame, runs one poll, advances the plant.
  msgs::ActuatorCommand cycle() {
    const msgs::PacketMeta meta = plant.meta();
    transport.inject_msg(Link::kLockstep, plant.sense(), meta);
    EXPECT_FALSE(exec.poll_once().has_value());
    msgs::PacketMeta out{};
    const auto cmd = transport.last<msgs::ActuatorCommand>(&out);
    EXPECT_TRUE(cmd.has_value());
    EXPECT_EQ(out.tick, meta.tick);  // fsw stamps the tick of the frame it answers
    plant.advance(*cmd);
    return *cmd;
  }

  void inject_frame_at(std::uint64_t tick) {
    msgs::PacketMeta meta{};
    meta.tick = tick;
    meta.met_us = tick * 1000U;
    transport.inject_msg(Link::kLockstep, plant.sense(), meta);
  }
};

TEST_F(ExecutiveTest, HandshakeOk) {
  hello();
  const auto ack = transport.last<msgs::FswHelloAck>();
  ASSERT_TRUE(ack.has_value());
  EXPECT_EQ(ack->status, HandshakeStatus::kOk);
  EXPECT_EQ(ack->protocol_version, msgs::kProtocolVersion);
  EXPECT_EQ(ack->schema_hash, msgs::kSchemaHash);
  EXPECT_EQ(exec.phase(), Executive::Phase::kRunning);
}

TEST_F(ExecutiveTest, HandshakeMismatchesExitFive) {
  struct Case {
    msgs::SimHello hello;
    HandshakeStatus status;
  };
  msgs::SimHello proto = testing::good_hello();
  proto.protocol_version = 99;
  msgs::SimHello schema = testing::good_hello();
  schema.schema_hash ^= 1U;
  msgs::SimHello rate = testing::good_hello();
  rate.fsw_rate_divider = 20;  // 50 Hz
  msgs::SimHello zero = testing::good_hello();
  zero.fsw_rate_divider = 0;
  for (const Case& c : {Case{proto, HandshakeStatus::kProtocolMismatch},
                        Case{schema, HandshakeStatus::kSchemaMismatch},
                        Case{rate, HandshakeStatus::kRateUnsupported},
                        Case{zero, HandshakeStatus::kRateUnsupported}}) {
    FakeTransport t{clock};
    Executive e{fc, t, clock, config.executive};
    t.inject_msg(Link::kLockstep, c.hello, msgs::PacketMeta{});
    EXPECT_EQ(e.poll_once(), ExitCode::kInterfaceMismatch);
    const auto ack = t.last<msgs::FswHelloAck>();
    ASSERT_TRUE(ack.has_value());
    EXPECT_EQ(ack->status, c.status);
  }
}

TEST_F(ExecutiveTest, OtherRatePairWithHundredHertzIsAccepted) {
  msgs::SimHello h = testing::good_hello();
  h.physics_rate_hz = 2000;
  h.fsw_rate_divider = 20;
  hello(h);
  EXPECT_EQ(transport.last<msgs::FswHelloAck>()->status, HandshakeStatus::kOk);
}

TEST_F(ExecutiveTest, DuplicateHelloReAnsweredUntilFirstFrame) {
  hello();
  const testing::Packet first = transport.packet(0);
  transport.inject_msg(Link::kLockstep, testing::good_hello(), msgs::PacketMeta{});
  EXPECT_FALSE(exec.poll_once().has_value());
  ASSERT_EQ(transport.sent(), 2U);
  EXPECT_EQ(transport.packet(1).bytes, first.bytes);  // identical bytes, same sequence count
  (void)cycle();
  const std::size_t before = transport.sent();
  transport.inject_msg(Link::kLockstep, testing::good_hello(), msgs::PacketMeta{});
  EXPECT_FALSE(exec.poll_once().has_value());
  EXPECT_EQ(transport.sent(), before);  // after the first frame: ignored
  EXPECT_EQ(exec.counters().unexpected, 1U);
}

TEST_F(ExecutiveTest, FrameBeforeHandshakeIsIgnored) {
  inject_frame_at(0);
  EXPECT_FALSE(exec.poll_once().has_value());
  EXPECT_EQ(transport.sent(), 0U);
  EXPECT_EQ(exec.counters().unexpected, 1U);
}

TEST_F(ExecutiveTest, OneCommandPerFrameAndTelemetryAtFiftyHertz) {
  hello();
  transport.clear();
  for (int i = 0; i < 100; ++i) {
    (void)cycle();
  }
  EXPECT_EQ(transport.count(msgs::ActuatorCommand::kApid), 100U);
  EXPECT_EQ(transport.count(msgs::TelemetryState::kApid), 50U);
  EXPECT_EQ(fc.cycles(), 100U);
  EXPECT_EQ(exec.stats().count(), 100U);
  const auto tm = transport.last<msgs::TelemetryState>();
  ASSERT_TRUE(tm.has_value());
  EXPECT_EQ(tm->mode, FlightMode::kIdle);
  EXPECT_EQ(tm->cycle_count, 99U);  // snapshot of cycle 98 sent with tick 980
  // BOOT -> IDLE event plus the boot INFO went to the ground.
  EXPECT_GE(transport.count(msgs::TelemetryEvent::kApid), 2U);
  // Sequence counts increment per APID.
  msgs::PacketMeta meta{};
  (void)transport.last<msgs::ActuatorCommand>(&meta);
  EXPECT_EQ(meta.seq_count, 99U);
}

TEST_F(ExecutiveTest, DuplicateFrameReSendsCachedCommandWithoutRerunning) {
  hello();
  (void)cycle();
  (void)cycle();
  std::optional<testing::Packet> cmd;
  for (std::size_t i = transport.sent(); i > 0; --i) {
    if (transport.packet(i - 1).apid() == msgs::ActuatorCommand::kApid) {
      cmd = transport.packet(i - 1);
      break;
    }
  }
  ASSERT_TRUE(cmd.has_value());
  inject_frame_at(10);  // the sim retransmits SensorFrame(10)
  const std::size_t before = transport.sent();
  EXPECT_FALSE(exec.poll_once().has_value());
  ASSERT_EQ(transport.sent(), before + 1);
  EXPECT_EQ(transport.packet(before).bytes, cmd->bytes);
  EXPECT_EQ(fc.cycles(), 2U);
  EXPECT_EQ(exec.counters().duplicate_frames, 1U);
}

TEST_F(ExecutiveTest, StaleFramesDroppedAndGapsReported) {
  hello();
  (void)cycle();  // tick 0
  (void)cycle();  // tick 10
  inject_frame_at(0);
  EXPECT_FALSE(exec.poll_once().has_value());
  EXPECT_EQ(exec.counters().stale_frames, 1U);
  EXPECT_EQ(fc.cycles(), 2U);
  transport.clear();
  inject_frame_at(50);  // ticks 20..40 skipped
  EXPECT_FALSE(exec.poll_once().has_value());
  EXPECT_EQ(exec.counters().lockstep_gaps, 1U);
  bool gap_event = false;
  for (std::size_t i = 0; i < transport.sent(); ++i) {
    msgs::TelemetryEvent e{};
    msgs::PacketMeta m{};
    if (msgs::decode(transport.packet(i).view(), e, m) == msgs::DecodeError::kOk &&
        e.kind == msgs::EventKind::kInfo && e.code == msgs::InfoCode::kLockstepGap) {
      gap_event = true;
      EXPECT_FLOAT_EQ(e.value, 30.0F);
    }
  }
  EXPECT_TRUE(gap_event);
}

TEST_F(ExecutiveTest, UplinkCommandAckedNextCycleAndBadPacketsDropped) {
  hello();
  (void)cycle();
  msgs::Command arm{};
  arm.cmd_seq = 1;
  arm.opcode = msgs::CommandOpcode::kArm;
  msgs::Command::Buffer bad = msgs::encode(arm, msgs::PacketMeta{});
  bad[bad.size() - 1] ^= 0xFFU;  // CRC error: dropped silently, no nack
  transport.inject(Link::kUplink, bad);
  EXPECT_FALSE(exec.poll_once().has_value());
  EXPECT_EQ(exec.counters().decode_errors, 1U);
  transport.inject_msg(Link::kUplink, arm, msgs::PacketMeta{});
  EXPECT_FALSE(exec.poll_once().has_value());
  EXPECT_EQ(fc.mode(), FlightMode::kIdle);  // not yet: commands run at the next cycle
  transport.clear();
  (void)cycle();
  EXPECT_EQ(fc.mode(), FlightMode::kArmed);
  int acks = 0;
  int mode_changes = 0;
  for (std::size_t i = 0; i < transport.sent(); ++i) {
    msgs::TelemetryEvent e{};
    msgs::PacketMeta m{};
    if (msgs::decode(transport.packet(i).view(), e, m) != msgs::DecodeError::kOk) {
      continue;
    }
    if (e.kind == msgs::EventKind::kCmdAck) {
      ++acks;
      EXPECT_EQ(e.cmd_seq, 1U);
      EXPECT_EQ(e.cmd_source, msgs::CommandSource::kUplink);
    }
    mode_changes += e.kind == msgs::EventKind::kModeChange ? 1 : 0;
  }
  EXPECT_EQ(acks, 1);
  EXPECT_EQ(mode_changes, 1);
  (void)cycle();
  (void)cycle();
  EXPECT_EQ(transport.last<msgs::TelemetryState>()->last_cmd_seq, 1U);
}

// Command decodes strict (docs/icd.md section 7): an opcode this build does not
// define is rejected before it reaches the flight computer, like any other
// undecodable command (section 8.2: dropped without a nack, counted).
TEST_F(ExecutiveTest, UnknownOpcodeIsNackedWithoutBeingRecorded) {
  hello();
  (void)cycle();
  msgs::Command arm{};
  arm.cmd_seq = 7;
  arm.opcode = msgs::CommandOpcode::kArm;
  msgs::Command::Buffer unknown = msgs::encode(arm, msgs::PacketMeta{});
  unknown[msgs::kHeaderSize + 4] = 0x7F;  // opcode, valid CRC
  msgs::wire::write_crc(unknown);
  transport.clear();
  transport.inject(Link::kUplink, unknown);
  EXPECT_FALSE(exec.poll_once().has_value());
  EXPECT_EQ(exec.counters().decode_errors, 0U);
  EXPECT_EQ(exec.counters().unknown_opcodes, 1U);
  EXPECT_EQ(exec.counters().commands, 0U);
  (void)cycle();
  (void)cycle();
  EXPECT_EQ(fc.mode(), FlightMode::kIdle);
  int nacks = 0;
  for (std::size_t i = 0; i < transport.sent(); ++i) {
    msgs::TelemetryEvent e{};
    msgs::PacketMeta m{};
    if (msgs::decode(transport.packet(i).view(), e, m) == msgs::DecodeError::kOk) {
      EXPECT_NE(e.kind, msgs::EventKind::kCmdAck);
      if (e.kind == msgs::EventKind::kCmdNack) {
        ++nacks;
        EXPECT_EQ(e.nack_reason, msgs::NackReason::kUnknownOpcode);
        EXPECT_EQ(e.cmd_seq, 7U);
        EXPECT_EQ(static_cast<int>(e.cmd_opcode), 0x7F);  // the raw opcode, echoed
        EXPECT_EQ(e.cmd_source, msgs::CommandSource::kUplink);
      }
    }
  }
  EXPECT_EQ(nacks, 1);
  // Not recorded as processed: the same cmd_seq with a known opcode then runs.
  EXPECT_EQ(transport.last<msgs::TelemetryState>()->last_cmd_seq, 0U);
  transport.inject(Link::kUplink, msgs::encode(arm, msgs::PacketMeta{}));
  EXPECT_FALSE(exec.poll_once().has_value());
  (void)cycle();
  EXPECT_EQ(fc.mode(), FlightMode::kArmed);
}

TEST_F(ExecutiveTest, BadCrcIsStillDroppedWithoutANack) {
  hello();
  (void)cycle();
  msgs::Command arm{};
  arm.cmd_seq = 1;
  arm.opcode = msgs::CommandOpcode::kArm;
  msgs::Command::Buffer bad = msgs::encode(arm, msgs::PacketMeta{});
  bad[msgs::kHeaderSize + 4] = 0x7F;  // undefined opcode and a stale CRC
  transport.clear();
  transport.inject(Link::kUplink, bad);
  EXPECT_FALSE(exec.poll_once().has_value());
  EXPECT_EQ(exec.counters().decode_errors, 1U);
  EXPECT_EQ(exec.counters().unknown_opcodes, 0U);
  (void)cycle();
  for (std::size_t i = 0; i < transport.sent(); ++i) {
    msgs::TelemetryEvent e{};
    msgs::PacketMeta m{};
    if (msgs::decode(transport.packet(i).view(), e, m) == msgs::DecodeError::kOk) {
      EXPECT_NE(e.kind, msgs::EventKind::kCmdNack);
    }
  }
}

TEST_F(ExecutiveTest, InvalidCommandIsNacked) {
  hello();
  (void)cycle();
  msgs::Command launch{};
  launch.cmd_seq = 3;
  launch.opcode = msgs::CommandOpcode::kLaunch;  // IDLE: not armed
  launch.target_altitude_m = 20.0F;
  launch.hover_duration_s = 10.0F;
  transport.inject_msg(Link::kUplink, launch, msgs::PacketMeta{});
  EXPECT_FALSE(exec.poll_once().has_value());
  transport.clear();
  (void)cycle();
  const auto e = transport.last<msgs::TelemetryEvent>();
  ASSERT_TRUE(e.has_value());
  EXPECT_EQ(e->kind, msgs::EventKind::kCmdNack);
  EXPECT_EQ(e->nack_reason, msgs::NackReason::kInvalidInMode);
  EXPECT_EQ(e->cmd_opcode, msgs::CommandOpcode::kLaunch);
}

TEST_F(ExecutiveTest, ShutdownAcksWithStatsAndLingers) {
  hello();
  for (int i = 0; i < 10; ++i) {
    (void)cycle();
  }
  msgs::SimShutdown s{};
  s.reason = msgs::ShutdownReason::kComplete;
  s.final_tick = 100;
  transport.inject_msg(Link::kLockstep, s, msgs::PacketMeta{});
  EXPECT_FALSE(exec.poll_once().has_value());
  EXPECT_EQ(exec.phase(), Executive::Phase::kLinger);
  const auto ack = transport.last<msgs::FswShutdownAck>();
  ASSERT_TRUE(ack.has_value());
  EXPECT_EQ(ack->cycles_completed, 10U);
  EXPECT_EQ(ack->overruns, 0U);
  EXPECT_TRUE(fc.events().empty());  // flushed
  const std::size_t before = transport.count(msgs::FswShutdownAck::kApid);
  transport.inject_msg(Link::kLockstep, s, msgs::PacketMeta{});  // our ack was lost
  EXPECT_FALSE(exec.poll_once().has_value());
  EXPECT_EQ(transport.count(msgs::FswShutdownAck::kApid), before + 1);
  // Linger expires: orderly exit.
  std::optional<ExitCode> code;
  for (int i = 0; i < 10 && !code.has_value(); ++i) {
    code = exec.poll_once();
  }
  EXPECT_EQ(code, ExitCode::kOk);
}

TEST_F(ExecutiveTest, HandshakeTimeoutExitsThree) {
  config.executive.handshake_timeout_s = 1.0;
  Executive e{fc, transport, clock, config.executive};
  EXPECT_EQ(e.run(), ExitCode::kHandshakeTimeout);
  EXPECT_GE(clock.now().time_since_epoch(), milliseconds(1000));
}

TEST_F(ExecutiveTest, LockstepLossSafesEngineAndExitsFour) {
  const std::vector<SequenceEntry> demo = testing::hover_demo_sequence();
  FlightComputer flying{vehicle, config, testing::repo_nav_params(vehicle), demo,
                        testing::repo_site()};
  Executive e{flying, transport, clock, config.executive};
  transport.inject_msg(Link::kLockstep, testing::good_hello(), msgs::PacketMeta{});
  ASSERT_FALSE(e.poll_once().has_value());
  // Fly until the engine is running, then the sim goes silent.
  for (int i = 0; i < 400; ++i) {
    transport.inject_msg(Link::kLockstep, plant.sense(), plant.meta());
    ASSERT_FALSE(e.poll_once().has_value());
    plant.advance(*transport.last<msgs::ActuatorCommand>());
  }
  ASSERT_TRUE(transport.last<msgs::ActuatorCommand>()->engine_on);
  transport.clear();
  const ExitCode code = e.run();
  EXPECT_EQ(code, ExitCode::kLockstepTimeout);
  const auto safe = transport.last<msgs::ActuatorCommand>();
  ASSERT_TRUE(safe.has_value());
  EXPECT_FALSE(safe->engine_on);
  EXPECT_DOUBLE_EQ(safe->throttle, 0.0);
  bool fault_event = false;
  for (std::size_t i = 0; i < transport.sent(); ++i) {
    msgs::TelemetryEvent ev{};
    msgs::PacketMeta m{};
    if (msgs::decode(transport.packet(i).view(), ev, m) == msgs::DecodeError::kOk &&
        ev.kind == msgs::EventKind::kFaultRaised && ev.fault == msgs::FaultCode::kLockstepLost) {
      fault_event = true;
    }
  }
  EXPECT_TRUE(fault_event);
}

TEST_F(ExecutiveTest, GarbageDatagramsAreCounted) {
  const std::array<std::uint8_t, 3> tiny{1, 2, 3};
  transport.inject(Link::kLockstep, tiny);
  EXPECT_FALSE(exec.poll_once().has_value());
  msgs::TruthState truth{};  // valid packet, wrong link
  transport.inject_msg(Link::kLockstep, truth, msgs::PacketMeta{});
  EXPECT_FALSE(exec.poll_once().has_value());
  EXPECT_EQ(exec.counters().decode_errors, 2U);
  EXPECT_EQ(transport.sent(), 0U);
}

}  // namespace
}  // namespace hoverslam
