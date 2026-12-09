// Replica mode (docs/fdir.md section 5): the state digest registry and the replica's side of
// the voter protocol (stamps, controls, the test port and the self-halt check).

#include <algorithm>
#include <bit>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <limits>
#include <optional>
#include <set>
#include <span>
#include <vector>

#include <gtest/gtest.h>

#include "hoverslam/command_sequence.hpp"
#include "hoverslam/flight_computer.hpp"
#include "hoverslam/msgs/messages.hpp"
#include "hoverslam/replica.hpp"
#include "hoverslam/transport.hpp"
#include "support/fakes.hpp"
#include "support/plant.hpp"
#include "support/repo_config.hpp"

namespace hoverslam {
namespace {

using testing::FakeClock;
using testing::FakeTransport;
using testing::Plant;
using testing::PlantOptions;

constexpr std::size_t kPropellant = 12;

/// A flight computer on the hover-demo sequence and its plant.
struct Rig {
  VehicleConfig vehicle = testing::repo_vehicle();
  FswConfig config = testing::repo_fsw_config();
  std::vector<SequenceEntry> sequence = testing::hover_demo_sequence();
  FlightComputer fc{vehicle, config, testing::repo_nav_params(vehicle), sequence,
                    testing::repo_site()};
};

/// Flies `rig` for `cycles` cycles against its own plant.
void fly(Rig& rig, Plant& plant, int cycles) {
  for (int i = 0; i < cycles; ++i) {
    const msgs::ActuatorCommand cmd = rig.fc.step(plant.sense(), plant.meta());
    while (rig.fc.events().pop()) {
    }
    plant.advance(cmd);
  }
}

TEST(ReplicaDigest, RegistryNamesEveryObjectOnce) {
  const std::set<std::string_view> names(kStateObjects.begin(), kStateObjects.end());
  EXPECT_EQ(kStateObjects.size(), 13U);
  EXPECT_EQ(names.size(), kStateObjects.size());
}

TEST(ReplicaDigest, DigestIsFnv1a64) {
  StateDigest d;
  EXPECT_EQ(d.value(), 0xCBF29CE484222325ULL);
  for (const char c : std::string_view("a")) {
    d.byte(static_cast<std::uint8_t>(c));
  }
  EXPECT_EQ(d.value(), 0xAF63DC4C8601EC8CULL);  // FNV-1a 64 of "a".
  StateDigest le;
  le.le(std::uint16_t{0x0102});
  StateDigest bytes;
  bytes.byte(0x02);
  bytes.byte(0x01);
  EXPECT_EQ(le.value(), bytes.value());
  EXPECT_EQ(le.size(), 2U);
}

// Two flight computers fed the same frames hold the same digest every cycle, and the digest
// moves as the flight goes on.
TEST(ReplicaDigest, IdenticalComputersAgreeEveryCycle) {
  Rig a;
  Rig b;
  Plant plant(a.vehicle, PlantOptions{});
  const ReplicaState replica;
  std::set<std::uint64_t> seen;
  for (int i = 0; i < 1500; ++i) {
    const msgs::SensorFrame frame = plant.sense();
    const msgs::ActuatorCommand ca = a.fc.step(frame, plant.meta());
    const msgs::ActuatorCommand cb = b.fc.step(frame, plant.meta());
    ASSERT_EQ(ca, cb) << "cycle " << i;
    const std::uint64_t da = state_digest(a.fc, replica);
    ASSERT_EQ(da, state_digest(b.fc, replica)) << "cycle " << i;
    ASSERT_TRUE(state_finite(a.fc)) << "cycle " << i;
    seen.insert(da);
    while (a.fc.events().pop()) {
    }
    while (b.fc.events().pop()) {
    }
    plant.advance(ca);
  }
  EXPECT_GT(seen.size(), 1000U);
}

// The registry walk: every scalar of every object moves the digest when one of its bits
// flips, and flipping it back restores it.
TEST(ReplicaDigest, EverySingleObjectChangeMovesTheDigest) {
  Rig rig;
  Plant plant(rig.vehicle, PlantOptions{});
  fly(rig, plant, 600);  // Airborne: the filter, controllers and guidance are all live.
  const ReplicaState replica;
  const std::uint64_t base = state_digest(rig.fc, replica);
  for (std::size_t object = 0; object < kStateObjects.size(); ++object) {
    const std::size_t words = object_words(object, rig.fc);
    ASSERT_GT(words, 0U) << kStateObjects.at(object);
    for (std::size_t word = 0; word < words; ++word) {
      for (const unsigned bit : {0U, 63U}) {
        ASSERT_TRUE(flip_object(object, rig.fc, word, bit))
            << kStateObjects.at(object) << " word " << word << " of " << words;
        EXPECT_NE(state_digest(rig.fc, replica), base)
            << kStateObjects.at(object) << " word " << word << " bit " << bit;
        ASSERT_TRUE(flip_object(object, rig.fc, word, bit));
        ASSERT_EQ(state_digest(rig.fc, replica), base)
            << kStateObjects.at(object) << " word " << word << " bit " << bit;
      }
    }
    EXPECT_FALSE(flip_object(object, rig.fc, words, 0U));
  }
}

// The golden digest: every registered scalar set to a value fixed by its byte offset in the
// flight computer, hashed to a pinned value. It changes when a field list changes (a field
// added, dropped or moved, or its type changed) or the layout does, never with the
// configuration or the flight: update it deliberately, with the registry and the pinned sizes
// (docs/fdir.md section 5.3). Pinned for the CI toolchain, as the sizes are (replica.cpp).
TEST(ReplicaDigest, GoldenDigestPinsTheFieldLists) {
#if !(defined(__x86_64__) && defined(__GLIBCXX__))
  GTEST_SKIP() << "the golden digest is pinned for x86-64 with libstdc++";
#endif
  Rig rig;
  for (std::size_t object = 0; object < kStateObjects.size(); ++object) {
    fill_object(object, rig.fc);
  }
  ReplicaState r;
  r.last_stamp_seq = 1;
  r.last_control_seq = 2;
  r.isolated_mask = 4;
  r.seq_counts = {1, 2, 3, 4, 5, 6, 7};
  EXPECT_EQ(state_digest(rig.fc, r), 0xAF770D66774EAE03ULL)
      << "a digest field list changed: if on purpose, pin the new value here";
}

TEST(ReplicaDigest, ReplicaStateIsCovered) {
  const Rig rig;
  ReplicaState r;
  const std::uint64_t base = state_digest(rig.fc, r);
  r.last_stamp_seq = 1;
  EXPECT_NE(state_digest(rig.fc, r), base);
  r = ReplicaState{};
  r.isolated_mask = 4;
  EXPECT_NE(state_digest(rig.fc, r), base);
  r = ReplicaState{};
  r.seq_counts.at(6) = 1;
  EXPECT_NE(state_digest(rig.fc, r), base);
}

TEST(ReplicaDigest, InjectionRegions) {
  Rig rig;
  EXPECT_EQ(region_words(rig.fc, msgs::InjectRegion::kNavState), 20U);
  EXPECT_EQ(region_words(rig.fc, msgs::InjectRegion::kNavCovariance), 361U);
  for (const msgs::InjectRegion r :
       {msgs::InjectRegion::kBackupEstimator, msgs::InjectRegion::kController,
        msgs::InjectRegion::kGuidance}) {
    EXPECT_GT(region_words(rig.fc, r), 0U);
  }
  const ReplicaState replica;
  const std::uint64_t base = state_digest(rig.fc, replica);
  ASSERT_TRUE(flip_region(rig.fc, msgs::InjectRegion::kNavCovariance, 360, 3));
  EXPECT_NE(state_digest(rig.fc, replica), base);
  ASSERT_TRUE(flip_region(rig.fc, msgs::InjectRegion::kNavCovariance, 360, 3));
  EXPECT_EQ(state_digest(rig.fc, replica), base);
  EXPECT_FALSE(flip_region(rig.fc, msgs::InjectRegion::kNavState, 20, 0));
}

// The X3 cases' targets resolve by name, through the field's address (sil_triplex.py asks
// hs-fsw --region-word): a layout change moves the word, never the field flipped.
TEST(ReplicaDigest, NamedRegionFieldsResolveToTheirWords) {
  Rig rig;
  EXPECT_EQ(region_word(rig.fc, msgs::InjectRegion::kNavState, "x.p.x"), 0U);
  EXPECT_EQ(region_word(rig.fc, msgs::InjectRegion::kNavCovariance, "p.0.0"), 0U);
  EXPECT_EQ(region_word(rig.fc, msgs::InjectRegion::kController, "vertical.integral"), 0U);
  const auto pad_x = region_word(rig.fc, msgs::InjectRegion::kGuidance, "land_at.pad.x");
  ASSERT_TRUE(pad_x.has_value());
  const ReplicaState r;
  const std::uint64_t before = state_digest(rig.fc, r);
  ASSERT_TRUE(flip_region(rig.fc, msgs::InjectRegion::kGuidance,
                          static_cast<std::uint32_t>(*pad_x), 52));
  EXPECT_NE(state_digest(rig.fc, r), before);
  const auto axis = region_word(rig.fc, msgs::InjectRegion::kBackupEstimator, "axis_x.p");
  ASSERT_TRUE(axis.has_value());
  EXPECT_EQ(region_word(rig.fc, msgs::InjectRegion::kGuidance, "no.such.field"), std::nullopt);
  EXPECT_EQ(region_word(rig.fc, msgs::InjectRegion::kNavState, "land_at.pad.x"), std::nullopt);
}

// The self-halt check: setting every exponent bit of a covered double makes it non-finite.
TEST(ReplicaDigest, NonFiniteStateIsDetected) {
  Rig rig;
  ASSERT_TRUE(state_finite(rig.fc));
  ASSERT_EQ(object_words(kPropellant, rig.fc), 1U);
  const auto bits = std::bit_cast<std::uint64_t>(rig.fc.mass_kg());
  for (unsigned bit = 52; bit <= 62; ++bit) {
    if ((bits >> bit & 1U) == 0U) {
      ASSERT_TRUE(flip_object(kPropellant, rig.fc, 0, bit));
    }
  }
  EXPECT_FALSE(std::isfinite(rig.fc.mass_kg()));
  EXPECT_FALSE(state_finite(rig.fc));
}

// ---------------------------------------------------------------- the voter protocol

constexpr std::uint8_t kChannel = 1;  // B

template <typename Msg>
std::vector<std::uint8_t> encode(const Msg& msg, std::uint16_t seq = 0) {
  msgs::PacketMeta meta{};
  meta.seq_count = seq;
  const typename Msg::Buffer buf = msgs::encode(msg, meta);
  return {buf.begin(), buf.end()};
}

msgs::CommandStamp plan_stamp(std::uint32_t seq, msgs::StampKind kind, std::uint64_t tick) {
  msgs::CommandStamp s{};
  s.stamp_seq = seq;
  s.kind = kind;
  s.plan_due_tick = tick;
  s.apply_tick = tick;
  return s;
}

struct LinkRig {
  FakeClock clock;
  FakeTransport transport{clock};
  ReplicaLink link{kChannel};
  Rig rig;

  bool deliver(Link l, const std::vector<std::uint8_t>& bytes, std::uint64_t tick = 0) {
    return link.handle(l, bytes, transport, tick, tick * 1000U);
  }
};

TEST(ReplicaLink, StampsAreAckedOnceAppliedAtTheirTickAndDeduplicated) {
  LinkRig r;
  msgs::Command cmd{};
  cmd.cmd_seq = 7;
  cmd.opcode = msgs::CommandOpcode::kArm;
  const msgs::Command::Buffer uplink = msgs::encode(cmd, msgs::PacketMeta{});
  msgs::CommandStamp s{};
  s.stamp_seq = 1;
  s.kind = msgs::StampKind::kCommand;
  s.apply_tick = 30;
  s.command_length = static_cast<std::uint16_t>(uplink.size());
  std::ranges::copy(uplink, s.command_bytes.begin());

  ASSERT_TRUE(r.deliver(Link::kLockstep, encode(s)));
  ASSERT_TRUE(r.deliver(Link::kLockstep, encode(s)));  // A retransmission: acked again.
  EXPECT_EQ(r.transport.count(msgs::CommandStampAck::kApid), 2U);
  const std::optional<msgs::CommandStampAck> ack = r.transport.last<msgs::CommandStampAck>();
  ASSERT_TRUE(ack.has_value());
  EXPECT_EQ(ack->stamp_seq, 1U);
  EXPECT_EQ(ack->channel, msgs::ChannelId::kB);

  EXPECT_EQ(r.link.begin_cycle(20, r.rig.fc, false), ReplicaLink::Action::kNone);
  EXPECT_EQ(r.link.due_commands(), 0U);
  EXPECT_EQ(r.link.state().last_stamp_seq, 0U);
  EXPECT_EQ(r.link.begin_cycle(30, r.rig.fc, false), ReplicaLink::Action::kNone);
  ASSERT_EQ(r.link.due_commands(), 1U);
  const std::span<const std::uint8_t> due = r.link.due_command(0);
  EXPECT_TRUE(std::ranges::equal(due, uplink));
  EXPECT_EQ(r.link.state().last_stamp_seq, 1U);
  // Applied once: a late retransmission is acked but not applied again.
  ASSERT_TRUE(r.deliver(Link::kLockstep, encode(s)));
  EXPECT_EQ(r.transport.count(msgs::CommandStampAck::kApid), 3U);
  (void)r.link.begin_cycle(40, r.rig.fc, false);
  EXPECT_EQ(r.link.due_commands(), 0U);
}

TEST(ReplicaLink, StampsApplyInSequenceOrder) {
  LinkRig r;
  for (const std::uint32_t seq : {3U, 1U, 2U}) {
    msgs::CommandStamp s{};
    s.stamp_seq = seq;
    s.kind = msgs::StampKind::kCommand;
    s.apply_tick = 10;
    s.command_length = 1;
    s.command_bytes.at(0) = static_cast<std::uint8_t>(seq);
    ASSERT_TRUE(r.deliver(Link::kLockstep, encode(s)));
  }
  (void)r.link.begin_cycle(10, r.rig.fc, false);
  ASSERT_EQ(r.link.due_commands(), 3U);
  for (std::size_t i = 0; i < 3; ++i) {
    EXPECT_EQ(r.link.due_command(i).front(), i + 1);
  }
  EXPECT_EQ(r.link.state().last_stamp_seq, 3U);
}

TEST(ReplicaLink, PlanStampsAreConsumedAtTheirHandoffTick) {
  LinkRig r;
  ASSERT_TRUE(r.deliver(Link::kLockstep, encode(plan_stamp(1, msgs::StampKind::kPlanTake, 50))));
  ASSERT_TRUE(r.deliver(Link::kLockstep, encode(plan_stamp(2, msgs::StampKind::kPlanLate, 90))));
  (void)r.link.begin_cycle(50, r.rig.fc, true);
  EXPECT_EQ(r.link.state().last_stamp_seq, 1U);
  EXPECT_EQ(r.link.due_commands(), 0U);
  (void)r.link.begin_cycle(90, r.rig.fc, true);
  EXPECT_EQ(r.link.state().last_stamp_seq, 2U);
}

TEST(ReplicaLink, ControlRaisesChannelIsolatedAtItsTick) {
  LinkRig r;
  msgs::ReplicaControl c{};
  c.control_seq = 1;
  c.channel = msgs::ChannelId::kB;
  c.role = msgs::ReplicaRole::kLive;
  c.isolated_mask = 0b001;
  c.isolated_apply_tick = 20;
  msgs::ReplicaControl other = c;
  other.channel = msgs::ChannelId::kC;
  ASSERT_TRUE(r.deliver(Link::kLockstep, encode(other)));  // Not ours: neither acked nor held.
  EXPECT_EQ(r.transport.count(msgs::ReplicaControlAck::kApid), 0U);
  ASSERT_TRUE(r.deliver(Link::kLockstep, encode(c)));
  ASSERT_TRUE(r.deliver(Link::kLockstep, encode(c)));
  EXPECT_EQ(r.transport.count(msgs::ReplicaControlAck::kApid), 2U);

  (void)r.link.begin_cycle(10, r.rig.fc, false);
  EXPECT_FALSE(r.rig.fc.faults().active(msgs::FaultCode::kChannelIsolated));
  EXPECT_EQ(r.link.state().isolated_mask, 0U);
  (void)r.link.begin_cycle(20, r.rig.fc, false);
  EXPECT_TRUE(r.rig.fc.faults().active(msgs::FaultCode::kChannelIsolated));
  EXPECT_EQ(r.link.state().isolated_mask, 0b001U);
  EXPECT_EQ(r.link.state().last_control_seq, 1U);
}

TEST(ReplicaLink, TestPortInjections) {
  LinkRig r;
  msgs::ReplicaInjectFault f{};
  f.inject_seq = 1;
  f.kind = msgs::InjectKind::kBitFlip;
  f.apply_tick = 10;
  f.region = msgs::InjectRegion::kNavCovariance;
  f.word_index = 0;
  f.bit = 62;
  // Only the test port takes injections.
  EXPECT_FALSE(r.deliver(Link::kLockstep, encode(f)));
  const ReplicaState none;
  const std::uint64_t before = state_digest(r.rig.fc, none);
  (void)r.link.begin_cycle(10, r.rig.fc, false);
  EXPECT_EQ(state_digest(r.rig.fc, none), before);

  f.apply_tick = 20;
  ASSERT_TRUE(r.deliver(Link::kTest, encode(f)));
  ASSERT_TRUE(r.deliver(Link::kTest, encode(f)));  // A repeat arms nothing more.
  EXPECT_EQ(r.link.begin_cycle(20, r.rig.fc, false), ReplicaLink::Action::kNone);
  EXPECT_NE(state_digest(r.rig.fc, none), before);
  (void)r.link.begin_cycle(30, r.rig.fc, false);

  msgs::ReplicaInjectFault hang{};
  hang.inject_seq = 2;
  hang.kind = msgs::InjectKind::kHang;
  hang.apply_tick = 40;
  ASSERT_TRUE(r.deliver(Link::kTest, encode(hang)));
  msgs::ReplicaInjectFault crash = hang;
  crash.inject_seq = 3;
  crash.kind = msgs::InjectKind::kCrash;
  crash.apply_tick = 50;
  ASSERT_TRUE(r.deliver(Link::kTest, encode(crash)));
  EXPECT_EQ(r.link.begin_cycle(40, r.rig.fc, false), ReplicaLink::Action::kHang);
  EXPECT_EQ(r.link.begin_cycle(50, r.rig.fc, false), ReplicaLink::Action::kCrash);
}

TEST(ReplicaLink, StatusCarriesTheDigestAndNonFiniteHalts) {
  LinkRig r;
  Plant plant(r.rig.vehicle, PlantOptions{});
  (void)r.link.begin_cycle(0, r.rig.fc, false);
  const msgs::ActuatorCommand cmd = r.rig.fc.step(plant.sense(), plant.meta());
  const std::array<std::uint16_t, 7> seq{1, 2, 3, 4, 5, 6, 7};
  ASSERT_TRUE(r.link.end_cycle(cmd, r.rig.fc, plant.meta(), 10, 123, 0, 0, seq));
  msgs::ReplicaStatus status{};
  msgs::PacketMeta meta{};
  ASSERT_EQ(msgs::decode(r.link.status(), status, meta), msgs::DecodeError::kOk);
  EXPECT_EQ(status.channel, msgs::ChannelId::kB);
  EXPECT_EQ(status.state_digest, r.link.last_digest());
  EXPECT_EQ(status.exec_time_us, 123U);
  EXPECT_EQ(r.link.state().seq_counts, seq);
  EXPECT_EQ(status.state_digest, state_digest(r.rig.fc, r.link.state()));

  msgs::ActuatorCommand bad = cmd;
  bad.throttle = std::numeric_limits<decltype(bad.throttle)>::quiet_NaN();
  EXPECT_FALSE(r.link.end_cycle(bad, r.rig.fc, plant.meta(), 10, 0, 0, 0, seq));
}

}  // namespace
}  // namespace hoverslam
