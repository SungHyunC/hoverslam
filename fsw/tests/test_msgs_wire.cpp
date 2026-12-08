#include <array>
#include <cstdint>
#include <string_view>

#include <gtest/gtest.h>

#include "hoverslam/msgs/messages.hpp"

namespace {

namespace msgs = hoverslam::msgs;

TEST(Wire, CrcCatalogueCheckValue) {
  constexpr std::string_view kCheck = "123456789";
  std::array<std::uint8_t, kCheck.size()> data{};
  for (std::size_t i = 0; i < kCheck.size(); ++i) {
    data.at(i) = static_cast<std::uint8_t>(kCheck[i]);
  }
  EXPECT_EQ(msgs::wire::crc16_ccitt_false(data), 0x29B1);
}

TEST(Wire, HeaderLayout) {
  const msgs::Command cmd{.cmd_seq = 7,
                          .opcode = msgs::CommandOpcode::kLaunch,
                          .target_altitude_m = 20.0F,
                          .hover_duration_s = 10.0F};
  const auto bytes = msgs::encode(cmd, {.seq_count = 0x3FFF, .tick = 1, .met_us = 1000});
  // version 0, type TC, secondary header present, APID 0x180.
  EXPECT_EQ(bytes[0], 0x19);
  EXPECT_EQ(bytes[1], 0x80);
  // Unsegmented, sequence count 0x3FFF.
  EXPECT_EQ(bytes[2], 0xFF);
  EXPECT_EQ(bytes[3], 0xFF);
  // Data length = packet size - 7.
  EXPECT_EQ((bytes[4] << 8) | bytes[5], static_cast<int>(msgs::Command::kPacketSize - 7));
  // cmd_seq big-endian right after the 22-byte header.
  EXPECT_EQ(bytes[msgs::kHeaderSize + 3], 7);
}

TEST(Wire, BadEnumIsRejected) {
  auto bytes = msgs::encode(msgs::Command{}, {});
  bytes[msgs::kHeaderSize + 4] = 0xEE;  // opcode
  msgs::wire::write_crc(bytes);
  msgs::Command cmd{};
  msgs::PacketMeta meta{};
  EXPECT_EQ(msgs::decode(bytes, cmd, meta), msgs::DecodeError::kBadEnum);
}

// TelemetryEvent is enum_decode = "open" (docs/icd.md section 7): an undefined
// code from a newer sender decodes, keeps its raw value and re-encodes as is.
TEST(Wire, OpenMessageKeepsOutOfRangeEnum) {
  const msgs::TelemetryEvent sent{.event_id = 4,
                                  .kind = msgs::EventKind::kInfo,
                                  .code = msgs::InfoCode::kImuDegraded,
                                  .value = 1.5F};
  for (const std::uint32_t raw : {12U, 255U, 0xFFFFFFFFU}) {
    auto bytes = msgs::encode(sent, {});
    const std::size_t at = bytes.size() - msgs::kCrcSize - 4 - 4;  // code before value
    msgs::wire::put<std::uint32_t>(bytes, at, raw);
    msgs::wire::write_crc(bytes);
    msgs::TelemetryEvent e{};
    msgs::PacketMeta meta{};
    ASSERT_EQ(msgs::decode(bytes, e, meta), msgs::DecodeError::kOk) << raw;
    EXPECT_EQ(static_cast<std::uint32_t>(e.code), raw);
    EXPECT_FALSE(msgs::is_valid(e.code));
    EXPECT_EQ(msgs::to_string(e.code), "UNKNOWN");
    EXPECT_EQ(e.event_id, 4U);
    EXPECT_EQ(e.kind, msgs::EventKind::kInfo);
    EXPECT_FLOAT_EQ(e.value, 1.5F);
    EXPECT_EQ(msgs::encode(e, {}), bytes);
  }
}

// Command and the lockstep messages stay strict.
TEST(Wire, StrictMessagesRejectOutOfRangeEnum) {
  auto act = msgs::encode(msgs::ActuatorCommand{}, {});
  act[act.size() - msgs::kCrcSize - 1] = 0xEE;  // mode, the last field
  msgs::wire::write_crc(act);
  msgs::ActuatorCommand a{};
  msgs::PacketMeta meta{};
  EXPECT_EQ(msgs::decode(act, a, meta), msgs::DecodeError::kBadEnum);
  for (const int raw : {6, 0x7F, 0xFF}) {
    auto bytes = msgs::encode(msgs::Command{}, {});
    bytes[msgs::kHeaderSize + 4] = static_cast<std::uint8_t>(raw);  // opcode
    msgs::wire::write_crc(bytes);
    msgs::Command cmd{};
    EXPECT_EQ(msgs::decode(bytes, cmd, meta), msgs::DecodeError::kBadEnum) << raw;
  }
}

TEST(Wire, BadBoolIsRejected) {
  auto bytes = msgs::encode(msgs::TruthState{}, {});
  bytes[bytes.size() - msgs::kCrcSize - 1] = 2;  // ground_contact
  msgs::wire::write_crc(bytes);
  msgs::TruthState truth{};
  msgs::PacketMeta meta{};
  EXPECT_EQ(msgs::decode(bytes, truth, meta), msgs::DecodeError::kBadBool);
}

TEST(Wire, WrongApidIsRejected) {
  auto bytes = msgs::encode(msgs::Command{}, {});
  bytes[1] ^= 0x01U;
  msgs::wire::write_crc(bytes);
  msgs::Command cmd{};
  msgs::PacketMeta meta{};
  EXPECT_EQ(msgs::decode(bytes, cmd, meta), msgs::DecodeError::kWrongApid);
}

}  // namespace
