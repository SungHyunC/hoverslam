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
  const msgs::Command cmd{.cmd_seq = 7, .opcode = msgs::CommandOpcode::kLaunch,
                          .target_altitude_m = 20.0F, .hover_duration_s = 10.0F};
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
