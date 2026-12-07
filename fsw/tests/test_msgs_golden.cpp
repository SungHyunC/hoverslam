// Cross-language golden tests: generated/golden_vectors.hpp holds bytes from
// msggen's reference encoder; crates/hs-msgs/tests/golden.rs checks the same
// bytes against the generated Rust codec.

#include <array>
#include <cstddef>
#include <cstdint>
#include <span>
#include <tuple>

#include <gtest/gtest.h>

#include "generated/golden_vectors.hpp"
#include "hoverslam/msgs/messages.hpp"

namespace {

namespace msgs = hoverslam::msgs;

template <typename Tuple>
struct TupleToTypes;
template <typename... Ts>
struct TupleToTypes<std::tuple<Ts...>> {
  using type = ::testing::Types<Ts...>;
};

template <typename G>
class GoldenTest : public ::testing::Test {};

struct GoldenNames {
  template <typename G>
  static std::string GetName(int /*index*/) {
    return std::string(G::Message::kName);
  }
};

TYPED_TEST_SUITE(GoldenTest, TupleToTypes<msgs::golden::AllGoldens>::type, GoldenNames);

TYPED_TEST(GoldenTest, EncodeMatchesGoldenBytes) {
  using G = TypeParam;
  const auto bytes = msgs::encode(G::sample(), G::kMeta);
  EXPECT_EQ(bytes, G::kBytes);
}

TYPED_TEST(GoldenTest, DecodeMatchesGoldenSample) {
  using G = TypeParam;
  typename G::Message msg{};
  msgs::PacketMeta meta{};
  ASSERT_EQ(msgs::decode(G::kBytes, msg, meta), msgs::DecodeError::kOk);
  EXPECT_TRUE(msg == G::sample());
  EXPECT_EQ(meta, G::kMeta);
  EXPECT_EQ(msgs::peek_apid(G::kBytes), G::Message::kApid);
}

TYPED_TEST(GoldenTest, EveryBitFlipAfterHeaderIsDetected) {
  using G = TypeParam;
  auto corrupt = G::kBytes;
  for (std::size_t i = msgs::kHeaderSize; i < corrupt.size(); ++i) {
    for (unsigned bit = 0; bit < 8; ++bit) {
      corrupt.at(i) = static_cast<std::uint8_t>(corrupt.at(i) ^ (1U << bit));
      typename G::Message msg{};
      msgs::PacketMeta meta{};
      ASSERT_EQ(msgs::decode(corrupt, msg, meta), msgs::DecodeError::kBadCrc)
          << "byte " << i << " bit " << bit;
      corrupt.at(i) = G::kBytes.at(i);
    }
  }
}

TYPED_TEST(GoldenTest, WrongSizeIsRejected) {
  using G = TypeParam;
  typename G::Message msg{};
  msgs::PacketMeta meta{};
  const std::span<const std::uint8_t> all(G::kBytes);
  EXPECT_EQ(msgs::decode(all.first(all.size() - 1), msg, meta), msgs::DecodeError::kWrongSize);
}

// The whole codec is constexpr: prove a round trip at compile time.
static_assert([] {
  using G = msgs::golden::CommandGolden;
  return msgs::encode(G::sample(), G::kMeta) == G::kBytes;
}());

}  // namespace
