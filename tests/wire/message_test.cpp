#include "fixtures.hpp"
#include "values.hpp"

#include "sdrstream/wire/wire.hpp"

#include <gtest/gtest.h>

#include <complex>
#include <cstring>
#include <vector>

namespace sdrstream::wire {
namespace {

using testing::gold;

// The items GNU Radio sent: (k + j(k + 4)) for k in 0..3.
std::string golden_items() {
  std::vector<std::complex<float>> items;
  for (int k = 0; k < 4; ++k) {
    items.emplace_back(static_cast<float>(k), static_cast<float>(k + 4));
  }
  return std::string(reinterpret_cast<const char *>(items.data()),
                     items.size() * sizeof(items[0]));
}

std::vector<Tag> golden_tags() {
  return {{0, "rx_time", tuple({U(5), D(0.5)})}, {2, "rx_freq", D(1.0e9)}};
}

TEST(Message, DecodeGnuRadioWithTags) {
  const std::string bytes = gold("msg_tags");
  Message m = decode_message(bytes, true);
  EXPECT_EQ(m.offset, 0u);
  EXPECT_EQ(m.items, golden_items());
  auto want = golden_tags();
  ASSERT_EQ(m.tags.size(), want.size());
  for (size_t i = 0; i < want.size(); ++i) {
    EXPECT_EQ(m.tags[i].offset, want[i].offset);
    EXPECT_EQ(m.tags[i].key, want[i].key);
    EXPECT_PRED2(same, m.tags[i].value, want[i].value);
  }
  EXPECT_EQ(m.items.data(), bytes.data() + bytes.size() - m.items.size());
}

TEST(Message, EncodeMatchesGnuRadio) {
  auto tags = golden_tags();
  EXPECT_EQ(encode_message(0, tags, golden_items(), true), gold("msg_tags"));
  EXPECT_EQ(encode_message(0, {}, golden_items(), true), gold("msg_notags"));
  EXPECT_EQ(encode_message(0, tags, golden_items(), false), gold("msg_raw"));
}

TEST(Message, SquelchTagsMatchGnuRadio) {
  const std::vector<Tag> tags = {{1, std::string(SQUELCH_SOB), Nil()},
                                 {3, std::string(SQUELCH_EOB), Nil()}};
  EXPECT_EQ(encode_message(0, tags, golden_items(), true), gold("msg_squelch"));
  const Message m = decode_message(gold("msg_squelch"), true);
  ASSERT_EQ(m.tags.size(), 2u);
  for (size_t i = 0; i < tags.size(); ++i) {
    EXPECT_EQ(m.tags[i].offset, tags[i].offset);
    EXPECT_EQ(m.tags[i].key, tags[i].key);
    EXPECT_TRUE(m.tags[i].value.has_nil());
  }
}

TEST(Message, DecodeWithoutHeader) {
  Message m = decode_message(gold("msg_raw"), false);
  EXPECT_EQ(m.offset, 0u);
  EXPECT_TRUE(m.tags.empty());
  EXPECT_EQ(m.items, golden_items());
}

TEST(Message, RoundTripTagsWithoutItems) {
  std::vector<Tag> tags = {
      {1000, std::string(RX_ERROR),
       dict({{"kind", S("overflow")}, {"time", time_value(2000000000)}})},
      {1000, std::string(MARKER), U(42)},
  };
  std::string bytes = encode_message(1000, tags, "", true);
  Message m = decode_message(bytes, true);
  EXPECT_EQ(m.offset, 1000u);
  EXPECT_TRUE(m.items.empty());
  ASSERT_EQ(m.tags.size(), 2u);
  EXPECT_EQ(m.tags[0].key, "rx_error");
  EXPECT_PRED2(same, m.tags[0].value, tags[0].value);
  EXPECT_EQ(m.tags[1].offset, 1000u);
  EXPECT_PRED2(same, m.tags[1].value, U(42));
}

TEST(Message, HeaderIsLittleEndian) {
  std::string bytes = encode_message(0x0102030405060708, {}, "ab", true);
  ASSERT_EQ(bytes.size(), 21u);
  EXPECT_EQ(bytes.substr(0, 3), std::string("\xf0\x5f\x01", 3));
  EXPECT_EQ(bytes.substr(3, 8),
            std::string("\x08\x07\x06\x05\x04\x03\x02\x01"));
  EXPECT_EQ(bytes.substr(11, 8), std::string(8, '\0'));
  EXPECT_EQ(bytes.substr(19), "ab");
}

TEST(Message, Malformed) {
  std::string good = gold("msg_tags");
  EXPECT_THROW(decode_message(good.substr(0, 18), true), std::invalid_argument);
  std::string bad_magic = good;
  bad_magic[0] = 0;
  EXPECT_THROW(decode_message(bad_magic, true), std::invalid_argument);
  std::string bad_version = good;
  bad_version[2] = 2;
  EXPECT_THROW(decode_message(bad_version, true), std::invalid_argument);
  std::string too_many = good;
  too_many[11] = 0x7f;
  EXPECT_THROW(decode_message(too_many, true), std::invalid_argument);
  // The header says two tags; cut into the second.
  EXPECT_THROW(decode_message(good.substr(0, 60), true), std::invalid_argument);
  std::string bad_key = encode_message(0, {}, "", true);
  bad_key[11] = 1;
  bad_key += std::string(8, '\0') + testing::unhex("030000000100") +
             testing::unhex("01");
  EXPECT_THROW(decode_message(bad_key, true), std::invalid_argument);
}

} // namespace
} // namespace sdrstream::wire
