#include "values.hpp"

#include "sdrstream/wire/wire.hpp"

#include <gtest/gtest.h>
#include <zstd.h>

#include <cmath>
#include <complex>
#include <random>
#include <string>
#include <vector>

namespace sdrstream::wire {
namespace {

v1::Compression zstd(int level = 0) {
  v1::Compression c;
  c.set_codec(v1::Compression::ZSTD);
  c.set_level(level);
  return c;
}

// n samples of a tone with a little noise, in format.
std::string tone(v1::SampleFormat format, size_t n) {
  std::mt19937 rng(7);
  std::normal_distribution<float> noise(0.0f, 0.01f);
  std::vector<std::complex<float>> cf(n);
  for (size_t k = 0; k < n; ++k) {
    float ph = 0.05f * static_cast<float>(k);
    cf[k] = {0.5f * std::cos(ph) + noise(rng),
             0.5f * std::sin(ph) + noise(rng)};
  }
  std::string out(n * sample_size(format), '\0');
  convert(v1::CF32, cf.data(), format, out.data(), n);
  return out;
}

std::vector<Tag> some_tags(uint64_t at) {
  return {{at, std::string(RX_TIME), time_value(1500000000)},
          {at, std::string(RX_FREQ), D(1.09e9)},
          {at + 3, std::string(MARKER), U(9)}};
}

void expect_same_message(const Message &got, const Message &want) {
  EXPECT_EQ(got.offset, want.offset);
  EXPECT_EQ(got.items, want.items);
  ASSERT_EQ(got.tags.size(), want.tags.size());
  for (size_t i = 0; i < want.tags.size(); ++i) {
    EXPECT_EQ(got.tags[i].offset, want.tags[i].offset);
    EXPECT_EQ(got.tags[i].key, want.tags[i].key);
    EXPECT_PRED2(same, got.tags[i].value, want.tags[i].value);
  }
}

TEST(Compression, Resolve) {
  v1::Compression none = resolve_compression({});
  EXPECT_EQ(none.codec(), v1::Compression::NONE);
  EXPECT_FALSE(compressed(none));
  v1::Compression def = resolve_compression(zstd());
  EXPECT_EQ(def.codec(), v1::Compression::ZSTD);
  EXPECT_EQ(def.level(), ZSTD_DEFAULT_LEVEL);
  EXPECT_TRUE(compressed(def));
  EXPECT_EQ(resolve_compression(zstd(19)).level(), 19);
  EXPECT_EQ(resolve_compression(zstd(-5)).level(), -5);
  EXPECT_THROW(resolve_compression(zstd(ZSTD_maxCLevel() + 1)),
               std::invalid_argument);
  EXPECT_THROW(resolve_compression(zstd(ZSTD_minCLevel() - 1)),
               std::invalid_argument);
  v1::Compression level_only;
  level_only.set_level(3);
  EXPECT_THROW(resolve_compression(level_only), std::invalid_argument);
  v1::Compression unknown;
  unknown.set_codec(static_cast<v1::Compression::Codec>(99));
  EXPECT_THROW(resolve_compression(unknown), std::invalid_argument);
  EXPECT_THROW(Codec{unknown}, std::invalid_argument);
}

TEST(Compression, Parse) {
  EXPECT_EQ(parse_compression("none").codec(), v1::Compression::NONE);
  EXPECT_EQ(parse_compression("zstd").level(), ZSTD_DEFAULT_LEVEL);
  EXPECT_EQ(parse_compression("zstd:9").level(), 9);
  EXPECT_EQ(parse_compression("zstd:-3").level(), -3);
  for (const char *bad : {"", "gzip", "none:1", "zstd:", "zstd:x", "zstd:3x",
                          "zstd:0", "zstd:99999999999", "zstd:1000"}) {
    EXPECT_THROW(parse_compression(bad), std::invalid_argument) << bad;
  }
  EXPECT_EQ(compression_name(parse_compression("none")), "none");
  EXPECT_EQ(compression_name({}), "none");
  EXPECT_EQ(compression_name(parse_compression("zstd")), "zstd:1");
  EXPECT_EQ(compression_name(parse_compression("zstd:-3")), "zstd:-3");
}

TEST(Compression, NonePassesThrough) {
  Codec codec;
  EXPECT_FALSE(codec.enabled());
  EXPECT_EQ(codec.compression().codec(), v1::Compression::NONE);
  const std::string msg = encode_message(5, some_tags(5), "abcd", true);
  EXPECT_EQ(codec.compress(msg).data(), msg.data());
  EXPECT_EQ(codec.decompress(msg).data(), msg.data());
  std::string out(msg.size(), '\0');
  codec.decompress(msg, out.data(), out.size());
  EXPECT_EQ(out, msg);
  EXPECT_THROW(codec.decompress(msg, out.data(), out.size() - 1),
               std::invalid_argument);
}

class CompressFormat : public ::testing::TestWithParam<v1::SampleFormat> {};

TEST_P(CompressFormat, RoundTrip) {
  const v1::SampleFormat format = GetParam();
  const std::string items = tone(format, 4096);
  Codec tx(zstd());
  Codec rx(zstd());
  for (bool with_header : {true, false}) {
    for (bool with_items : {true, false}) {
      const std::string_view body = with_items ? items : std::string_view();
      const auto tags = with_header ? some_tags(1000) : std::vector<Tag>{};
      const std::string msg = encode_message(1000, tags, body, with_header);
      const std::string frame(tx.compress(msg));
      EXPECT_EQ(Codec::content_size(frame), msg.size());
      EXPECT_NE(frame, msg);
      const std::string_view back = rx.decompress(frame);
      ASSERT_EQ(back, msg);
      expect_same_message(decode_message(back, with_header),
                          decode_message(msg, with_header));
      std::string out(msg.size(), '\0');
      rx.decompress(frame, out.data(), out.size());
      EXPECT_EQ(out, msg);
    }
  }
}

INSTANTIATE_TEST_SUITE_P(Formats, CompressFormat,
                         ::testing::Values(v1::CF32, v1::CS16, v1::CS8,
                                           v1::CU8));

TEST(Compression, CompressesARedundantSignal) {
  Codec codec(zstd());
  const std::string msg(65536, '\x7f');
  EXPECT_LT(codec.compress(msg).size(), msg.size() / 100);
}

TEST(Compression, EmptyMessage) {
  Codec codec(zstd());
  const std::string frame(codec.compress(""));
  EXPECT_FALSE(frame.empty());
  EXPECT_EQ(Codec::content_size(frame), 0u);
  EXPECT_TRUE(codec.decompress(frame).empty());
}

TEST(Compression, FramesAreIndependent) {
  Codec tx(zstd(3));
  std::vector<std::string> msgs;
  std::vector<std::string> frames;
  for (uint64_t k = 0; k < 4; ++k) {
    msgs.push_back(
        encode_message(k * 512, some_tags(k * 512), tone(v1::CS16, 512), true));
    frames.emplace_back(tx.compress(msgs.back()));
  }
  // Each frame alone, in any order, by a codec that saw no other frame.
  for (size_t k : {3u, 1u, 0u, 2u}) {
    Codec rx(zstd());
    EXPECT_EQ(rx.decompress(frames[k]), msgs[k]);
  }
  // A decoder that skipped frames still decodes the later ones.
  Codec rx(zstd());
  EXPECT_EQ(rx.decompress(frames[0]), msgs[0]);
  EXPECT_EQ(rx.decompress(frames[3]), msgs[3]);
  // The level only changes the encoder; any decoder reads any frame.
  Codec other(zstd(1));
  EXPECT_EQ(other.decompress(frames[2]), msgs[2]);
}

TEST(Compression, Move) {
  Codec a(zstd(2));
  const std::string msg = tone(v1::CU8, 1024);
  const std::string frame(a.compress(msg));
  Codec b(std::move(a));
  EXPECT_EQ(b.compression().level(), 2);
  EXPECT_EQ(b.decompress(frame), msg);
  Codec c;
  c = std::move(b);
  EXPECT_TRUE(c.enabled());
  EXPECT_EQ(c.decompress(frame), msg);
}

TEST(Compression, RejectsMalformedFrames) {
  Codec codec(zstd());
  const std::string msg =
      encode_message(0, some_tags(0), tone(v1::CF32, 2048), true);
  const std::string frame(codec.compress(msg));
  Codec rx(zstd());
  EXPECT_THROW(rx.decompress(""), std::invalid_argument);
  EXPECT_THROW(rx.decompress("not a zstd frame at all"), std::invalid_argument);
  EXPECT_THROW(rx.decompress(msg), std::invalid_argument);
  EXPECT_THROW(rx.decompress(frame.substr(0, frame.size() - 1)),
               std::invalid_argument);
  EXPECT_THROW(rx.decompress(frame.substr(0, frame.size() / 2)),
               std::invalid_argument);
  EXPECT_THROW(rx.decompress(frame.substr(0, 3)), std::invalid_argument);
  EXPECT_THROW(rx.decompress(frame + frame), std::invalid_argument);
  EXPECT_THROW(rx.decompress(frame + "x"), std::invalid_argument);
  std::string out(msg.size() + 1, '\0');
  EXPECT_THROW(rx.decompress(frame, out.data(), out.size()),
               std::invalid_argument);
  // The codec still works after rejecting input.
  EXPECT_EQ(rx.decompress(frame), msg);
}

TEST(Compression, RejectsFramesWithoutContentSize) {
  const std::string msg = tone(v1::CS8, 1024);
  ZSTD_CCtx *cctx = ZSTD_createCCtx();
  ASSERT_NE(cctx, nullptr);
  ZSTD_CCtx_setParameter(cctx, ZSTD_c_contentSizeFlag, 0);
  std::string frame(ZSTD_compressBound(msg.size()), '\0');
  ZSTD_outBuffer out{frame.data(), frame.size(), 0};
  ZSTD_inBuffer in{msg.data(), msg.size(), 0};
  // Streamed without a pledged size, the frame has no content size.
  size_t rc = ZSTD_compressStream2(cctx, &out, &in, ZSTD_e_continue);
  ASSERT_FALSE(ZSTD_isError(rc));
  rc = ZSTD_compressStream2(cctx, &out, &in, ZSTD_e_end);
  ASSERT_EQ(rc, 0u);
  ZSTD_freeCCtx(cctx);
  frame.resize(out.pos);
  ASSERT_EQ(ZSTD_getFrameContentSize(frame.data(), frame.size()),
            ZSTD_CONTENTSIZE_UNKNOWN);
  Codec rx(zstd());
  EXPECT_THROW(rx.decompress(frame), std::invalid_argument);
}

TEST(Compression, RejectsOversizedFrames) {
  // A single-segment frame header claiming one byte over the bound, with
  // an 8-byte content size field.
  std::string frame("\x28\xb5\x2f\xfd\xe0", 5);
  uint64_t size = MAX_DECOMPRESSED_SIZE + 1;
  for (int i = 0; i < 8; ++i) {
    frame.push_back(static_cast<char>((size >> (8 * i)) & 0xff));
  }
  ASSERT_EQ(ZSTD_getFrameContentSize(frame.data(), frame.size()), size);
  EXPECT_THROW(Codec::content_size(frame), std::invalid_argument);
  Codec rx(zstd());
  EXPECT_THROW(rx.decompress(frame), std::invalid_argument);
}

} // namespace
} // namespace sdrstream::wire
