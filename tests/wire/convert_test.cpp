#include "sdrstream/wire/wire.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>
#include <vector>

namespace sdrstream::wire {
namespace {

template <typename T>
std::vector<T> from_cf32(v1::SampleFormat to, const std::vector<float> &in) {
  std::vector<T> out(in.size());
  convert(v1::CF32, in.data(), to, out.data(), in.size() / 2);
  return out;
}

template <typename T>
std::vector<float> to_cf32(v1::SampleFormat from, const std::vector<T> &in) {
  std::vector<float> out(in.size());
  convert(from, in.data(), v1::CF32, out.data(), in.size() / 2);
  return out;
}

TEST(Format, Sizes) {
  EXPECT_EQ(sample_size(v1::CF32), 8u);
  EXPECT_EQ(sample_size(v1::CS16), 4u);
  EXPECT_EQ(sample_size(v1::CS8), 2u);
  EXPECT_EQ(sample_size(v1::CU8), 2u);
  EXPECT_EQ(sample_size(v1::FORMAT_UNSPECIFIED), 0u);
}

TEST(Format, Sigmf) {
  EXPECT_EQ(sigmf_datatype(v1::CF32), "cf32_le");
  EXPECT_EQ(sigmf_datatype(v1::CS16), "ci16_le");
  EXPECT_EQ(sigmf_datatype(v1::CS8), "ci8");
  EXPECT_EQ(sigmf_datatype(v1::CU8), "cu8");
  EXPECT_EQ(sigmf_datatype(v1::FORMAT_UNSPECIFIED), "");
  for (auto f : {v1::CF32, v1::CS16, v1::CS8, v1::CU8}) {
    EXPECT_EQ(format_from_sigmf(sigmf_datatype(f)), f);
  }
  EXPECT_EQ(format_from_sigmf("rf32_le"), v1::FORMAT_UNSPECIFIED);
  EXPECT_EQ(format_from_sigmf(""), v1::FORMAT_UNSPECIFIED);
}

TEST(Convert, Cf32ToCs16) {
  float nan = std::numeric_limits<float>::quiet_NaN();
  auto out = from_cf32<int16_t>(
      v1::CS16, {0.0f, 1.0f, -1.0f, 0.5f, 2.0f, -2.0f, 1e-5f, -1e-5f, nan,
                 std::numeric_limits<float>::infinity()});
  EXPECT_EQ(out, (std::vector<int16_t>{0, 32767, -32767, 16384, 32767, -32768,
                                       0, 0, -32768, 32767}));
}

TEST(Convert, Cf32ToCs8) {
  auto out = from_cf32<int8_t>(
      v1::CS8, {0.0f, 1.0f, -1.0f, 0.5f, 3.0f, -3.0f, -1.004f, 0.996f});
  EXPECT_EQ(out, (std::vector<int8_t>{0, 127, -127, 64, 127, -128, -128, 126}));
}

TEST(Convert, Cf32ToCu8) {
  auto out =
      from_cf32<uint8_t>(v1::CU8, {0.0f, 1.0f, -1.0f, 2.0f, -2.0f, 0.5f});
  EXPECT_EQ(out, (std::vector<uint8_t>{128, 255, 0, 255, 0, 191}));
}

void expect_floats(const std::vector<float> &got,
                   const std::vector<float> &want) {
  ASSERT_EQ(got.size(), want.size());
  for (size_t i = 0; i < got.size(); ++i) {
    EXPECT_FLOAT_EQ(got[i], want[i]) << i;
  }
}

TEST(Convert, IntegerToCf32) {
  expect_floats(to_cf32<int16_t>(v1::CS16, {32767, -32767, 0, -32768}),
                {1.0f, -1.0f, 0.0f, -32768.0f / 32767.0f});
  expect_floats(to_cf32<int8_t>(v1::CS8, {127, -127}), {1.0f, -1.0f});
  expect_floats(to_cf32<uint8_t>(v1::CU8, {255, 0}), {1.0f, -1.0f});
}

TEST(Convert, RoundTripWithinHalfAStep) {
  std::vector<float> in;
  for (int k = -1000; k < 1000; ++k) {
    in.push_back(static_cast<float>(k) / 1000.0f);
  }
  struct F {
    v1::SampleFormat format;
    float step;
  };
  for (F f : {F{v1::CS16, 1.0f / 32767.0f}, F{v1::CS8, 1.0f / 127.0f},
              F{v1::CU8, 1.0f / 127.5f}}) {
    std::vector<uint8_t> mid(in.size() * 2);
    std::vector<float> back(in.size());
    convert(v1::CF32, in.data(), f.format, mid.data(), in.size() / 2);
    convert(f.format, mid.data(), v1::CF32, back.data(), in.size() / 2);
    for (size_t i = 0; i < in.size(); ++i) {
      EXPECT_LE(std::fabs(back[i] - in[i]), f.step / 2 + 1e-6f)
          << sigmf_datatype(f.format) << " " << in[i];
    }
  }
}

TEST(Convert, BetweenIntegerFormats) {
  // More than one internal chunk.
  const size_t n = 3000;
  std::vector<int16_t> cs16(2 * n);
  for (size_t i = 0; i < cs16.size(); ++i) {
    cs16[i] = static_cast<int16_t>((i * 37) % 65536 - 32768);
  }
  std::vector<int8_t> cs8(2 * n);
  convert(v1::CS16, cs16.data(), v1::CS8, cs8.data(), n);
  for (size_t i = 0; i < cs16.size(); ++i) {
    float want =
        std::clamp(std::round(cs16[i] / 32767.0f * 127.0f), -128.0f, 127.0f);
    ASSERT_NEAR(cs8[i], want, 1) << i;
  }
  std::vector<uint8_t> cu8(2 * n);
  convert(v1::CS8, cs8.data(), v1::CU8, cu8.data(), n);
  std::vector<int8_t> back(2 * n);
  convert(v1::CU8, cu8.data(), v1::CS8, back.data(), n);
  for (size_t i = 0; i < cs8.size(); ++i) {
    ASSERT_NEAR(back[i], cs8[i], 1) << i;
  }
}

TEST(Convert, ByteSourcesMatchFloatPath) {
  std::vector<uint8_t> in(2 * 256);
  for (size_t i = 0; i < 256; ++i) {
    in[2 * i] = static_cast<uint8_t>(i);
    in[2 * i + 1] = static_cast<uint8_t>(255 - i);
  }
  const size_t n = in.size() / 2;
  for (auto from : {v1::CS8, v1::CU8}) {
    std::vector<float> mid(in.size());
    convert(from, in.data(), v1::CF32, mid.data(), n);
    for (auto to : {v1::CF32, v1::CS16, v1::CS8, v1::CU8}) {
      if (to == from) {
        continue;
      }
      const size_t bytes = n * sample_size(to);
      std::vector<uint8_t> got(bytes);
      std::vector<uint8_t> want(bytes);
      convert(from, in.data(), to, got.data(), n);
      convert(v1::CF32, mid.data(), to, want.data(), n);
      EXPECT_EQ(got, want) << sigmf_datatype(from) << " -> "
                           << sigmf_datatype(to);
    }
  }
}

TEST(Convert, ByteSourceKnownValues) {
  const std::vector<int8_t> cs8 = {-128, -127, 0, 127};
  std::vector<uint8_t> cu8(cs8.size());
  convert(v1::CS8, cs8.data(), v1::CU8, cu8.data(), cs8.size() / 2);
  EXPECT_EQ(cu8, (std::vector<uint8_t>{0, 0, 128, 255}));
  std::vector<int16_t> cs16(cs8.size());
  convert(v1::CS8, cs8.data(), v1::CS16, cs16.data(), cs8.size() / 2);
  EXPECT_EQ(cs16, (std::vector<int16_t>{-32768, -32767, 0, 32767}));
  std::vector<int8_t> back(cu8.size());
  convert(v1::CU8, cu8.data(), v1::CS8, back.data(), cu8.size() / 2);
  EXPECT_EQ(back, (std::vector<int8_t>{-127, -127, 0, 127}));
}

TEST(Convert, ByteSourceInPlace) {
  std::vector<int8_t> buf = {-128, -1, 0, 1, 64, 127};
  std::vector<uint8_t> want(buf.size());
  convert(v1::CS8, buf.data(), v1::CU8, want.data(), buf.size() / 2);
  convert(v1::CS8, buf.data(), v1::CU8, buf.data(), buf.size() / 2);
  EXPECT_EQ(std::memcmp(buf.data(), want.data(), buf.size()), 0);
}

TEST(Convert, SameFormatCopies) {
  std::vector<int16_t> in = {1, 2, 3, 4};
  std::vector<int16_t> out(4);
  convert(v1::CS16, in.data(), v1::CS16, out.data(), 2);
  EXPECT_EQ(out, in);
  convert(v1::CS16, in.data(), v1::CS16, in.data(), 2);
  EXPECT_EQ(out, in);
}

TEST(Convert, UnsupportedFormat) {
  float x[2] = {0, 0};
  float y[2];
  EXPECT_THROW(convert(v1::FORMAT_UNSPECIFIED, x, v1::CF32, y, 1),
               std::invalid_argument);
  EXPECT_THROW(convert(v1::CF32, x, v1::FORMAT_UNSPECIFIED, y, 1),
               std::invalid_argument);
}

template <typename T> void check_interleave(size_t nch, size_t n) {
  std::vector<std::vector<T>> chans(nch, std::vector<T>(n));
  std::vector<const void *> in;
  for (size_t c = 0; c < nch; ++c) {
    for (size_t i = 0; i < n; ++i) {
      chans[c][i] = static_cast<T>(c * 1000 + i);
    }
    in.push_back(chans[c].data());
  }
  std::vector<T> inter(nch * n);
  interleave(in, sizeof(T), inter.data(), n);
  for (size_t i = 0; i < n; ++i) {
    for (size_t c = 0; c < nch; ++c) {
      ASSERT_EQ(inter[i * nch + c], chans[c][i]);
    }
  }
  std::vector<std::vector<T>> out(nch, std::vector<T>(n));
  std::vector<void *> outs;
  for (auto &o : out) {
    outs.push_back(o.data());
  }
  deinterleave(inter.data(), sizeof(T), outs, n);
  EXPECT_EQ(out, chans);
}

TEST(Interleave, RoundTrip) {
  check_interleave<uint16_t>(2, 100);
  check_interleave<uint32_t>(3, 50);
  check_interleave<uint64_t>(4, 17);
  check_interleave<uint64_t>(1, 5);
}

TEST(Interleave, UnsupportedSampleSize) {
  uint8_t buf[6];
  const void *in[] = {buf};
  void *out[] = {buf};
  EXPECT_THROW(interleave(in, 3, buf, 1), std::invalid_argument);
  EXPECT_THROW(deinterleave(buf, 3, out, 1), std::invalid_argument);
}

} // namespace
} // namespace sdrstream::wire
