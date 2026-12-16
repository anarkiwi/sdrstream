#include "sim_signal.hpp"

#include <SoapySDR/Formats.hpp>

#include <gtest/gtest.h>

#include <array>
#include <cstdint>
#include <set>
#include <stdexcept>

using namespace sdrstream::sim;

TEST(SimSignal, SampleIndexAndTimeRoundTrip) {
  for (const double rate : {1e6, 2.4e6, 3e6, 61.44e6}) {
    for (std::int64_t n : {0LL, 1LL, 7LL, 123456789LL, -5LL}) {
      EXPECT_EQ(sampleIndexAt(sampleTime(n, rate), rate), n) << rate;
    }
  }
  EXPECT_EQ(sampleTime(3, 3e6), 1000);
  EXPECT_EQ(sampleTime(1, 3e6), 333);
  EXPECT_EQ(sampleIndexAt(1, 1e6), 1);
  EXPECT_EQ(sampleIndexAt(1000, 1e6), 1);
  EXPECT_EQ(sampleIndexAt(1001, 1e6), 2);
  EXPECT_EQ(sampleIndexAt(-1500, 1e6), -1);
}

TEST(SimSignal, Prbs15IsMaximalLength) {
  int ones = 0;
  for (std::int64_t n = 0; n < kPrbs15Period; ++n) {
    ones += prbs15Bit(n) ? 1 : 0;
    EXPECT_EQ(prbs15Bit(n), prbs15Bit(n + kPrbs15Period));
  }
  EXPECT_EQ(ones, 16384);
  EXPECT_EQ(prbs15Bit(-1), prbs15Bit(kPrbs15Period - 1));
  std::set<std::uint32_t> windows;
  for (std::int64_t n = 0; n < kPrbs15Period; ++n) {
    std::uint32_t w = 0;
    for (int b = 0; b < 15; ++b) {
      w = (w << 1) | (prbs15Bit(n + b) ? 1U : 0U);
    }
    windows.insert(w);
  }
  EXPECT_EQ(windows.size(), kPrbs15Period);
}

TEST(SimSignal, SelfTestSampleFollowsPrbs) {
  for (std::int64_t n = 0; n < 100; ++n) {
    const auto v = selfTestSample(n);
    EXPECT_EQ(v.real() > 0, prbs15Bit(n));
    EXPECT_EQ(std::abs(v.real()), kSelfTestAmplitude);
    EXPECT_EQ(v.imag(), 0.0);
  }
}

TEST(SimSignal, NoiseIsDeterministicBoundedAndChannelDependent) {
  int differ = 0;
  for (std::int64_t n = 0; n < 1000; ++n) {
    const double a = noiseValue(0, n, 0);
    EXPECT_GE(a, -1.0);
    EXPECT_LT(a, 1.0);
    EXPECT_EQ(a, noiseValue(0, n, 0));
    differ += a != noiseValue(1, n, 0) ? 1 : 0;
    differ += a != noiseValue(0, n, 1) ? 1 : 0;
  }
  EXPECT_EQ(differ, 2000);
}

TEST(SimSignal, ToneHasRequestedFrequency) {
  const double rate = 1e6;
  const double tone = 125e3;
  for (std::int64_t n = 1; n < 200; ++n) {
    const auto step = toneSample(0, n, rate, tone) *
                      std::conj(toneSample(0, n - 1, rate, tone));
    EXPECT_NEAR(std::arg(step), 2 * M_PI * tone / rate, 0.1);
    EXPECT_NEAR(std::abs(toneSample(0, n, rate, tone)), kToneAmplitude,
                2 * kNoiseAmplitude);
  }
}

TEST(SimSignal, FormatsRoundTrip) {
  EXPECT_EQ(parseFormat(SOAPY_SDR_CF32), Format::CF32);
  EXPECT_EQ(parseFormat(SOAPY_SDR_CS16), Format::CS16);
  EXPECT_EQ(parseFormat(SOAPY_SDR_CS8), Format::CS8);
  EXPECT_THROW(parseFormat(SOAPY_SDR_CU8), std::invalid_argument);
  EXPECT_EQ(formatBytes(Format::CF32), 8U);
  EXPECT_EQ(formatBytes(Format::CS16), 4U);
  EXPECT_EQ(formatBytes(Format::CS8), 2U);
  const std::complex<double> v{0.25, -0.75};
  const std::array<std::pair<Format, double>, 3> cases{
      {{Format::CF32, 1e-7},
       {Format::CS16, 1.0 / 32767},
       {Format::CS8, 1.0 / 127}}};
  for (const auto &[format, tol] : cases) {
    std::array<std::uint8_t, 32> buf{};
    storeSample(format, buf.data(), 1, v);
    const auto back = loadSample(format, buf.data(), 1);
    EXPECT_NEAR(back.real(), v.real(), tol);
    EXPECT_NEAR(back.imag(), v.imag(), tol);
    EXPECT_EQ(loadSample(format, buf.data(), 0), std::complex<double>{});
  }
  std::array<std::int16_t, 2> clipped{};
  storeSample(Format::CS16, clipped.data(), 0, {2.0, -2.0});
  EXPECT_EQ(clipped[0], 32767);
  EXPECT_EQ(clipped[1], -32767);
}
