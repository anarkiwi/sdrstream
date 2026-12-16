#include "sim_adsb.hpp"
#include "sim_signal.hpp"

#include <SoapySDR/Device.hpp>
#include <SoapySDR/Formats.hpp>

#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <numbers>
#include <stdexcept>
#include <string>
#include <vector>

using namespace sdrstream::sim;

namespace {

ModeSFrame fromHex(const std::string &hex) {
  ModeSFrame f{};
  for (size_t i = 0; i < f.size(); ++i) {
    f[i] = static_cast<std::uint8_t>(
        std::stoul(hex.substr(2 * i, 2), nullptr, 16));
  }
  return f;
}

std::string toHex(const ModeSFrame &f) {
  std::string out;
  char buf[3];
  for (auto b : f) {
    std::snprintf(buf, sizeof(buf), "%02X", b);
    out += buf;
  }
  return out;
}

std::uint64_t bits(const ModeSFrame &f, size_t first, size_t count) {
  std::uint64_t v = 0;
  for (size_t i = first; i < first + count; ++i) {
    v = (v << 1) | (frameBit(f, i) ? 1U : 0U);
  }
  return v;
}

// Globally unambiguous CPR position from an even and an odd frame, decoded
// at the odd frame's latitude zone, per the published algorithm.
std::pair<double, double> cprDecode(std::uint32_t latEven,
                                    std::uint32_t lonEven, std::uint32_t latOdd,
                                    std::uint32_t lonOdd) {
  const double scale = 131072.0;
  const double dlat0 = 360.0 / 60.0;
  const double dlat1 = 360.0 / 59.0;
  const double j =
      std::floor(59.0 * latEven / scale - 60.0 * latOdd / scale + 0.5);
  auto wrap = [](double lat) { return lat >= 270.0 ? lat - 360.0 : lat; };
  const double rlat0 = wrap(
      dlat0 * (std::fmod(j, 60.0) + (j < 0 ? 60.0 : 0.0) + latEven / scale));
  const double rlat1 = wrap(
      dlat1 * (std::fmod(j, 59.0) + (j < 0 ? 59.0 : 0.0) + latOdd / scale));
  EXPECT_EQ(cprNL(rlat0), cprNL(rlat1));
  const int nl = cprNL(rlat1);
  const int ni = std::max(nl - 1, 1);
  const double m =
      std::floor(lonEven * (nl - 1) / scale - lonOdd * nl / scale + 0.5);
  const double mm = std::fmod(m, ni) + (m < 0 ? ni : 0);
  double lon = 360.0 / ni * (mm + lonOdd / scale);
  if (lon >= 180.0) {
    lon -= 360.0;
  }
  return {rlat1, lon};
}

// Published DF17 example frames.
constexpr const char *kIdentKLM = "8D4840D6202CC371C32CE0576098";
constexpr const char *kPosEven = "8D40621D58C382D690C8AC2863A7";
constexpr const char *kPosOdd = "8D40621D58C386435CC412692AD6";

TEST(Adsb, ParityOfPublishedFrames) {
  for (const char *hex : {kIdentKLM, kPosEven, kPosOdd}) {
    SCOPED_TRACE(hex);
    const auto f = fromHex(hex);
    const std::uint32_t pi = (static_cast<std::uint32_t>(f[11]) << 16) |
                             (static_cast<std::uint32_t>(f[12]) << 8) | f[13];
    EXPECT_EQ(modeSCrc(f.data(), 11), pi);
    // The parity over the whole frame is zero.
    EXPECT_EQ(modeSCrc(f.data(), 14), 0u);
  }
  auto bad = fromHex(kIdentKLM);
  bad[5] ^= 0x10;
  EXPECT_NE(modeSCrc(bad.data(), 14), 0u);
}

TEST(Adsb, IdentificationMatchesPublishedFrame) {
  EXPECT_EQ(toHex(df17Identification(0x4840D6, "KLM1023")), kIdentKLM);
  EXPECT_EQ(toHex(df17Identification(0x4840D6, "KLM1023 ")), kIdentKLM);
  EXPECT_THROW(df17Identification(1, "klm"), std::invalid_argument);
  EXPECT_THROW(df17Identification(1, "ABCDEFGHI"), std::invalid_argument);
}

TEST(Adsb, AltitudeCode) {
  EXPECT_EQ(altitudeCode(38000), 0xC38);
  EXPECT_EQ(altitudeCode(-1000), 0x010);
  EXPECT_THROW(altitudeCode(-1025), std::invalid_argument);
  EXPECT_THROW(altitudeCode(60000), std::invalid_argument);
}

TEST(Adsb, CprMatchesPublishedPositions) {
  EXPECT_EQ(cprNL(0), 59);
  EXPECT_EQ(cprNL(87), 2);
  EXPECT_EQ(cprNL(-88), 1);
  EXPECT_EQ(cprNL(52.2572), 36);
  // The published position is the one decoded at the even frame.
  const auto even = fromHex(kPosEven);
  const auto [le, xe] = cprEncode(52.2572, 3.91937, false);
  EXPECT_NEAR(le, bits(even, 54, 17), 1);
  EXPECT_NEAR(xe, bits(even, 71, 17), 1);
}

TEST(Adsb, PositionFramesDecodeToThePosition) {
  for (const auto &[lat, lon] :
       {std::pair{kAdsbLat, kAdsbLon}, std::pair{-33.9461, 151.1772},
        std::pair{51.4700, -0.4543}}) {
    SCOPED_TRACE(std::to_string(lat) + "," + std::to_string(lon));
    const auto even = df17AirbornePosition(kAdsbIcao, 38000, lat, lon, false);
    const auto odd = df17AirbornePosition(kAdsbIcao, 38000, lat, lon, true);
    for (const auto &f : {even, odd}) {
      EXPECT_EQ(bits(f, 0, 5), 17u);
      EXPECT_EQ(bits(f, 5, 3), 5u);
      EXPECT_EQ(bits(f, 8, 24), kAdsbIcao);
      EXPECT_EQ(bits(f, 32, 5), 11u);
      EXPECT_EQ(bits(f, 40, 12), 0xC38u);
      EXPECT_EQ(modeSCrc(f.data(), 14), 0u);
    }
    EXPECT_EQ(bits(even, 53, 1), 0u);
    EXPECT_EQ(bits(odd, 53, 1), 1u);
    const auto [dlat, dlon] =
        cprDecode(static_cast<std::uint32_t>(bits(even, 54, 17)),
                  static_cast<std::uint32_t>(bits(even, 71, 17)),
                  static_cast<std::uint32_t>(bits(odd, 54, 17)),
                  static_cast<std::uint32_t>(bits(odd, 71, 17)));
    EXPECT_NEAR(dlat, lat, 1e-3);
    EXPECT_NEAR(dlon, lon, 1e-3);
  }
}

TEST(Adsb, PulsePositionsAtTwoMegasamples) {
  // Two samples a microsecond: each sample is one whole half-microsecond
  // chip, on or off.
  const AdsbSignal sig;
  const double rate = 2e6;
  const auto &frame = sig.frames()[0];
  for (int n : {0, 2, 7, 9}) {
    EXPECT_DOUBLE_EQ(sig.envelope(n, rate), 1.0) << n;
  }
  for (int n : {1, 3, 4, 5, 6, 8, 10, 11, 12, 13, 14, 15}) {
    EXPECT_DOUBLE_EQ(sig.envelope(n, rate), 0.0) << n;
  }
  for (size_t i = 0; i < kModeSLongBits; ++i) {
    const auto n = static_cast<std::int64_t>(16 + 2 * i);
    const bool one = frameBit(frame, i);
    EXPECT_DOUBLE_EQ(sig.envelope(n, rate), one ? 1.0 : 0.0) << i;
    EXPECT_DOUBLE_EQ(sig.envelope(n + 1, rate), one ? 0.0 : 1.0) << i;
  }
  // Silence until the next frame, which is the even position.
  EXPECT_DOUBLE_EQ(sig.envelope(240, rate), 0.0);
  const auto next = static_cast<std::int64_t>(kAdsbIntervalUs * 2);
  EXPECT_DOUBLE_EQ(sig.envelope(next - 1, rate), 0.0);
  EXPECT_DOUBLE_EQ(sig.envelope(next, rate), 1.0);
  EXPECT_EQ(frameBit(sig.frames()[1], 53), false);
  EXPECT_EQ(frameBit(sig.frames()[2], 53), true);
}

TEST(Adsb, PulseEnergyAndBitsAtDump1090Rate) {
  const AdsbSignal sig(0xABCDEF, 1000);
  const double rate = 2.4e6;
  const double us = rate / 1e6;
  // The frame's pulses total 116 half-microsecond chips.
  double energy = 0;
  for (std::int64_t n = 0; n < static_cast<std::int64_t>(130 * us); ++n) {
    energy += sig.envelope(n, rate) / us;
  }
  EXPECT_NEAR(energy, 116 * 0.5, 1e-9);
  // The half of each bit holding the pulse carries more of its energy.
  auto integral = [&](double t0, double t1) {
    double sum = 0;
    for (auto n = static_cast<std::int64_t>(std::floor(t0 * us));
         n < static_cast<std::int64_t>(std::ceil(t1 * us)); ++n) {
      const double a = std::max(t0, n / us);
      const double b = std::min(t1, (n + 1) / us);
      sum += sig.envelope(n, rate) * std::max(0.0, b - a);
    }
    return sum;
  };
  const auto &frame = sig.frames()[0];
  for (size_t i = 0; i < kModeSLongBits; ++i) {
    const double t = kModeSPreambleUs + static_cast<double>(i);
    const double first = integral(t, t + 0.5);
    const double second = integral(t + 0.5, t + 1.0);
    EXPECT_EQ(first > second, frameBit(frame, i)) << i;
  }
  // The second frame starts a whole interval later.
  EXPECT_GT(sig.envelope(static_cast<std::int64_t>(1000 * us), rate), 0.5);
  EXPECT_THROW(AdsbSignal(1, 100), std::invalid_argument);
}

TEST(Adsb, SimulatorSignalSetting) {
  auto *dev = SoapySDR::Device::make(
      "driver=sdrstream_sim,serial=adsb,signal=adsb,adsb_icao=abcdef,"
      "adsb_interval_us=2000");
  ASSERT_NE(dev, nullptr);
  EXPECT_EQ(dev->readSetting("signal"), "adsb");
  EXPECT_EQ(dev->readSetting("adsb_icao"), "abcdef");
  EXPECT_EQ(std::stod(dev->readSetting("adsb_interval_us")), 2000.0);
  EXPECT_THROW(dev->writeSetting("signal", "noise"), std::invalid_argument);
  const double rate = 2e6;
  dev->setSampleRate(SOAPY_SDR_RX, 0, rate);
  auto *s = dev->setupStream(SOAPY_SDR_RX, SOAPY_SDR_CF32, {0});
  dev->activateStream(s, 0, 0, 0);
  const AdsbSignal expect(0xABCDEF, 2000);
  std::vector<std::complex<float>> buf(2040);
  void *buffs[] = {buf.data()};
  int flags = 0;
  long long timeNs = 0;
  const int n = dev->readStream(s, buffs, buf.size(), flags, timeNs, 1000000);
  ASSERT_GT(n, 0);
  const auto first = sampleIndexAt(timeNs, rate);
  for (int i = 0; i < n; ++i) {
    const auto want = expect.sample(0, first + i, rate);
    EXPECT_NEAR(buf[i].real(), want.real(), 1e-6) << i;
    EXPECT_NEAR(buf[i].imag(), want.imag(), 1e-6) << i;
  }
  dev->writeSetting("signal", "tone");
  EXPECT_EQ(dev->readSetting("signal"), "tone");
  dev->deactivateStream(s, 0, 0);
  dev->closeStream(s);
  SoapySDR::Device::unmake(dev);
}

} // namespace
