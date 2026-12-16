#include "sim_signal.hpp"

#include <SoapySDR/Formats.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <numbers>
#include <stdexcept>

namespace sdrstream::sim {

namespace {

using i128 = __int128;

std::int64_t rateHz(double rate) { return std::llround(rate); }

std::int64_t floorDiv(i128 a, i128 b) {
  i128 q = a / b;
  if ((a % b != 0) && ((a < 0) != (b < 0))) {
    --q;
  }
  return static_cast<std::int64_t>(q);
}

std::int64_t ceilDiv(i128 a, i128 b) { return -floorDiv(-a, b); }

const std::array<bool, kPrbs15Period> &prbs15Table() {
  static const auto table = [] {
    std::array<bool, kPrbs15Period> bits{};
    std::uint16_t state = 0x7fff;
    for (auto &bit : bits) {
      const auto feedback = ((state >> 14) ^ (state >> 13)) & 1U;
      bit = (state & 1U) != 0;
      state = static_cast<std::uint16_t>(((state << 1) | feedback) & 0x7fff);
    }
    return bits;
  }();
  return table;
}

std::uint64_t splitmix64(std::uint64_t x) {
  x += 0x9e3779b97f4a7c15ULL;
  x = (x ^ (x >> 30)) * 0xbf58476d1ce4e5b9ULL;
  x = (x ^ (x >> 27)) * 0x94d049bb133111ebULL;
  return x ^ (x >> 31);
}

double clamp1(double v) { return std::clamp(v, -1.0, 1.0); }

} // namespace

std::int64_t sampleIndexAt(long long timeNs, double rate) {
  return ceilDiv(static_cast<i128>(timeNs) * rateHz(rate), 1000000000);
}

long long sampleTime(std::int64_t n, double rate) {
  return floorDiv(static_cast<i128>(n) * 1000000000, rateHz(rate));
}

bool prbs15Bit(std::int64_t n) {
  auto i = n % static_cast<std::int64_t>(kPrbs15Period);
  if (i < 0) {
    i += kPrbs15Period;
  }
  return prbs15Table()[static_cast<std::size_t>(i)];
}

double noiseValue(std::size_t channel, std::int64_t n, int component) {
  const auto h = splitmix64(splitmix64(static_cast<std::uint64_t>(n)) ^
                            (static_cast<std::uint64_t>(channel) << 1) ^
                            static_cast<std::uint64_t>(component));
  return static_cast<double>(h >> 11) * 0x1.0p-52 - 1.0;
}

std::complex<double> toneSample(std::size_t channel, std::int64_t n,
                                double rate, double toneHz) {
  const long double cycles =
      static_cast<long double>(toneHz) * static_cast<long double>(n) / rate;
  const double frac = static_cast<double>(cycles - std::floor(cycles));
  const double phase = 2.0 * std::numbers::pi * frac;
  return {kToneAmplitude * std::cos(phase) +
              kNoiseAmplitude * noiseValue(channel, n, 0),
          kToneAmplitude * std::sin(phase) +
              kNoiseAmplitude * noiseValue(channel, n, 1)};
}

std::complex<double> selfTestSample(std::int64_t n) {
  return {prbs15Bit(n) ? kSelfTestAmplitude : -kSelfTestAmplitude, 0.0};
}

Format parseFormat(const std::string &name) {
  if (name == SOAPY_SDR_CF32) {
    return Format::CF32;
  }
  if (name == SOAPY_SDR_CS16) {
    return Format::CS16;
  }
  if (name == SOAPY_SDR_CS8) {
    return Format::CS8;
  }
  throw std::invalid_argument("sdrstream_sim: unsupported format " + name);
}

std::size_t formatBytes(Format format) {
  switch (format) {
  case Format::CF32:
    return 8;
  case Format::CS16:
    return 4;
  case Format::CS8:
    return 2;
  }
  return 0;
}

void storeSample(Format format, void *buf, std::size_t i,
                 std::complex<double> v) {
  switch (format) {
  case Format::CF32: {
    auto *p = static_cast<float *>(buf) + 2 * i;
    p[0] = static_cast<float>(v.real());
    p[1] = static_cast<float>(v.imag());
    break;
  }
  case Format::CS16: {
    auto *p = static_cast<std::int16_t *>(buf) + 2 * i;
    p[0] = static_cast<std::int16_t>(std::lround(clamp1(v.real()) * 32767.0));
    p[1] = static_cast<std::int16_t>(std::lround(clamp1(v.imag()) * 32767.0));
    break;
  }
  case Format::CS8: {
    auto *p = static_cast<std::int8_t *>(buf) + 2 * i;
    p[0] = static_cast<std::int8_t>(std::lround(clamp1(v.real()) * 127.0));
    p[1] = static_cast<std::int8_t>(std::lround(clamp1(v.imag()) * 127.0));
    break;
  }
  }
}

std::complex<double> loadSample(Format format, const void *buf, std::size_t i) {
  switch (format) {
  case Format::CF32: {
    const auto *p = static_cast<const float *>(buf) + 2 * i;
    return {p[0], p[1]};
  }
  case Format::CS16: {
    const auto *p = static_cast<const std::int16_t *>(buf) + 2 * i;
    return {p[0] / 32767.0, p[1] / 32767.0};
  }
  case Format::CS8: {
    const auto *p = static_cast<const std::int8_t *>(buf) + 2 * i;
    return {p[0] / 127.0, p[1] / 127.0};
  }
  }
  return {};
}

} // namespace sdrstream::sim
