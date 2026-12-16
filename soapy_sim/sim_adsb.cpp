#include "sim_adsb.hpp"

#include "sim_signal.hpp"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <stdexcept>

namespace sdrstream::sim {

namespace {

constexpr std::uint32_t kGenerator = 0xFFF409;
constexpr int kNZ = 15;
constexpr double kCprScale = 131072.0; // 2^17
constexpr std::uint8_t kDf17Ca5 = (17 << 3) | 5;
constexpr int kTcIdentification = 4;
constexpr int kTcAirbornePosition = 11;
constexpr double kPulseUs = 0.5;
constexpr double kPreamblePulses[] = {0.0, 1.0, 3.5, 4.5};

// Writes bits most significant first.
class BitWriter {
public:
  explicit BitWriter(ModeSFrame &frame) : frame_(frame) { frame_.fill(0); }
  void put(std::uint64_t value, int bits) {
    for (int b = bits - 1; b >= 0; --b) {
      if ((value >> b) & 1U) {
        frame_[pos_ / 8] |= static_cast<std::uint8_t>(0x80U >> (pos_ % 8));
      }
      ++pos_;
    }
  }

private:
  ModeSFrame &frame_;
  std::size_t pos_ = 0;
};

void addParity(ModeSFrame &frame) {
  const std::uint32_t crc = modeSCrc(frame.data(), 11);
  frame[11] = static_cast<std::uint8_t>(crc >> 16);
  frame[12] = static_cast<std::uint8_t>(crc >> 8);
  frame[13] = static_cast<std::uint8_t>(crc);
}

double mod(double x, double y) { return x - y * std::floor(x / y); }

double overlap(double a0, double a1, double b0, double b1) {
  return std::max(0.0, std::min(a1, b1) - std::max(a0, b0));
}

int charCode(char c) {
  if (c >= 'A' && c <= 'Z') {
    return c - 'A' + 1;
  }
  if (c >= '0' && c <= '9') {
    return 48 + (c - '0');
  }
  if (c == ' ') {
    return 32;
  }
  throw std::invalid_argument(std::string("callsign character '") + c +
                              "' is not A-Z, 0-9 or space");
}

} // namespace

std::uint32_t modeSCrc(const std::uint8_t *data, std::size_t bytes) {
  std::uint32_t crc = 0;
  for (std::size_t i = 0; i < bytes; ++i) {
    crc ^= static_cast<std::uint32_t>(data[i]) << 16;
    for (int b = 0; b < 8; ++b) {
      crc = (crc & 0x800000U) ? (crc << 1) ^ kGenerator : crc << 1;
    }
  }
  return crc & 0xFFFFFFU;
}

std::uint16_t altitudeCode(int feet) {
  if (feet < -1000 || feet > 50175) {
    throw std::invalid_argument("altitude out of range for 25 ft coding");
  }
  const auto n = static_cast<std::uint16_t>((feet + 1000) / 25);
  return static_cast<std::uint16_t>(((n & 0x7F0U) << 1) | 0x10U | (n & 0xFU));
}

int cprNL(double lat) {
  const double a = std::fabs(lat);
  if (a == 0.0) {
    return 59;
  }
  if (a == 87.0) {
    return 2;
  }
  if (a > 87.0) {
    return 1;
  }
  const double pi = std::numbers::pi;
  const double num = 1.0 - std::cos(pi / (2.0 * kNZ));
  const double den = std::pow(std::cos(pi / 180.0 * a), 2.0);
  return static_cast<int>(std::floor(2.0 * pi / std::acos(1.0 - num / den)));
}

std::pair<std::uint32_t, std::uint32_t> cprEncode(double lat, double lon,
                                                  bool odd) {
  const int i = odd ? 1 : 0;
  const double dlat = 360.0 / (4.0 * kNZ - i);
  const double yz = std::floor(kCprScale * mod(lat, dlat) / dlat + 0.5);
  const double rlat = dlat * (yz / kCprScale + std::floor(lat / dlat));
  const double dlon = 360.0 / std::max(cprNL(rlat) - i, 1);
  const double xz = std::floor(kCprScale * mod(lon, dlon) / dlon + 0.5);
  const auto mask = [](double v) {
    return static_cast<std::uint32_t>(static_cast<std::int64_t>(v) & 0x1FFFF);
  };
  return {mask(yz), mask(xz)};
}

ModeSFrame df17Identification(std::uint32_t icao, const std::string &callsign) {
  if (callsign.size() > 8) {
    throw std::invalid_argument("callsign longer than 8 characters");
  }
  ModeSFrame f;
  BitWriter w(f);
  w.put(kDf17Ca5, 8);
  w.put(icao & 0xFFFFFFU, 24);
  w.put(kTcIdentification, 5);
  w.put(0, 3);
  for (std::size_t k = 0; k < 8; ++k) {
    w.put(static_cast<std::uint64_t>(
              charCode(k < callsign.size() ? callsign[k] : ' ')),
          6);
  }
  addParity(f);
  return f;
}

ModeSFrame df17AirbornePosition(std::uint32_t icao, int altitudeFt, double lat,
                                double lon, bool odd) {
  const auto [ylat, xlon] = cprEncode(lat, lon, odd);
  ModeSFrame f;
  BitWriter w(f);
  w.put(kDf17Ca5, 8);
  w.put(icao & 0xFFFFFFU, 24);
  w.put(kTcAirbornePosition, 5);
  w.put(0, 2); // surveillance status
  w.put(0, 1); // single antenna flag
  w.put(altitudeCode(altitudeFt), 12);
  w.put(0, 1); // time flag
  w.put(odd ? 1 : 0, 1);
  w.put(ylat, 17);
  w.put(xlon, 17);
  addParity(f);
  return f;
}

bool frameBit(const ModeSFrame &frame, std::size_t i) {
  return ((frame[i / 8] >> (7 - i % 8)) & 1U) != 0;
}

double ppmFraction(const ModeSFrame &frame, double t0, double t1) {
  if (t1 <= t0 || t1 <= 0.0 || t0 >= kModeSFrameUs) {
    return 0.0;
  }
  double on = 0.0;
  for (double p : kPreamblePulses) {
    on += overlap(t0, t1, p, p + kPulseUs);
  }
  const double d0 = t0 - kModeSPreambleUs;
  const double d1 = t1 - kModeSPreambleUs;
  const auto first = static_cast<std::int64_t>(std::max(0.0, std::floor(d0)));
  const auto last =
      std::min<std::int64_t>(static_cast<std::int64_t>(kModeSLongBits) - 1,
                             static_cast<std::int64_t>(std::floor(d1)));
  for (std::int64_t i = first; i <= last; ++i) {
    const double start =
        static_cast<double>(i) +
        (frameBit(frame, static_cast<std::size_t>(i)) ? 0.0 : kPulseUs);
    on += overlap(d0, d1, start, start + kPulseUs);
  }
  return on / (t1 - t0);
}

AdsbSignal::AdsbSignal(std::uint32_t icao, double intervalUs)
    : icao_(icao & 0xFFFFFFU), intervalUs_(intervalUs) {
  if (!(intervalUs_ > kModeSFrameUs)) {
    throw std::invalid_argument("ADS-B interval must exceed a frame (" +
                                std::to_string(kModeSFrameUs) + " us)");
  }
  frames_ = {
      df17Identification(icao_, kAdsbCallsign),
      df17AirbornePosition(icao_, kAdsbAltitudeFt, kAdsbLat, kAdsbLon, false),
      df17AirbornePosition(icao_, kAdsbAltitudeFt, kAdsbLat, kAdsbLon, true),
  };
}

double AdsbSignal::envelope(std::int64_t n, double rate) const {
  const double t0 = static_cast<double>(n) * 1e6 / rate;
  const double t1 = static_cast<double>(n + 1) * 1e6 / rate;
  const auto k = static_cast<std::int64_t>(std::floor(t0 / intervalUs_));
  double on = 0.0;
  for (std::int64_t j = k; j <= k + 1; ++j) {
    const double start = static_cast<double>(j) * intervalUs_;
    if (start >= t1) {
      break;
    }
    const auto idx = static_cast<std::size_t>(
        ((j % static_cast<std::int64_t>(frames_.size())) +
         static_cast<std::int64_t>(frames_.size())) %
        static_cast<std::int64_t>(frames_.size()));
    on += ppmFraction(frames_[idx], t0 - start, t1 - start) * (t1 - t0);
  }
  return on / (t1 - t0);
}

std::complex<double> AdsbSignal::sample(std::size_t channel, std::int64_t n,
                                        double rate) const {
  return {kAdsbAmplitude * envelope(n, rate) +
              kNoiseAmplitude * noiseValue(channel, n, 0),
          kNoiseAmplitude * noiseValue(channel, n, 1)};
}

} // namespace sdrstream::sim
