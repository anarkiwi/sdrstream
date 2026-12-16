// Synthetic Mode S DF17 extended squitters for the sdrstream_sim module: an
// aircraft reporting its identification and airborne position, pulse
// position modulated at any sample rate.
#pragma once

#include <array>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

namespace sdrstream::sim {

inline constexpr std::uint32_t kAdsbIcao = 0xC0FFEE;
inline constexpr const char *kAdsbCallsign = "SDRSTRM1";
inline constexpr double kAdsbLat = 37.6188;
inline constexpr double kAdsbLon = -122.375;
inline constexpr int kAdsbAltitudeFt = 10000;
inline constexpr double kAdsbIntervalUs = 50000;
inline constexpr double kAdsbAmplitude = 0.5;

inline constexpr std::size_t kModeSLongBits = 112;
inline constexpr double kModeSPreambleUs = 8.0;
// Preamble and data.
inline constexpr double kModeSFrameUs = kModeSPreambleUs + kModeSLongBits;

using ModeSFrame = std::array<std::uint8_t, kModeSLongBits / 8>;

// Mode S parity (generator 0x1FFF409) over the first bytes of data.
std::uint32_t modeSCrc(const std::uint8_t *data, std::size_t bytes);

// The 12-bit altitude code with the 25 ft (Q) bit set. Throws
// std::invalid_argument outside -1000 to 50175 ft.
std::uint16_t altitudeCode(int feet);

// NL: longitude zones at a latitude, for CPR.
int cprNL(double lat);

// 17-bit airborne CPR latitude and longitude of a position in the even or
// odd frame.
std::pair<std::uint32_t, std::uint32_t> cprEncode(double lat, double lon,
                                                  bool odd);

// DF17 (CA 5) frames with parity. The callsign is up to 8 characters of
// A-Z, 0-9 and space; throws std::invalid_argument otherwise.
ModeSFrame df17Identification(std::uint32_t icao, const std::string &callsign);
ModeSFrame df17AirbornePosition(std::uint32_t icao, int altitudeFt, double lat,
                                double lon, bool odd);

// Bit i (0 is the most significant bit of byte 0) of a frame.
bool frameBit(const ModeSFrame &frame, std::size_t i);

// Fraction of [t0, t1) microseconds after a frame starts during which its
// pulses are on: preamble pulses at 0, 1, 3.5 and 4.5 us, then each bit a
// half microsecond pulse in the first (1) or second (0) half of its
// microsecond.
double ppmFraction(const ModeSFrame &frame, double t0, double t1);

// One aircraft repeating identification, even and odd position frames,
// one frame every intervalUs.
class AdsbSignal {
public:
  explicit AdsbSignal(std::uint32_t icao = kAdsbIcao,
                      double intervalUs = kAdsbIntervalUs);
  const std::vector<ModeSFrame> &frames() const { return frames_; }
  std::uint32_t icao() const { return icao_; }
  double intervalUs() const { return intervalUs_; }
  // Pulse envelope (0 to 1) averaged over sample n at rate.
  double envelope(std::int64_t n, double rate) const;
  // Sample n of channel: the envelope at kAdsbAmplitude plus noise.
  std::complex<double> sample(std::size_t channel, std::int64_t n,
                              double rate) const;

private:
  std::uint32_t icao_;
  double intervalUs_;
  std::vector<ModeSFrame> frames_;
};

} // namespace sdrstream::sim
