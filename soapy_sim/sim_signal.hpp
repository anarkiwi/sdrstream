// Deterministic signal model and sample arithmetic for the sdrstream_sim
// SoapySDR module. Shared with the tests so they can predict sample values.
#pragma once

#include <complex>
#include <cstddef>
#include <cstdint>
#include <string>

namespace sdrstream::sim {

inline constexpr double kToneAmplitude = 0.5;
inline constexpr double kNoiseAmplitude = 0.01;
inline constexpr double kSelfTestAmplitude = 0.5;
inline constexpr std::uint32_t kPrbs15Period = 32767;

// Index of the first sample at or after device time timeNs.
std::int64_t sampleIndexAt(long long timeNs, double rate);

// Device time of sample index n, rounded down to a whole nanosecond.
long long sampleTime(std::int64_t n, double rate);

// Bit n (modulo the period) of the PRBS-15 sequence x^15 + x^14 + 1.
bool prbs15Bit(std::int64_t n);

// Uniform value in [-1, 1) derived from (channel, n, component).
double noiseValue(std::size_t channel, std::int64_t n, int component);

// Sample n of channel: a complex tone at baseband frequency toneHz plus noise.
std::complex<double> toneSample(std::size_t channel, std::int64_t n,
                                double rate, double toneHz);

// Sample n of the receive self-test sequence, identical on every channel.
std::complex<double> selfTestSample(std::int64_t n);

enum class Format { CF32, CS16, CS8 };

// Parses a SoapySDR format name; throws std::invalid_argument when unknown.
Format parseFormat(const std::string &name);

std::size_t formatBytes(Format format);

// Writes sample value v (full scale 1.0) at element i of buffer buf.
void storeSample(Format format, void *buf, std::size_t i,
                 std::complex<double> v);

// Reads element i of buffer buf as a full-scale-1.0 value.
std::complex<double> loadSample(Format format, const void *buf, std::size_t i);

} // namespace sdrstream::sim
