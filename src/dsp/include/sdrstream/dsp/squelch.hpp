#pragma once

// Power squelch with the behaviour of GNU Radio's analog.pwr_squelch_cc in
// non-gating mode: closed samples are replaced by zero rather than dropped.

#include "sdrstream/v1/sdrstream.pb.h"

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <vector>

namespace sdrstream::dsp {

namespace v1 = sdrstream::v1;

struct SquelchConfig {
  // Open when the filtered power |x|^2 reaches 10^(threshold_db / 10);
  // 0 dB is a full-scale sinusoid.
  double threshold_db = -50.0;
  // Single pole IIR power filter, y = alpha * x + (1 - alpha) * y, in (0, 1].
  double alpha = 1e-4;
  // Samples of raised-cosine attack and decay; 0 opens and closes abruptly.
  unsigned ramp = 0;
  // Samples to stay open after the power falls below the threshold, reset
  // whenever it is reached again; 0 closes immediately as GNU Radio does.
  unsigned hold = 0;
};

inline constexpr unsigned MAX_RAMP = 1u << 20;

// Where GNU Radio tags squelch_sob (the item after the one where the squelch
// is fully open) and squelch_eob (the first item output closed), relative to
// the process() call. Both fall on the same item when, without a ramp, the
// squelch closes on the item after it opened.
struct Edge {
  enum Kind { SOB, EOB };
  size_t index = 0;
  Kind kind = SOB;
  bool operator==(const Edge &) const = default;
};

class PowerSquelch {
public:
  // Throws std::invalid_argument for a non-finite threshold, alpha outside
  // (0, 1] or ramp above MAX_RAMP.
  explicit PowerSquelch(const SquelchConfig &config);
  PowerSquelch(const PowerSquelch &) = delete;
  PowerSquelch &operator=(const PowerSquelch &) = delete;

  // Gate n items in place. Each of channels holds n samples of format (CF32,
  // CS16, CS8 or CU8). The power driving the squelch is the per-sample
  // maximum of |x|^2 over the channels, or that of trigger_channel alone.
  // Every channel is gated identically: closed samples become the format's
  // zero (CU8: 127), ramp samples are scaled by the envelope and open
  // samples are left untouched. Edges are appended in index order. Throws
  // std::invalid_argument for an unsupported format, no channels, a null
  // channel or a trigger_channel out of range; the state is unchanged.
  void process(v1::SampleFormat format, std::span<void *const> channels,
               size_t n, std::optional<size_t> trigger_channel,
               std::vector<Edge> &edges);

  // Back to the initial state: muted, filtered power zero. The counts are
  // kept.
  void reset();
  // Change the filter gain or hold for the items that follow, keeping the
  // state, as GNU Radio's set_alpha does. Throws std::invalid_argument for
  // alpha outside (0, 1]; the config is unchanged.
  void set_alpha(double alpha);
  void set_hold(unsigned hold);
  // Open or opening (GNU Radio's unmuted()).
  bool open() const;
  const SquelchConfig &config() const { return config_; }
  // Items output with a non-zero gain, and times the squelch began to open,
  // since construction.
  uint64_t passed() const { return passed_; }
  uint64_t opens() const { return opens_; }

private:
  enum class State { MUTED, ATTACK, UNMUTED, DECAY };

  void power(v1::SampleFormat format, std::span<void *const> channels,
             size_t offset, size_t n, std::optional<size_t> trigger);
  void gate(v1::SampleFormat format, std::span<void *const> channels,
            size_t offset, size_t n);
  void run(size_t offset, size_t n, std::vector<Edge> &edges);

  SquelchConfig config_;
  double threshold_;
  double one_minus_alpha_;
  std::vector<float> window_;

  State state_ = State::MUTED;
  double pwr_ = 0.0;
  unsigned ramped_ = 0;
  unsigned held_ = 0;
  float envelope_ = 0.0f;
  bool tag_next_unmuted_ = true;
  uint64_t passed_ = 0;
  uint64_t opens_ = 0;

  struct VolkFree {
    void operator()(void *p) const;
  };
  template <typename T> using Buffer = std::unique_ptr<T[], VolkFree>;
  Buffer<float> samples_; // two floats per item of a block
  Buffer<float> mag_;
  Buffer<float> pwr_block_;
  Buffer<float> gain_;
  Buffer<int8_t> bytes_; // two bytes per item of a block
};

// The alpha of a single pole IIR with time constant tau_seconds at rate
// samples per second: 1 - exp(-1 / (tau * rate)). Throws
// std::invalid_argument unless both are positive.
double alpha_from_tau(double tau_seconds, double rate);

// n samples of format to CF32 with VOLK, scaled as wire::convert scales
// them; scratch holds 2 * n bytes, used for CU8 only.
void to_cf32(v1::SampleFormat format, const void *in, float *out,
             int8_t *scratch, size_t n);

} // namespace sdrstream::dsp
