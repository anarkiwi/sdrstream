#pragma once

// Power squelch with the behaviour of GNU Radio's analog.pwr_squelch_cc in
// non-gating mode: closed samples are replaced by zero rather than dropped.
// Extensions, off by default: a threshold relative to an estimated noise
// floor, opening ahead of the trigger (pre) and a minimum open time.

#include "sdrstream/v1/sdrstream.pb.h"

#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <vector>

namespace sdrstream::dsp {

namespace v1 = sdrstream::v1;

enum class Reference { ABSOLUTE, NOISE_FLOOR };

struct SquelchConfig {
  // Open when the filtered power |x|^2 reaches 10^(threshold_db / 10);
  // 0 dB is a full-scale sinusoid. With NOISE_FLOOR, dB above the floor.
  double threshold_db = -50.0;
  // Single pole IIR power filter, y = alpha * x + (1 - alpha) * y, in (0, 1].
  double alpha = 1e-4;
  // Samples of raised-cosine attack and decay; 0 opens and closes abruptly.
  unsigned ramp = 0;
  // Samples to stay open after the power falls below the threshold, reset
  // whenever it is reached again; 0 closes immediately as GNU Radio does.
  unsigned hold = 0;
  Reference reference = Reference::ABSOLUTE;
  // NOISE_FLOOR: samples per block of the floor estimate, and the blocks
  // of history it is estimated from.
  unsigned noise_block = 128;
  unsigned noise_blocks = 1024;
  // Items opened ahead of the item where the squelch opens; needs ramp 0.
  unsigned pre = 0;
  // Items the squelch stays open at least, from the item where it opens.
  unsigned min_open = 0;
};

inline constexpr unsigned MAX_RAMP = 1u << 20;
inline constexpr unsigned MAX_NOISE_BLOCKS = 1u << 20;
// The quantile of block mean powers taken as the noise floor, before
// correcting it to the mean power of complex Gaussian noise.
inline constexpr double NOISE_QUANTILE = 0.25;

// Whether config uses an extension: its edges are then where the output
// opens and closes (see Edge), and with pre, items are final only once
// pre later items have been analysed.
bool extended(const SquelchConfig &config);

// Where squelch_sob and squelch_eob fall, relative to the gate() or
// process() call. GNU Radio's placement (not extended): squelch_sob on the
// item after the one where the squelch is fully open, squelch_eob on the
// first item output closed; both fall on the same item when, without a
// ramp, the squelch closes on the item after it opened. Extended:
// squelch_sob on the first item output open (pre included), squelch_eob on
// the first item output closed.
struct Edge {
  enum Kind { SOB, EOB };
  size_t index = 0;
  Kind kind = SOB;
  bool operator==(const Edge &) const = default;
};

// The quantile NOISE_QUANTILE of the mean of n independent unit-mean
// exponential variates (the power of complex Gaussian noise), relative to
// the mean (Wilson-Hilferty).
double noise_quantile_ratio(unsigned n);

class PowerSquelch {
public:
  // Throws std::invalid_argument for a non-finite threshold, alpha outside
  // (0, 1], ramp above MAX_RAMP, pre with a ramp, or for NOISE_FLOOR a
  // noise_block of 0 or noise_blocks outside [1, MAX_NOISE_BLOCKS].
  explicit PowerSquelch(const SquelchConfig &config);
  PowerSquelch(const PowerSquelch &) = delete;
  PowerSquelch &operator=(const PowerSquelch &) = delete;

  // Gate n items in place: analyse(), then gate() them. Without pre every
  // item analysed is final at once. Throws std::logic_error with pre, and
  // otherwise as analyse() does.
  void process(v1::SampleFormat format, std::span<void *const> channels,
               size_t n, std::optional<size_t> trigger_channel,
               std::vector<Edge> &edges);

  // Run the squelch over the next n items, deciding their gains without
  // changing them. Each of channels holds n samples of format (CF32, CS16,
  // CS8 or CU8). The power driving the squelch is the per-sample maximum of
  // |x|^2 over the channels, or that of trigger_channel alone. Throws
  // std::invalid_argument for an unsupported format, no channels, a null
  // channel or a trigger_channel out of range; the state is unchanged.
  void analyse(v1::SampleFormat format, std::span<void *const> channels,
               size_t n, std::optional<size_t> trigger_channel);
  // Analysed items whose gain is final and that are not yet gated: all
  // but the last pre analysed, or all after flush().
  size_t ready() const;
  // Make every analysed item final, as though the squelch did not open
  // within the pre items after them.
  void flush();
  // Gate the next n ready items in place, in the channels' buffers (which
  // need not be those analysed): closed samples become the format's zero
  // (CU8: 127), ramp samples are scaled by the envelope and open samples
  // are left untouched; every channel alike. Edges are appended in index
  // order. Throws std::invalid_argument as analyse() does, or for n above
  // ready(); nothing is gated.
  void gate(v1::SampleFormat format, std::span<void *const> channels, size_t n,
            std::vector<Edge> &edges);

  // Back to the initial state: muted, filtered power zero, nothing
  // analysed, and with NOISE_FLOOR no floor (warming up). The counts are
  // kept.
  void reset();
  // Change the filter gain or hold for the items that follow, keeping the
  // state, as GNU Radio's set_alpha does. Throws std::invalid_argument for
  // alpha outside (0, 1]; the config is unchanged.
  void set_alpha(double alpha);
  void set_hold(unsigned hold);
  // Change pre (ramp 0 only; throws std::invalid_argument otherwise) or
  // min_open for the items that follow. Items already final stay so.
  void set_pre(unsigned pre);
  void set_min_open(unsigned min_open);
  // Change the floor estimate's block size and count. The floor in use is
  // kept; a partial block restarts, and with a new count so does the
  // history, the floor being re-estimated once it is full again. Throws
  // std::invalid_argument as the constructor does; the config is unchanged.
  void set_noise_window(unsigned block, unsigned blocks);
  // Open or opening (GNU Radio's unmuted()), at the last item analysed.
  bool open() const;
  // NOISE_FLOOR: whether the floor estimate is not yet available, so every
  // item passes.
  bool warming_up() const;
  // The estimated noise floor, dBFS (mean |x|^2, full scale 1), once known.
  std::optional<double> noise_floor_db() const;
  const SquelchConfig &config() const { return config_; }
  // Items output with a non-zero gain, and times the squelch began to open
  // (extended: times the output opened), since construction.
  uint64_t passed() const { return passed_; }
  uint64_t opens() const { return opens_; }

private:
  enum class State { MUTED, ATTACK, UNMUTED, DECAY };

  void check(v1::SampleFormat format, std::span<void *const> channels, size_t n,
             std::optional<size_t> trigger) const;
  void power(v1::SampleFormat format, std::span<void *const> channels,
             size_t offset, size_t n, std::optional<size_t> trigger);
  void run(size_t n, float *gains);
  // Filter n powers and decide their gains.
  void steps(const float *power, size_t n, float *gains);
  // Decide the gain of the next item, its power already filtered.
  void step(float &gain);
  void open_ahead(uint64_t item);
  void add_block(float mean);
  void estimate();
  // Update sorted_ by removed_ and added_; false if a removed mean is not
  // in it.
  bool update_sorted();
  void invalidate_sorted();
  void scale(v1::SampleFormat format, std::span<void *const> channels,
             size_t offset, size_t n, const float *gains);

  SquelchConfig config_;
  bool extended_;
  double ratio_;
  double threshold_;
  double one_minus_alpha_;
  std::vector<float> window_;

  State state_ = State::MUTED;
  double pwr_ = 0.0;
  unsigned ramped_ = 0;
  unsigned held_ = 0;
  unsigned opened_ = 0;
  float envelope_ = 0.0f;
  bool tag_next_unmuted_ = true;
  uint64_t passed_ = 0;
  uint64_t opens_ = 0;

  // Items analysed, final and gated since the reset; gains_[k] is the gain
  // of item gated_ + k.
  uint64_t analysed_ = 0;
  uint64_t final_ = 0;
  uint64_t gated_ = 0;
  std::vector<float> gains_;
  // GNU Radio edges by item, until gated.
  std::vector<std::pair<uint64_t, Edge::Kind>> edges_;
  bool output_open_ = false;

  // Noise floor estimate: block means of the trigger power in a ring.
  std::vector<float> means_;
  // The window sorted as of the last estimate, while sorted_valid_, and
  // the means that left and entered it since.
  std::vector<float> sorted_;
  bool sorted_valid_ = false;
  std::vector<float> removed_;
  std::vector<float> added_;
  std::vector<float> merged_;
  size_t next_mean_ = 0;
  size_t filled_ = 0;
  size_t since_estimate_ = 0;
  double sum_ = 0.0;
  unsigned summed_ = 0;
  std::optional<double> floor_;

  struct VolkFree {
    void operator()(void *p) const;
  };
  template <typename T> using Buffer = std::unique_ptr<T[], VolkFree>;
  Buffer<float> samples_; // two floats per item of a block
  Buffer<float> mag_;
  Buffer<float> pwr_block_;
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
