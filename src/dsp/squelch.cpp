#include "sdrstream/dsp/squelch.hpp"

#include "sdrstream/wire/wire.hpp"

#include <volk/volk.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <numbers>
#include <stdexcept>

namespace sdrstream::dsp {

namespace {

constexpr size_t BLOCK = 8192;

template <typename T> T *alloc(size_t n) {
  auto *p = static_cast<T *>(volk_malloc(n * sizeof(T), volk_get_alignment()));
  if (p == nullptr) {
    throw std::bad_alloc();
  }
  return p;
}

// |x|^2 of each byte value of an 8-bit format's scalar, scaled as to_cf32
// scales it.
std::array<float, 256> byte_squares(v1::SampleFormat format) {
  std::array<uint8_t, 256> bytes{};
  for (size_t b = 0; b < bytes.size(); ++b) {
    bytes[b] = static_cast<uint8_t>(b);
  }
  std::array<float, 256> values{};
  std::array<int8_t, 256> scratch{};
  to_cf32(format, bytes.data(), values.data(), scratch.data(), 128);
  for (auto &v : values) {
    v *= v;
  }
  return values;
}

const std::array<float, 256> &squares(v1::SampleFormat format) {
  static const auto cs8 = byte_squares(v1::CS8);
  static const auto cu8 = byte_squares(v1::CU8);
  return format == v1::CS8 ? cs8 : cu8;
}

void byte_power(v1::SampleFormat format, const void *in, float *out, size_t n) {
  const auto &sq = squares(format);
  const auto *b = static_cast<const uint8_t *>(in);
  for (size_t i = 0; i < n; ++i) {
    out[i] = sq[b[2 * i]] + sq[b[2 * i + 1]];
  }
}

void fill_zero(v1::SampleFormat format, void *p, size_t n) {
  const size_t bytes = n * wire::sample_size(format);
  std::memset(p, format == v1::CU8 ? 127 : 0, bytes);
}

} // namespace

void to_cf32(v1::SampleFormat format, const void *in, float *out,
             int8_t *scratch, size_t n) {
  const auto points = static_cast<unsigned>(2 * n);
  switch (format) {
  case v1::CS16:
    volk_16i_s32f_convert_32f(out, static_cast<const int16_t *>(in), 32767.0f,
                              points);
    return;
  case v1::CS8:
    volk_8i_s32f_convert_32f(out, static_cast<const int8_t *>(in), 127.0f,
                             points);
    return;
  case v1::CF32:
    std::memcpy(out, in, n * 2 * sizeof(float));
    return;
  case v1::CU8: {
    // (v - 127.5) / 127.5 == (v - 128) / 127.5 + 0.5 / 127.5, and v ^ 0x80
    // read as int8 is v - 128.
    const auto *u = static_cast<const uint8_t *>(in);
    for (size_t i = 0; i < 2 * n; ++i) {
      scratch[i] = static_cast<int8_t>(u[i] ^ 0x80u);
    }
    volk_8i_s32f_convert_32f(out, scratch, 127.5f, points);
    volk_32f_s32f_add_32f(out, out, 0.5f / 127.5f, points);
    return;
  }
  default:
    throw std::invalid_argument("unsupported sample format");
  }
}

double alpha_from_tau(double tau_seconds, double rate) {
  if (!(tau_seconds > 0.0) || !(rate > 0.0) || !std::isfinite(tau_seconds) ||
      !std::isfinite(rate)) {
    throw std::invalid_argument("tau and rate must be positive");
  }
  return 1.0 - std::exp(-1.0 / (tau_seconds * rate));
}

namespace {

// The standard normal quantile of NOISE_QUANTILE.
constexpr double kQuantileZ = -0.6744897501960817;
static_assert(NOISE_QUANTILE == 0.25);
// The lowest floor estimated, so that silence keeps the squelch closed.
constexpr double kMinFloor = 1e-20;

void check_alpha(double alpha) {
  if (!(alpha > 0.0 && alpha <= 1.0)) {
    throw std::invalid_argument("squelch alpha must be in (0, 1]");
  }
}

void check_pre(unsigned pre, unsigned ramp) {
  if (pre > 0 && ramp > 0) {
    throw std::invalid_argument("squelch pre needs ramp 0");
  }
}

void check_noise_window(unsigned block, unsigned blocks) {
  if (block == 0 || blocks == 0 || blocks > MAX_NOISE_BLOCKS) {
    throw std::invalid_argument("squelch noise window out of range");
  }
}

} // namespace

bool extended(const SquelchConfig &config) {
  return config.reference == Reference::NOISE_FLOOR || config.pre > 0 ||
         config.min_open > 0;
}

double noise_quantile_ratio(unsigned n) {
  const double v = 1.0 / (9.0 * std::max(n, 1u));
  const double c = 1.0 - v + kQuantileZ * std::sqrt(v);
  return std::max(c * c * c, 1e-6);
}

PowerSquelch::PowerSquelch(const SquelchConfig &config)
    : config_(config), extended_(extended(config)) {
  if (!std::isfinite(config.threshold_db)) {
    throw std::invalid_argument("squelch threshold must be finite");
  }
  check_alpha(config.alpha);
  if (config.ramp > MAX_RAMP) {
    throw std::invalid_argument("squelch ramp too long");
  }
  check_pre(config.pre, config.ramp);
  ratio_ = std::pow(10.0, config.threshold_db / 10);
  threshold_ = ratio_;
  if (config.reference == Reference::NOISE_FLOOR) {
    check_noise_window(config.noise_block, config.noise_blocks);
    means_.assign(config.noise_blocks, 0.0f);
    sorted_.reserve(config.noise_blocks);
  }
  one_minus_alpha_ = 1.0 - config.alpha;
  window_.resize(config.ramp + 1);
  for (unsigned k = 0; k <= config.ramp && config.ramp > 0; ++k) {
    window_[k] = static_cast<float>(
        0.5 - std::cos(std::numbers::pi * k / config.ramp) / 2.0);
  }
  samples_.reset(alloc<float>(2 * BLOCK));
  mag_.reset(alloc<float>(BLOCK));
  pwr_block_.reset(alloc<float>(BLOCK));
  bytes_.reset(alloc<int8_t>(2 * BLOCK));
  reset();
}

void PowerSquelch::VolkFree::operator()(void *p) const { volk_free(p); }

void PowerSquelch::reset() {
  state_ = State::MUTED;
  pwr_ = 0.0;
  ramped_ = 0;
  held_ = 0;
  opened_ = 0;
  envelope_ = config_.ramp ? 0.0f : 1.0f;
  tag_next_unmuted_ = true;
  analysed_ = final_ = gated_ = 0;
  gains_.clear();
  edges_.clear();
  output_open_ = false;
  next_mean_ = filled_ = since_estimate_ = 0;
  invalidate_sorted();
  sum_ = 0.0;
  summed_ = 0;
  floor_.reset();
}

bool PowerSquelch::update_sorted() {
  std::sort(removed_.begin(), removed_.end());
  std::sort(added_.begin(), added_.end());
  merged_.resize(sorted_.size() - removed_.size() + added_.size());
  auto from = sorted_.cbegin();
  auto to = merged_.begin();
  auto r = removed_.cbegin();
  auto a = added_.cbegin();
  // Copy the runs of the old window between the means removed and added.
  while (r != removed_.cend() || a != added_.cend()) {
    if (r != removed_.cend() && (a == added_.cend() || *r <= *a)) {
      const auto at = std::lower_bound(from, sorted_.cend(), *r);
      if (at == sorted_.cend() || *at != *r) {
        return false;
      }
      to = std::copy(from, at, to);
      from = at + 1;
      ++r;
    } else {
      const auto at = std::lower_bound(from, sorted_.cend(), *a);
      to = std::copy(from, at, to);
      *to++ = *a++;
      from = at;
    }
  }
  std::copy(from, sorted_.cend(), to);
  sorted_.swap(merged_);
  return true;
}

void PowerSquelch::invalidate_sorted() {
  sorted_valid_ = false;
  removed_.clear();
  added_.clear();
}

void PowerSquelch::set_alpha(double alpha) {
  check_alpha(alpha);
  config_.alpha = alpha;
  one_minus_alpha_ = 1.0 - alpha;
}

void PowerSquelch::set_hold(unsigned hold) { config_.hold = hold; }

void PowerSquelch::set_pre(unsigned pre) {
  check_pre(pre, config_.ramp);
  config_.pre = pre;
  final_ = std::max(final_, analysed_ - std::min<uint64_t>(pre, analysed_));
}

void PowerSquelch::set_min_open(unsigned min_open) {
  config_.min_open = min_open;
}

void PowerSquelch::set_noise_window(unsigned block, unsigned blocks) {
  check_noise_window(block, blocks);
  if (config_.reference != Reference::NOISE_FLOOR) {
    config_.noise_block = block;
    config_.noise_blocks = blocks;
    return;
  }
  if (blocks != config_.noise_blocks) {
    means_.assign(blocks, 0.0f);
    sorted_.reserve(blocks);
    next_mean_ = filled_ = since_estimate_ = 0;
    invalidate_sorted();
  }
  config_.noise_block = block;
  config_.noise_blocks = blocks;
  sum_ = 0.0;
  summed_ = 0;
}

bool PowerSquelch::open() const {
  return warming_up() || state_ == State::UNMUTED || state_ == State::ATTACK;
}

bool PowerSquelch::warming_up() const {
  return config_.reference == Reference::NOISE_FLOOR && !floor_;
}

std::optional<double> PowerSquelch::noise_floor_db() const {
  if (!floor_) {
    return std::nullopt;
  }
  return 10.0 * std::log10(*floor_);
}

size_t PowerSquelch::ready() const {
  return static_cast<size_t>(final_ - gated_);
}

void PowerSquelch::flush() { final_ = analysed_; }

void PowerSquelch::check(v1::SampleFormat format,
                         std::span<void *const> channels, size_t n,
                         std::optional<size_t> trigger) const {
  if (wire::sample_size(format) == 0) {
    throw std::invalid_argument("unsupported sample format");
  }
  if (channels.empty()) {
    throw std::invalid_argument("no channels");
  }
  if (trigger && *trigger >= channels.size()) {
    throw std::invalid_argument("trigger channel out of range");
  }
  if (n > 0 && std::ranges::find(channels, nullptr) != channels.end()) {
    throw std::invalid_argument("null channel buffer");
  }
}

void PowerSquelch::process(v1::SampleFormat format,
                           std::span<void *const> channels, size_t n,
                           std::optional<size_t> trigger_channel,
                           std::vector<Edge> &edges) {
  if (config_.pre > 0) {
    throw std::logic_error("a squelch with pre needs analyse() and gate()");
  }
  analyse(format, channels, n, trigger_channel);
  gate(format, channels, n, edges);
}

void PowerSquelch::analyse(v1::SampleFormat format,
                           std::span<void *const> channels, size_t n,
                           std::optional<size_t> trigger_channel) {
  check(format, channels, n, trigger_channel);
  const size_t pending = static_cast<size_t>(analysed_ - gated_);
  gains_.resize(pending + n);
  for (size_t offset = 0; offset < n; offset += BLOCK) {
    const size_t len = std::min(BLOCK, n - offset);
    power(format, channels, offset, len, trigger_channel);
    run(len, gains_.data() + pending + offset);
  }
  final_ =
      std::max(final_, analysed_ - std::min<uint64_t>(config_.pre, analysed_));
}

void PowerSquelch::power(v1::SampleFormat format,
                         std::span<void *const> channels, size_t offset,
                         size_t n, std::optional<size_t> trigger) {
  const size_t sample_bytes = wire::sample_size(format);
  const size_t first = trigger.value_or(0);
  const size_t last = trigger ? first + 1 : channels.size();
  for (size_t c = first; c < last; ++c) {
    const void *in =
        static_cast<const uint8_t *>(channels[c]) + offset * sample_bytes;
    float *dst = c == first ? pwr_block_.get() : mag_.get();
    if (format == v1::CS8 || format == v1::CU8) {
      byte_power(format, in, dst, n);
    } else {
      const float *cf = static_cast<const float *>(in);
      if (format != v1::CF32) {
        to_cf32(format, in, samples_.get(), bytes_.get(), n);
        cf = samples_.get();
      }
      volk_32fc_magnitude_squared_32f(dst,
                                      reinterpret_cast<const lv_32fc_t *>(cf),
                                      static_cast<unsigned>(n));
    }
    if (c != first) {
      volk_32f_x2_max_32f(pwr_block_.get(), pwr_block_.get(), mag_.get(),
                          static_cast<unsigned>(n));
    }
  }
}

void PowerSquelch::run(size_t n, float *gains) {
  if (config_.reference != Reference::NOISE_FLOOR) {
    steps(pwr_block_.get(), n, gains);
    return;
  }
  // Split at block boundaries: each block's items are gated against the
  // floor estimated before it, then added to the estimate.
  size_t i = 0;
  while (i < n) {
    const size_t len = std::min<size_t>(n - i, config_.noise_block - summed_);
    steps(pwr_block_.get() + i, len, gains + i);
    float sum = 0.0f;
    volk_32f_accumulator_s32f(&sum, pwr_block_.get() + i,
                              static_cast<unsigned>(len));
    sum_ += sum;
    summed_ += static_cast<unsigned>(len);
    if (summed_ == config_.noise_block) {
      add_block(static_cast<float>(sum_ / config_.noise_block));
      sum_ = 0.0;
      summed_ = 0;
    }
    i += len;
  }
}

void PowerSquelch::add_block(float mean) {
  const size_t blocks = config_.noise_blocks;
  // NaN would break the ordering of the window.
  if (std::isnan(mean)) {
    mean = std::numeric_limits<float>::infinity();
  }
  if (sorted_valid_) {
    if (filled_ == blocks) {
      removed_.push_back(means_[next_mean_]);
    }
    added_.push_back(mean);
  }
  means_[next_mean_] = mean;
  next_mean_ = (next_mean_ + 1) % blocks;
  filled_ = std::min(filled_ + 1, blocks);
  if (filled_ < blocks) {
    return;
  }
  // Re-estimating every 1/64 of the window bounds the cost per item.
  const size_t every = std::max<size_t>(1, blocks / 64);
  if (!floor_ || ++since_estimate_ >= every) {
    since_estimate_ = 0;
    estimate();
  }
}

void PowerSquelch::estimate() {
  // The window sorted: in full the first time, then updated by the blocks
  // that left and entered it since the last estimate.
  if (!sorted_valid_ || !update_sorted()) {
    sorted_.assign(means_.begin(), means_.begin() + filled_);
    std::sort(sorted_.begin(), sorted_.end());
    sorted_valid_ = true;
  }
  removed_.clear();
  added_.clear();
  const auto k = static_cast<size_t>(NOISE_QUANTILE * (filled_ - 1));
  floor_ = std::max(sorted_[k] / noise_quantile_ratio(config_.noise_block),
                    kMinFloor);
  threshold_ = *floor_ * ratio_;
}

void PowerSquelch::open_ahead(uint64_t item) {
  const uint64_t from =
      std::max(final_, item - std::min<uint64_t>(config_.pre, item));
  for (uint64_t j = from; j < item; ++j) {
    gains_[j - gated_] = 1.0f;
  }
}

void PowerSquelch::steps(const float *power, size_t n, float *gains) {
  const double alpha = config_.alpha;
  if (warming_up()) {
    for (size_t i = 0; i < n; ++i) {
      pwr_ = alpha * static_cast<double>(power[i]) + one_minus_alpha_ * pwr_;
    }
    std::fill(gains, gains + n, 1.0f);
    analysed_ += n;
    return;
  }
  size_t i = 0;
  while (i < n) {
    if (state_ != State::MUTED) {
      pwr_ = alpha * static_cast<double>(power[i]) + one_minus_alpha_ * pwr_;
      step(gains[i++]);
      continue;
    }
    // Muted until the filtered power reaches the threshold.
    double pwr = pwr_;
    size_t end = i;
    for (; end < n; ++end) {
      pwr = alpha * static_cast<double>(power[end]) + one_minus_alpha_ * pwr;
      if (!(pwr < threshold_)) {
        break;
      }
    }
    std::fill(gains + i, gains + end, 0.0f);
    analysed_ += end - i;
    pwr_ = pwr;
    if (end < n) {
      step(gains[end]);
    }
    i = end + 1;
  }
}

void PowerSquelch::step(float &gain) {
  const unsigned ramp = config_.ramp;
  const uint64_t item = analysed_++;
  const bool mute = pwr_ < threshold_;
  const bool was_open = state_ != State::MUTED;
  switch (state_) {
  case State::MUTED:
    if (!mute) {
      if (!extended_) {
        ++opens_;
      }
      opened_ = 1;
      state_ = ramp ? State::ATTACK : State::UNMUTED;
      if (state_ == State::UNMUTED) {
        tag_next_unmuted_ = true;
      }
      open_ahead(item);
    }
    break;
  case State::UNMUTED:
    if (tag_next_unmuted_) {
      tag_next_unmuted_ = false;
      if (!extended_) {
        edges_.emplace_back(item, Edge::SOB);
      }
    }
    if (!mute) {
      held_ = 0;
    } else if (held_ < config_.hold) {
      ++held_;
    } else if (opened_ >= config_.min_open) {
      held_ = 0;
      state_ = ramp ? State::DECAY : State::MUTED;
      if (state_ == State::MUTED && !extended_) {
        edges_.emplace_back(item, Edge::EOB);
      }
    }
    break;
  case State::ATTACK:
    envelope_ = window_[++ramped_];
    if (ramped_ >= ramp) {
      state_ = State::UNMUTED;
      tag_next_unmuted_ = true;
      envelope_ = 1.0f;
    }
    break;
  case State::DECAY:
    envelope_ = window_[--ramped_];
    if (ramped_ == 0) {
      state_ = State::MUTED;
      if (!extended_) {
        edges_.emplace_back(item, Edge::EOB);
      }
    }
    break;
  }
  if (was_open && state_ != State::MUTED && opened_ < config_.min_open) {
    ++opened_;
  }
  gain = state_ == State::MUTED ? 0.0f : envelope_;
}

void PowerSquelch::gate(v1::SampleFormat format,
                        std::span<void *const> channels, size_t n,
                        std::vector<Edge> &edges) {
  check(format, channels, n, std::nullopt);
  if (n > ready()) {
    throw std::invalid_argument("squelch items not ready to gate");
  }
  const float *gains = gains_.data();
  if (extended_) {
    for (size_t k = 0; k < n;) {
      size_t end = k;
      if (output_open_) {
        while (end < n && gains[end] != 0.0f) {
          ++end;
        }
        passed_ += end - k;
      } else {
        while (end < n && gains[end] == 0.0f) {
          ++end;
        }
      }
      if (end < n) {
        output_open_ = !output_open_;
        edges.push_back({end, output_open_ ? Edge::SOB : Edge::EOB});
        opens_ += output_open_;
      }
      k = end;
    }
  } else {
    size_t used = 0;
    while (used < edges_.size() && edges_[used].first < gated_ + n) {
      edges.push_back({static_cast<size_t>(edges_[used].first - gated_),
                       edges_[used].second});
      ++used;
    }
    edges_.erase(edges_.begin(), edges_.begin() + static_cast<long>(used));
    passed_ += static_cast<uint64_t>(
        std::count_if(gains, gains + n, [](float g) { return g != 0.0f; }));
  }
  for (size_t offset = 0; offset < n; offset += BLOCK) {
    const size_t len = std::min(BLOCK, n - offset);
    scale(format, channels, offset, len, gains + offset);
  }
  gains_.erase(gains_.begin(), gains_.begin() + static_cast<long>(n));
  gated_ += n;
}

void PowerSquelch::scale(v1::SampleFormat format,
                         std::span<void *const> channels, size_t offset,
                         size_t n, const float *gains) {
  const size_t sample_bytes = wire::sample_size(format);
  size_t start = 0;
  while (start < n) {
    const float g = gains[start];
    const bool flat = g == 0.0f || g == 1.0f;
    size_t end = start + 1;
    if (flat) {
      while (end < n && gains[end] == g) {
        ++end;
      }
    } else {
      while (end < n && gains[end] != 0.0f && gains[end] != 1.0f) {
        ++end;
      }
    }
    const size_t len = end - start;
    for (void *channel : channels) {
      auto *p =
          static_cast<uint8_t *>(channel) + (offset + start) * sample_bytes;
      if (g == 0.0f) {
        fill_zero(format, p, len);
      } else if (!flat && format == v1::CF32) {
        auto *c = reinterpret_cast<lv_32fc_t *>(p);
        volk_32fc_32f_multiply_32fc(c, c, gains + start,
                                    static_cast<unsigned>(len));
      } else if (!flat) {
        to_cf32(format, p, samples_.get(), bytes_.get(), len);
        auto *c = reinterpret_cast<lv_32fc_t *>(samples_.get());
        volk_32fc_32f_multiply_32fc(c, c, gains + start,
                                    static_cast<unsigned>(len));
        wire::convert(v1::CF32, samples_.get(), format, p, len);
      }
    }
    start = end;
  }
}

} // namespace sdrstream::dsp
