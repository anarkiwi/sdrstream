#include "sdrstream/dsp/squelch.hpp"

#include "sdrstream/wire/wire.hpp"

#include <volk/volk.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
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

void check_alpha(double alpha) {
  if (!(alpha > 0.0 && alpha <= 1.0)) {
    throw std::invalid_argument("squelch alpha must be in (0, 1]");
  }
}

} // namespace

PowerSquelch::PowerSquelch(const SquelchConfig &config) : config_(config) {
  if (!std::isfinite(config.threshold_db)) {
    throw std::invalid_argument("squelch threshold must be finite");
  }
  check_alpha(config.alpha);
  if (config.ramp > MAX_RAMP) {
    throw std::invalid_argument("squelch ramp too long");
  }
  threshold_ = std::pow(10.0, config.threshold_db / 10);
  one_minus_alpha_ = 1.0 - config.alpha;
  window_.resize(config.ramp + 1);
  for (unsigned k = 0; k <= config.ramp && config.ramp > 0; ++k) {
    window_[k] = static_cast<float>(
        0.5 - std::cos(std::numbers::pi * k / config.ramp) / 2.0);
  }
  samples_.reset(alloc<float>(2 * BLOCK));
  mag_.reset(alloc<float>(BLOCK));
  pwr_block_.reset(alloc<float>(BLOCK));
  gain_.reset(alloc<float>(BLOCK));
  bytes_.reset(alloc<int8_t>(2 * BLOCK));
  reset();
}

void PowerSquelch::VolkFree::operator()(void *p) const { volk_free(p); }

void PowerSquelch::reset() {
  state_ = State::MUTED;
  pwr_ = 0.0;
  ramped_ = 0;
  held_ = 0;
  envelope_ = config_.ramp ? 0.0f : 1.0f;
  tag_next_unmuted_ = true;
}

void PowerSquelch::set_alpha(double alpha) {
  check_alpha(alpha);
  config_.alpha = alpha;
  one_minus_alpha_ = 1.0 - alpha;
}

void PowerSquelch::set_hold(unsigned hold) { config_.hold = hold; }

bool PowerSquelch::open() const {
  return state_ == State::UNMUTED || state_ == State::ATTACK;
}

void PowerSquelch::process(v1::SampleFormat format,
                           std::span<void *const> channels, size_t n,
                           std::optional<size_t> trigger_channel,
                           std::vector<Edge> &edges) {
  if (wire::sample_size(format) == 0) {
    throw std::invalid_argument("unsupported sample format");
  }
  if (channels.empty()) {
    throw std::invalid_argument("no channels");
  }
  if (trigger_channel && *trigger_channel >= channels.size()) {
    throw std::invalid_argument("trigger channel out of range");
  }
  if (n > 0 && std::ranges::find(channels, nullptr) != channels.end()) {
    throw std::invalid_argument("null channel buffer");
  }
  for (size_t offset = 0; offset < n; offset += BLOCK) {
    const size_t len = std::min(BLOCK, n - offset);
    power(format, channels, offset, len, trigger_channel);
    run(offset, len, edges);
    gate(format, channels, offset, len);
  }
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
    const float *cf = static_cast<const float *>(in);
    if (format != v1::CF32) {
      to_cf32(format, in, samples_.get(), bytes_.get(), n);
      cf = samples_.get();
    }
    float *dst = c == first ? pwr_block_.get() : mag_.get();
    volk_32fc_magnitude_squared_32f(
        dst, reinterpret_cast<const lv_32fc_t *>(cf), static_cast<unsigned>(n));
    if (c != first) {
      volk_32f_x2_max_32f(pwr_block_.get(), pwr_block_.get(), mag_.get(),
                          static_cast<unsigned>(n));
    }
  }
}

void PowerSquelch::run(size_t offset, size_t n, std::vector<Edge> &edges) {
  const unsigned ramp = config_.ramp;
  for (size_t i = 0; i < n; ++i) {
    pwr_ = config_.alpha * static_cast<double>(pwr_block_[i]) +
           one_minus_alpha_ * pwr_;
    const bool mute = pwr_ < threshold_;
    switch (state_) {
    case State::MUTED:
      if (!mute) {
        ++opens_;
        state_ = ramp ? State::ATTACK : State::UNMUTED;
        if (state_ == State::UNMUTED) {
          tag_next_unmuted_ = true;
        }
      }
      break;
    case State::UNMUTED:
      if (tag_next_unmuted_) {
        tag_next_unmuted_ = false;
        edges.push_back({offset + i, Edge::SOB});
      }
      if (!mute) {
        held_ = 0;
      } else if (held_ < config_.hold) {
        ++held_;
      } else {
        held_ = 0;
        state_ = ramp ? State::DECAY : State::MUTED;
        if (state_ == State::MUTED) {
          edges.push_back({offset + i, Edge::EOB});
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
        edges.push_back({offset + i, Edge::EOB});
      }
      break;
    }
    gain_[i] = state_ == State::MUTED ? 0.0f : envelope_;
    passed_ += gain_[i] != 0.0f;
  }
}

void PowerSquelch::gate(v1::SampleFormat format,
                        std::span<void *const> channels, size_t offset,
                        size_t n) {
  const size_t sample_bytes = wire::sample_size(format);
  size_t start = 0;
  while (start < n) {
    const float g = gain_[start];
    const bool flat = g == 0.0f || g == 1.0f;
    size_t end = start + 1;
    if (flat) {
      while (end < n && gain_[end] == g) {
        ++end;
      }
    } else {
      while (end < n && gain_[end] != 0.0f && gain_[end] != 1.0f) {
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
        volk_32fc_32f_multiply_32fc(c, c, gain_.get() + start,
                                    static_cast<unsigned>(len));
      } else if (!flat) {
        to_cf32(format, p, samples_.get(), bytes_.get(), len);
        auto *c = reinterpret_cast<lv_32fc_t *>(samples_.get());
        volk_32fc_32f_multiply_32fc(c, c, gain_.get() + start,
                                    static_cast<unsigned>(len));
        wire::convert(v1::CF32, samples_.get(), format, p, len);
      }
    }
    start = end;
  }
}

} // namespace sdrstream::dsp
