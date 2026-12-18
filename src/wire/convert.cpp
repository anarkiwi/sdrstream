#include "sdrstream/wire/wire.hpp"

#include <algorithm>
#include <array>
#include <cstring>
#include <stdexcept>

namespace sdrstream::wire {

namespace {

struct Scale {
  float scale;
  float offset;
  float lo;
  float hi;
};

constexpr Scale CS16_SCALE{32767.0f, 0.0f, -32768.0f, 32767.0f};
constexpr Scale CS8_SCALE{127.0f, 0.0f, -128.0f, 127.0f};
constexpr Scale CU8_SCALE{127.5f, 127.5f, 0.0f, 255.0f};

template <typename T>
void int_to_float(const T *in, float *out, size_t n, Scale s) {
  const float inv = 1.0f / s.scale;
  for (size_t i = 0; i < n; ++i) {
    out[i] = (static_cast<float>(in[i]) - s.offset) * inv;
  }
}

// Saturating, rounding half away from zero; NaN becomes the low limit.
template <typename T>
void float_to_int(const float *in, T *out, size_t n, Scale s) {
  for (size_t i = 0; i < n; ++i) {
    float v = in[i] * s.scale + s.offset;
    v = v > s.lo ? v : s.lo;
    v = v < s.hi ? v : s.hi;
    out[i] = static_cast<T>(v + (v >= 0.0f ? 0.5f : -0.5f));
  }
}

// Scalars (two per complex sample) of a format to float.
void to_float(v1::SampleFormat from, const void *in, float *out, size_t n) {
  switch (from) {
  case v1::CF32:
    std::memcpy(out, in, n * sizeof(float));
    return;
  case v1::CS16:
    int_to_float(static_cast<const int16_t *>(in), out, n, CS16_SCALE);
    return;
  case v1::CS8:
    int_to_float(static_cast<const int8_t *>(in), out, n, CS8_SCALE);
    return;
  case v1::CU8:
    int_to_float(static_cast<const uint8_t *>(in), out, n, CU8_SCALE);
    return;
  default:
    throw std::invalid_argument("unsupported sample format");
  }
}

void from_float(const float *in, v1::SampleFormat to, void *out, size_t n) {
  switch (to) {
  case v1::CF32:
    std::memcpy(out, in, n * sizeof(float));
    return;
  case v1::CS16:
    float_to_int(in, static_cast<int16_t *>(out), n, CS16_SCALE);
    return;
  case v1::CS8:
    float_to_int(in, static_cast<int8_t *>(out), n, CS8_SCALE);
    return;
  case v1::CU8:
    float_to_int(in, static_cast<uint8_t *>(out), n, CU8_SCALE);
    return;
  default:
    throw std::invalid_argument("unsupported sample format");
  }
}

// Every conversion from an 8-bit format, tabulated over all byte values with
// the float path so results are identical to it.
struct ByteLut {
  std::array<uint8_t, 256> byte;
  std::array<int16_t, 256> cs16;
  std::array<float, 256> cf32;
};

ByteLut make_byte_lut(v1::SampleFormat from) {
  std::array<uint8_t, 256> in;
  for (size_t i = 0; i < in.size(); ++i) {
    in[i] = static_cast<uint8_t>(i);
  }
  ByteLut lut;
  to_float(from, in.data(), lut.cf32.data(), in.size());
  from_float(lut.cf32.data(), from == v1::CS8 ? v1::CU8 : v1::CS8,
             lut.byte.data(), in.size());
  from_float(lut.cf32.data(), v1::CS16, lut.cs16.data(), in.size());
  return lut;
}

const ByteLut &byte_lut(v1::SampleFormat from) {
  static const ByteLut cs8 = make_byte_lut(v1::CS8);
  static const ByteLut cu8 = make_byte_lut(v1::CU8);
  return from == v1::CS8 ? cs8 : cu8;
}

template <typename T>
void lut_convert(const std::array<T, 256> &lut, const void *in, void *out,
                 size_t n) {
  const auto *i = static_cast<const uint8_t *>(in);
  auto *o = static_cast<T *>(out);
  for (size_t k = 0; k < n; ++k) {
    o[k] = lut[i[k]];
  }
}

template <size_t B>
void interleave_fixed(std::span<const void *const> channels, void *out,
                      size_t n) {
  const size_t nch = channels.size();
  auto *o = static_cast<uint8_t *>(out);
  for (size_t c = 0; c < nch; ++c) {
    const auto *in = static_cast<const uint8_t *>(channels[c]);
    for (size_t i = 0; i < n; ++i) {
      std::memcpy(o + (i * nch + c) * B, in + i * B, B);
    }
  }
}

template <size_t B>
void deinterleave_fixed(const void *in, std::span<void *const> channels,
                        size_t n) {
  const size_t nch = channels.size();
  const auto *src = static_cast<const uint8_t *>(in);
  for (size_t c = 0; c < nch; ++c) {
    auto *o = static_cast<uint8_t *>(channels[c]);
    for (size_t i = 0; i < n; ++i) {
      std::memcpy(o + i * B, src + (i * nch + c) * B, B);
    }
  }
}

} // namespace

size_t sample_size(v1::SampleFormat format) {
  switch (format) {
  case v1::CF32:
    return 8;
  case v1::CS16:
    return 4;
  case v1::CS8:
  case v1::CU8:
    return 2;
  default:
    return 0;
  }
}

std::string sigmf_datatype(v1::SampleFormat format) {
  switch (format) {
  case v1::CF32:
    return "cf32_le";
  case v1::CS16:
    return "ci16_le";
  case v1::CS8:
    return "ci8";
  case v1::CU8:
    return "cu8";
  default:
    return "";
  }
}

v1::SampleFormat format_from_sigmf(std::string_view datatype) {
  for (auto f : {v1::CF32, v1::CS16, v1::CS8, v1::CU8}) {
    if (datatype == sigmf_datatype(f)) {
      return f;
    }
  }
  return v1::FORMAT_UNSPECIFIED;
}

void convert(v1::SampleFormat from, const void *in, v1::SampleFormat to,
             void *out, size_t n) {
  if (sample_size(from) == 0 || sample_size(to) == 0) {
    throw std::invalid_argument("unsupported sample format");
  }
  if (from == to) {
    std::memmove(out, in, n * sample_size(from));
    return;
  }
  const size_t scalars = n * 2;
  if (from == v1::CS8 || from == v1::CU8) {
    const ByteLut &lut = byte_lut(from);
    switch (to) {
    case v1::CF32:
      lut_convert(lut.cf32, in, out, scalars);
      return;
    case v1::CS16:
      lut_convert(lut.cs16, in, out, scalars);
      return;
    default:
      lut_convert(lut.byte, in, out, scalars);
      return;
    }
  }
  if (from == v1::CF32) {
    from_float(static_cast<const float *>(in), to, out, scalars);
    return;
  }
  if (to == v1::CF32) {
    to_float(from, in, static_cast<float *>(out), scalars);
    return;
  }
  constexpr size_t CHUNK = 2048;
  std::array<float, CHUNK> buf;
  const size_t in_bytes = sample_size(from) / 2;
  const size_t out_bytes = sample_size(to) / 2;
  for (size_t done = 0; done < scalars; done += CHUNK) {
    size_t k = std::min(CHUNK, scalars - done);
    to_float(from, static_cast<const uint8_t *>(in) + done * in_bytes,
             buf.data(), k);
    from_float(buf.data(), to, static_cast<uint8_t *>(out) + done * out_bytes,
               k);
  }
}

void interleave(std::span<const void *const> channels, size_t sample_bytes,
                void *out, size_t n) {
  switch (sample_bytes) {
  case 2:
    interleave_fixed<2>(channels, out, n);
    return;
  case 4:
    interleave_fixed<4>(channels, out, n);
    return;
  case 8:
    interleave_fixed<8>(channels, out, n);
    return;
  default:
    throw std::invalid_argument("unsupported sample size");
  }
}

void deinterleave(const void *in, size_t sample_bytes,
                  std::span<void *const> channels, size_t n) {
  switch (sample_bytes) {
  case 2:
    deinterleave_fixed<2>(in, channels, n);
    return;
  case 4:
    deinterleave_fixed<4>(in, channels, n);
    return;
  case 8:
    deinterleave_fixed<8>(in, channels, n);
    return;
  default:
    throw std::invalid_argument("unsupported sample size");
  }
}

} // namespace sdrstream::wire
