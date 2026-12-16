#pragma once

// The sample-stream wire format shared by sdrstreamd and its clients:
// GNU Radio zeromq block framing, PMT serialization of tag values, and
// sample format conversion.

#include "sdrstream/v1/sdrstream.pb.h"

#include <cstddef>
#include <cstdint>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace sdrstream::wire {

namespace v1 = sdrstream::v1;

// A stream tag at an absolute item offset. Values map to PMT types:
// b -> bool, i -> long, u -> uint64, d -> real, s -> symbol, raw -> u8
// vector, c -> complex, tuple -> tuple, dict -> dict with symbol keys.
struct Tag {
  uint64_t offset = 0;
  std::string key;
  v1::Value value;
};

// PMT serialization as GNU Radio's pmt::serialize_str / deserialize_str.
std::string pmt_serialize(const v1::Value &value);
// Throws std::invalid_argument on malformed or unsupported input.
v1::Value pmt_deserialize(std::string_view bytes);

// One zeromq message as GNU Radio's zeromq sinks write it. With tags
// (pass_tags), a header carrying the offset of the first item and the tags
// precedes the items; without, the message is the items alone. Tags may be
// present with no items.
std::string encode_message(uint64_t offset, std::span<const Tag> tags,
                           std::string_view items, bool with_header);

struct Message {
  uint64_t offset = 0;
  std::vector<Tag> tags;
  std::string_view items; // a view into the decoded buffer
};
// Throws std::invalid_argument on a malformed header.
Message decode_message(std::string_view bytes, bool with_header);

// Bytes per complex sample; 0 for FORMAT_UNSPECIFIED.
size_t sample_size(v1::SampleFormat format);
// The SigMF core:datatype for a format, e.g. "ci16_le".
std::string sigmf_datatype(v1::SampleFormat format);
v1::SampleFormat format_from_sigmf(std::string_view datatype);

// Convert n complex samples. Integer formats are scaled by full scale
// (CS16 32767, CS8 127, CU8 127.5 around 127.5) to and from CF32 in
// [-1, 1]; out-of-range values saturate. in and out may not overlap unless
// the formats are equal.
void convert(v1::SampleFormat from, const void *in, v1::SampleFormat to,
             void *out, size_t n);

// Interleave per-channel buffers of n samples into one buffer of n items,
// each item holding one sample of every channel, and the reverse.
void interleave(std::span<const void *const> channels, size_t sample_bytes,
                void *out, size_t n);
void deinterleave(const void *in, size_t sample_bytes,
                  std::span<void *const> channels, size_t n);

// Well-known tag keys.
inline constexpr std::string_view RX_TIME = "rx_time";
inline constexpr std::string_view RX_FREQ = "rx_freq";
inline constexpr std::string_view RX_RATE = "rx_rate";
inline constexpr std::string_view RX_EOB = "rx_eob";
inline constexpr std::string_view RX_ERROR = "rx_error";
inline constexpr std::string_view TX_TIME = "tx_time";
inline constexpr std::string_view TX_SOB = "tx_sob";
inline constexpr std::string_view TX_EOB = "tx_eob";
inline constexpr std::string_view MARKER = "sdrstream_marker";

// rx_time / tx_time as GNU Radio's UHD blocks write them: a tuple of
// (uint64 whole seconds, double fractional seconds).
v1::Value time_value(int64_t ns);
// Throws std::invalid_argument if value is not such a tuple.
int64_t time_ns(const v1::Value &value);

} // namespace sdrstream::wire
