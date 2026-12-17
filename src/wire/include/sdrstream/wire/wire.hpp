#pragma once

// The sample-stream wire format shared by sdrstreamd and its clients:
// GNU Radio zeromq block framing, PMT serialization of tag values, message
// compression and sample format conversion.

#include "sdrstream/v1/sdrstream.pb.h"

#include <cstddef>
#include <cstdint>
#include <memory>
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

// zstd level used for a Compression level of 0.
inline constexpr int ZSTD_DEFAULT_LEVEL = 1;
// The largest message a compressed frame may decompress to.
inline constexpr size_t MAX_DECOMPRESSED_SIZE = size_t{1} << 28;

// The codec NONE (also for CODEC_UNSPECIFIED) or ZSTD with its level
// resolved. Throws std::invalid_argument on an unknown codec, a level for
// NONE or a level outside zstd's range.
v1::Compression resolve_compression(const v1::Compression &compression);
// Whether a Compression compresses (ZSTD).
bool compressed(const v1::Compression &compression);
// From none, zstd or zstd:LEVEL, resolved. Throws std::invalid_argument.
v1::Compression parse_compression(std::string_view spec);
// As parse_compression takes it: none or zstd:LEVEL.
std::string compression_name(const v1::Compression &compression);

// Compresses each message into one self-contained zstd frame, with its
// content size in the frame header, and decompresses such frames. Frames
// are independent of each other. With NONE, messages pass through
// unchanged. Contexts and buffers are reused across messages; not
// thread-safe.
class Codec {
public:
  // Throws std::invalid_argument as resolve_compression.
  explicit Codec(const v1::Compression &compression = {});
  ~Codec();
  Codec(Codec &&) noexcept;
  Codec &operator=(Codec &&) noexcept;
  Codec(const Codec &) = delete;
  Codec &operator=(const Codec &) = delete;

  const v1::Compression &compression() const;
  bool enabled() const;

  // One frame holding message; a view valid until the next call. With
  // NONE, message itself.
  std::string_view compress(std::string_view message);
  // The message held in frame; a view valid until the next call. With
  // NONE, frame itself. Throws std::invalid_argument on a malformed or
  // truncated frame, one without a content size or with more than
  // MAX_DECOMPRESSED_SIZE, or trailing bytes.
  std::string_view decompress(std::string_view frame);
  // As decompress, into out of exactly content_size(frame) bytes.
  void decompress(std::string_view frame, void *out, size_t size);
  // The size of the message held in a frame; throws as decompress.
  static size_t content_size(std::string_view frame);

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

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
// GNU Radio pwr_squelch_cc's tags, valued PMT_NIL.
inline constexpr std::string_view SQUELCH_SOB = "squelch_sob";
inline constexpr std::string_view SQUELCH_EOB = "squelch_eob";

// rx_time / tx_time as GNU Radio's UHD blocks write them: a tuple of
// (uint64 whole seconds, double fractional seconds).
v1::Value time_value(int64_t ns);
// Throws std::invalid_argument if value is not such a tuple.
int64_t time_ns(const v1::Value &value);

} // namespace sdrstream::wire
