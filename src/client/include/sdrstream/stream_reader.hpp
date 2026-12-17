#pragma once

#include "sdrstream/v1/sdrstream.pb.h"
#include "sdrstream/wire/wire.hpp"

#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <vector>

namespace sdrstream {

// One read from a stream. A read never spans an rx_time tag, so time_ns is
// the time of its first sample; it ends at the sample carrying rx_eob. An
// rx_error is returned as a read of no samples, before the samples that
// follow it.
struct ReadResult {
  size_t n = 0;     // samples written to each channel's buffer
  bool eob = false; // the last sample ends a burst
  bool timed = false;
  int64_t time_ns = 0; // when timed, of the first sample
  // Empty, the kind of an rx_error (overflow, underflow, late,
  // broken_chain, timeout, sequence, other), or "timeout" when nothing
  // arrived in time.
  std::string error;
  std::optional<int64_t> error_time_ns;
  // Ids of sdrstream_marker tags within the samples read.
  std::vector<uint64_t> markers;
  // Every tag within the samples read (or the rx_error), absolute offsets.
  std::vector<wire::Tag> tags;
  uint64_t offset = 0; // of the first sample
};

struct StreamReaderConfig {
  // One per channel for SEPARATE, one for INTERLEAVED.
  std::vector<std::string> endpoints;
  v1::ZmqTransport::Socket socket = v1::ZmqTransport::SUB; // or PULL
  bool connect = true; // connect to the endpoints, else bind them
  bool tags = true;    // GNU Radio pass_tags framing
  v1::SampleFormat wire_format = v1::CF32;
  v1::ChannelLayout layout = v1::SEPARATE;
  size_t channels = 1;
  // The format written to the caller's buffers; unspecified is the wire
  // format.
  v1::SampleFormat output_format = v1::FORMAT_UNSPECIFIED;
  int rcvhwm = -1; // zmq receive high water mark; negative keeps the default
  // As the stream was created with (StreamCreateReply.compression).
  v1::Compression compression;
};

// Reads a stream from sdrstreamd (or any GNU Radio zeromq sink), with
// SEPARATE channels realigned by item offset. Not thread-safe.
class StreamReader {
public:
  // Throws std::invalid_argument on an inconsistent config and
  // std::runtime_error if an endpoint cannot be bound or connected.
  explicit StreamReader(StreamReaderConfig config);
  ~StreamReader();
  StreamReader(const StreamReader &) = delete;
  StreamReader &operator=(const StreamReader &) = delete;

  // Read up to max samples into each of outs (one buffer per channel, of
  // at least max samples of the output format), waiting up to timeout for
  // the first. Throws std::invalid_argument on a malformed message.
  ReadResult recv(std::span<void *const> outs, size_t max,
                  std::chrono::milliseconds timeout);

  // Discard samples until the sdrstream_marker tag with this id; the next
  // read starts at the marked sample. False if it did not arrive in time.
  bool drain_to_marker(uint64_t id, std::chrono::milliseconds timeout);

  // The endpoints as bound or connected, ports resolved.
  std::vector<std::string> endpoints() const;
  size_t channels() const;
  size_t output_sample_size() const;
  // Samples discarded because they arrived on only some channels.
  uint64_t dropped() const;
  // Bytes of the messages received on every socket, as sent (compressed)
  // and as decompressed.
  uint64_t wire_bytes() const;
  uint64_t message_bytes() const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

} // namespace sdrstream
