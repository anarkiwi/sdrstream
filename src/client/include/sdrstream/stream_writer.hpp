#pragma once

#include "sdrstream/v1/sdrstream.pb.h"
#include "sdrstream/wire/wire.hpp"

#include <chrono>
#include <cstdint>
#include <memory>
#include <optional>
#include <span>
#include <stdexcept>
#include <string>
#include <vector>

namespace sdrstream {

// Burst tags for one send, as GNU Radio's UHD sink takes them.
struct BurstMeta {
  bool sob = false; // tx_sob on the first sample
  bool eob = false; // tx_eob on the last sample
  // tx_time on the first sample: the device time it is sent at.
  std::optional<int64_t> time_ns;
  // Other tags, at offsets relative to the first sample of the send.
  std::vector<wire::Tag> tags;
};

struct StreamWriterConfig {
  // One per channel for SEPARATE, one for INTERLEAVED.
  std::vector<std::string> endpoints;
  v1::ZmqTransport::Socket socket = v1::ZmqTransport::PUSH; // or PUB
  bool connect = true; // connect to the endpoints, else bind them
  bool tags = true;    // GNU Radio pass_tags framing
  v1::SampleFormat wire_format = v1::CF32;
  v1::ChannelLayout layout = v1::SEPARATE;
  size_t channels = 1;
  // The format of the caller's buffers; unspecified is the wire format.
  v1::SampleFormat input_format = v1::FORMAT_UNSPECIFIED;
  // Most items in one message; a longer send is split.
  size_t items_per_message = 8192;
  int sndhwm = -1; // zmq send high water mark; negative keeps the default
};

// The channels of a SEPARATE stream could not be kept in step: a message
// went out on some endpoints and not, in time, on the rest.
class StreamBroken : public std::runtime_error {
public:
  using std::runtime_error::runtime_error;
};

// Writes a stream to sdrstreamd (or any GNU Radio zeromq source), numbering
// items from 0. Not thread-safe.
class StreamWriter {
public:
  // Throws std::invalid_argument on an inconsistent config and
  // std::runtime_error if an endpoint cannot be bound or connected.
  explicit StreamWriter(StreamWriterConfig config);
  ~StreamWriter();
  StreamWriter(const StreamWriter &) = delete;
  StreamWriter &operator=(const StreamWriter &) = delete;

  // Send n samples from each of channels (one buffer per channel of the
  // input format) with the burst's tags; with n 0, a message of the tags
  // alone. Blocks while the sockets are at their high water mark, up to
  // timeout; returns the samples sent, fewer than n on timeout, when the
  // tags of the samples not sent are not sent either. Throws StreamBroken
  // if a SEPARATE stream's endpoints fell out of step.
  size_t send(std::span<const void *const> channels, size_t n,
              const BurstMeta &meta, std::chrono::milliseconds timeout);

  // The endpoints as bound or connected, ports resolved.
  std::vector<std::string> endpoints() const;
  // The offset of the next item.
  uint64_t offset() const;

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

} // namespace sdrstream
