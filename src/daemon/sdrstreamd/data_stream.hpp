#pragma once

#include "sdrstream/v1/sdrstream.pb.h"

#include <cstdint>
#include <string>
#include <vector>

namespace sdrstreamd {

namespace v1 = sdrstream::v1;

// A data stream as the server manages it: samples of a subset of one
// radio's channels, sent somewhere (receive) or taken from somewhere
// (transmit).
class DataStream {
public:
  virtual ~DataStream() = default;
  virtual void start() = 0;
  virtual void stop() = 0;
  virtual bool started() const = 0;
  // As bound, ports resolved.
  virtual const std::vector<std::string> &endpoints() const = 0;
  virtual const std::vector<uint32_t> &channels() const = 0;
  // Bytes per item on the wire.
  virtual uint32_t item_size() const = 0;
  virtual v1::StreamStats stats() const = 0;
};

} // namespace sdrstreamd
