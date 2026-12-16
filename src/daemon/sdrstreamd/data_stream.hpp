#pragma once

#include "sdrstreamd/rx_path.hpp"

#include <cstdint>
#include <string>
#include <vector>

namespace sdrstreamd {

// A receive data stream as the server manages it: a sink of one radio's
// reader that sends a subset of its channels somewhere.
class DataStream : public RxSink {
public:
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
