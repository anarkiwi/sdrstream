#pragma once

#include "sdrstreamd/data_stream.hpp"
#include "sdrstreamd/socket_access.hpp"
#include "sdrstreamd/tx_path.hpp"

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

namespace sdrstream {
class StreamReader;
struct ReadResult;
} // namespace sdrstream

namespace sdrstreamd {

// A transmit data stream: samples for a subset of one radio's transmit
// channels taken from ZeroMQ PULL or SUB, one endpoint per channel
// (SEPARATE, realigned by item offset) or one for all (INTERLEAVED), and
// queued on the radio's transmit path.
//
// A receiver thread reads the sockets while the stream is started, converts
// the items to the radio's host format and splits them into chunks at
// burst tags as GNU Radio's UHD sink takes them: tx_sob starts a burst at
// its sample, tx_eob ends one at its sample, and tx_time gives the device
// time of its sample. Other tags are ignored. Untagged samples stream
// continuously. Queuing blocks while the path's queue is full, so a PUSH
// sender is held back rather than losing samples.
class TxStream : public DataStream {
public:
  // Largest chunk queued, in samples.
  static constexpr size_t kChunkSamples = 16384;

  // Binds (or connects) the sockets, applying ipc_access to bound ipc://
  // endpoints. path is the radio's transmit path, which outlives the
  // stream. Throws CommandError.
  TxStream(const v1::StreamCreate &cfg, std::vector<uint32_t> channels,
           v1::SampleFormat host_format, TxPath *path,
           const std::optional<SocketAccess> &ipc_access = std::nullopt);
  ~TxStream() override;
  TxStream(const TxStream &) = delete;
  TxStream &operator=(const TxStream &) = delete;

  const std::string &id() const { return id_; }
  // Start or stop taking samples. Stopping drops what is queued and ends
  // the stream's burst on the device.
  void start() override;
  void stop() override;
  bool started() const override;

  const std::vector<std::string> &endpoints() const override {
    return endpoints_;
  }
  const std::vector<uint32_t> &channels() const override { return channels_; }
  uint32_t item_size() const override;
  v1::SampleFormat wire_format() const { return wire_format_; }
  v1::StreamStats stats() const override;
  // Messages that could not be decoded.
  uint64_t malformed() const { return malformed_; }

private:
  void loop();
  // Split a read at its burst tags and queue the parts. False if the
  // stream stopped before all were queued.
  bool queue(const sdrstream::ReadResult &r,
             const std::vector<std::vector<uint8_t>> &bufs,
             uint64_t generation);
  bool push(TxChunk &chunk, uint64_t generation);

  const std::string id_;
  const std::vector<uint32_t> channels_;
  const v1::SampleFormat wire_format_;
  const v1::SampleFormat host_format_;
  const bool interleaved_;
  TxPath *const path_;
  std::unique_ptr<sdrstream::StreamReader> reader_;
  std::vector<std::string> endpoints_;

  mutable std::mutex m_;
  std::condition_variable cv_;
  bool running_ = true;
  bool started_ = false;
  // Bumped by stop(), so a read in progress is dropped.
  uint64_t generation_ = 0;
  bool pushing_ = false;
  std::atomic<uint64_t> received_{0};
  std::atomic<uint64_t> malformed_{0};
  mutable std::mutex rate_m_;
  mutable int64_t window_start_ns_ = 0;
  mutable uint64_t window_items_ = 0;
  mutable double rate_ = 0;
  std::thread thread_;
};

} // namespace sdrstreamd
