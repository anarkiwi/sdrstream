#pragma once

#include "sdrstream/wire/wire.hpp"
#include "sdrstreamd/data_stream.hpp"
#include "sdrstreamd/rx_path.hpp"
#include "sdrstreamd/socket_access.hpp"

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <string_view>
#include <thread>
#include <vector>

namespace zmq {
class socket_t;
}

namespace sdrstreamd {

// A receive data stream: the chunks of one radio's reader for a subset of
// its channels, converted to the wire format and sent over ZeroMQ PUB or
// PUSH, one endpoint per channel (SEPARATE) or one for all (INTERLEAVED).
//
// The reader hands chunks over without blocking; each stream has a bounded
// queue and its own sender thread. When the queue is full the chunk is
// dropped and counted, and the next chunk sent carries rx_error{overflow}
// and rx_time / rx_rate / rx_freq. Tags of a chunk without items go on the
// next item, in its message; they are sent alone only when the chunk is
// idle or the stream stops, since GNU Radio drops tags outside a message's
// items. Message offsets count items of the radio
// since the stream was created, so they skip where items were not sent.
class RxStream : public DataStream, public RxSink {
public:
  static constexpr size_t kQueueDepth = 64;

  // Binds (or connects) the sockets, applying ipc_access to bound ipc://
  // endpoints. Throws CommandError.
  RxStream(const v1::StreamCreate &cfg, std::vector<uint32_t> channels,
           v1::SampleFormat host_format, uint64_t base_offset,
           const std::optional<SocketAccess> &ipc_access = std::nullopt);
  ~RxStream() override;
  RxStream(const RxStream &) = delete;
  RxStream &operator=(const RxStream &) = delete;

  const std::string &sink_id() const override { return id_; }
  void offer(const RxChunkPtr &chunk) override;

  void start() override;
  void stop() override;
  bool started() const override;

  const std::vector<std::string> &endpoints() const override {
    return endpoints_;
  }
  const std::vector<uint32_t> &channels() const override { return channels_; }
  uint32_t item_size() const override;
  v1::SampleFormat wire_format() const { return wire_format_; }
  // As applied, level resolved.
  const v1::Compression &compression() const { return codec_.compression(); }
  v1::StreamStats stats() const override;

private:
  struct Item {
    RxChunkPtr chunk; // null: flush what is held
    std::vector<RxTag> extra;
  };
  // Items for the endpoints, held until items_per_message are ready.
  struct Out {
    uint64_t offset = 0;
    size_t n = 0;
    std::vector<std::string> bytes;
    std::vector<std::vector<RxTag>> tags;
  };

  void loop();
  void process(const Item &item);
  Out convert(const Item &item) const;
  void append(Out out);
  // False if the stream is closing; what was held is discarded.
  bool send(Out &out, size_t n);
  bool send_one(size_t endpoint, std::string_view msg);
  bool wanted(const RxTag &t, size_t endpoint) const;

  const std::string id_;
  const v1::StreamCreate cfg_;
  const std::vector<uint32_t> channels_;
  const v1::SampleFormat wire_format_;
  const uint64_t base_;
  const bool interleaved_;
  const size_t per_message_;
  std::vector<std::unique_ptr<zmq::socket_t>> sockets_;
  std::vector<std::string> endpoints_;
  // Used by the sender thread only.
  sdrstream::wire::Codec codec_;

  mutable std::mutex m_;
  std::condition_variable cv_;
  std::deque<Item> queue_;
  bool running_ = true;
  bool started_ = false;
  bool fresh_ = false;
  bool gap_ = false;
  int64_t gap_time_ns_ = 0;
  std::vector<RxTag> carried_;
  // Tags of item-less chunks, for the next item.
  std::vector<RxTag> waiting_;
  uint64_t next_offset_ = 0;

  Out held_;
  std::atomic<uint64_t> items_{0};
  std::atomic<uint64_t> bytes_{0};
  std::atomic<uint64_t> wire_bytes_{0};
  std::atomic<uint64_t> overflows_{0};
  std::atomic<uint64_t> dropped_{0};
  mutable std::mutex rate_m_;
  int64_t window_start_ns_ = 0;
  uint64_t window_items_ = 0;
  double rate_ = 0;
  std::thread thread_;
};

} // namespace sdrstreamd
