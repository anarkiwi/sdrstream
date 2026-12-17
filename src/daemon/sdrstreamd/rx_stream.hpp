#pragma once

#include "sdrstream/dsp/squelch.hpp"
#include "sdrstream/wire/wire.hpp"
#include "sdrstreamd/data_stream.hpp"
#include "sdrstreamd/rx_path.hpp"
#include "sdrstreamd/socket_access.hpp"

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <limits>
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

// Throws CommandError INVALID_ARGUMENT unless squelch suits a receive
// stream on channels: for a non-finite threshold, alpha outside [0, 1],
// alpha 0 without a positive tau, a negative hold, a ramp too long, a
// trigger channel not among channels, an unknown reference, a noise_window
// outside [0, 10] s, a pre outside [0, 1] s or with a ramp, or a negative
// or non-finite min_open.
void check_squelch(const v1::Squelch &squelch,
                   const std::vector<uint32_t> &channels);

// The squelch as applied, checked as check_squelch does: alpha resolved
// from tau at rate, the sample rate of its reference channel (the trigger
// channel, else the first), reference ABSOLUTE when unspecified, and a
// NOISE_FLOOR noise_window defaulted. Throws CommandError
// FAILED_PRECONDITION for a tau, NOISE_FLOOR, pre or min_open without a
// known rate.
v1::Squelch resolve_squelch(const v1::Squelch &squelch,
                            const std::vector<uint32_t> &channels, double rate);

// The library configuration of a checked squelch at rate (the reference
// channel's, positive for tau, NOISE_FLOOR, pre and min_open): alpha from
// tau when alpha is 0, seconds as items (a positive time at least one),
// and the noise floor estimate in blocks of about 50 us (at least 16
// items) covering noise_window (default 0.5 s).
sdrstream::dsp::SquelchConfig squelch_config(const v1::Squelch &squelch,
                                             double rate);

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
//
// With a squelch, the sender thread gates each chunk's channels in the wire
// format before they are interleaved or compressed, tagging squelch_sob and
// squelch_eob on every endpoint. With pre, the last pre items are held,
// with their tags, until the items after them decide their gain, or until
// the stream stops or is idle; each item is still sent once at its offset.
// Its filter gain (from tau), hold, pre, min_open and noise window follow
// the reference channel's rate. Starting the stream resets it to muted; a
// squelch_eob goes on the first item after the start if a squelch_sob was
// sent without one. Dropped chunks leave its state as it was.
class RxStream : public DataStream, public RxSink {
public:
  static constexpr size_t kQueueDepth = 64;

  // Binds (or connects) the sockets, applying ipc_access to bound ipc://
  // endpoints. rate is that of the squelch's reference channel, for a
  // squelch whose alpha is from tau. Throws CommandError.
  RxStream(const v1::StreamCreate &cfg, std::vector<uint32_t> channels,
           v1::SampleFormat host_format, uint64_t base_offset,
           const std::optional<SocketAccess> &ipc_access = std::nullopt,
           double rate = 0);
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
  // As applied, alpha resolved; unset without a squelch.
  const std::optional<v1::Squelch> &squelch() const { return squelch_cfg_; }
  v1::StreamStats stats() const override;

private:
  struct Item {
    RxChunkPtr chunk; // null: flush what is held
    std::vector<RxTag> extra;
    bool restart = false; // the first item since the stream started
  };
  // A chunk's items in the wire format, one buffer per stream channel, and
  // its tags; offsets count the radio's items.
  struct Raw {
    uint64_t offset = 0;
    size_t n = 0;
    std::vector<std::string> channels;
    std::vector<RxTag> tags;
  };
  // Items for the endpoints, held until items_per_message are ready or the
  // stream is idle.
  struct Out {
    uint64_t offset = 0;
    size_t n = 0;
    std::vector<std::string> bytes;
    std::vector<std::vector<RxTag>> tags;
  };

  void loop();
  void process(const Item &item);
  Raw convert(const Item &item) const;
  // Interleaved or not, with each endpoint's tags.
  Out emit(Raw raw) const;
  // Run the squelch over the chunk's items (restarting it first on the
  // first chunk after a start, with a squelch_eob there if one is owed).
  void analyse(const Item &item, Raw &raw);
  // Gate and emit the pending items whose gains are final; with flush, all.
  void release(bool flush);
  void set_squelch_rate(double rate);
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
  std::optional<v1::Squelch> squelch_cfg_;
  std::unique_ptr<sdrstream::dsp::PowerSquelch> squelch_;
  std::optional<size_t> trigger_;
  uint32_t squelch_ref_ = 0;
  double squelch_rate_ = 0;
  bool squelch_tagged_open_ = false;
  // Analysed, not yet gated: the last pre items.
  std::deque<Raw> pending_;

  mutable std::mutex m_;
  std::condition_variable cv_;
  std::deque<Item> queue_;
  bool running_ = true;
  bool started_ = false;
  bool fresh_ = false;
  bool restart_ = false;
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
  std::atomic<uint64_t> squelch_passed_{0};
  std::atomic<uint64_t> squelch_opens_{0};
  std::atomic<double> squelch_floor_db_{
      std::numeric_limits<double>::quiet_NaN()};
  mutable std::mutex rate_m_;
  int64_t window_start_ns_ = 0;
  uint64_t window_items_ = 0;
  double rate_ = 0;
  std::thread thread_;
};

} // namespace sdrstreamd
