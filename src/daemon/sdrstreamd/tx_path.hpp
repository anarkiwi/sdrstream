#pragma once

#include "sdrstream/v1/sdrstream.pb.h"

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

namespace sdrstreamd {

namespace v1 = sdrstream::v1;

// Burst flags of one write to a driver's transmit streamer.
struct TxMeta {
  bool sob = false;               // the first sample starts a burst
  bool eob = false;               // the last sample ends a burst
  std::optional<int64_t> time_ns; // device time of the first sample
};

// The outcome of one write.
struct TxWrite {
  enum class Error { NONE, TIMEOUT, LATE, UNDERFLOW, OTHER };
  size_t n = 0; // samples the driver took
  Error error = Error::NONE;
  std::string message;
};

// One asynchronous report from a transmit streamer.
struct TxStatus {
  enum class Kind { NONE, UNSUPPORTED, ACK, UNDERFLOW, LATE, SEQUENCE, OTHER };
  Kind kind = Kind::NONE; // NONE: nothing arrived in time
  bool has_time = false;
  int64_t time_ns = 0;
  std::string message;
};

// A backend's transmit streamer as the writer sees it. write() is called
// from the writer thread and status() from the status thread, never while
// the path is paused.
class TxTarget {
public:
  virtual ~TxTarget() = default;
  // Write up to n samples from one buffer per streamer channel. eob in meta
  // applies only if every sample is taken.
  virtual TxWrite write(const void *const *buffs, size_t n, const TxMeta &meta,
                        int64_t timeout_us) = 0;
  virtual TxStatus status(int64_t timeout_us) = 0;
};

// The shape of an open transmit streamer.
struct TxStreamer {
  std::vector<uint32_t> channels;
  v1::SampleFormat format = v1::CS16;
  size_t mtu = 0;
};

// Samples of one stream for the streamer, one buffer per streamer channel;
// converted to the streamer's format if it differs.
struct TxChunk {
  std::string stream_id;
  v1::SampleFormat format = v1::CS16;
  size_t n = 0;
  std::vector<std::string> data;
  TxMeta meta;
};

// What a stream's samples did on the device.
struct TxCounters {
  uint64_t items = 0;
  uint64_t underflows = 0;
  uint64_t late = 0;
  uint64_t bursts = 0;
  uint64_t discarded = 0; // chunks dropped by a stop or a failed write
};

// One radio's transmit data path: a bounded queue of chunks that streams'
// receivers fill, a writer thread writing them to the backend's streamer in
// order, and a status thread turning the streamer's reports into notices
// (BurstAck, BurstError UNDERFLOW / LATE / SEQUENCE / OTHER) counted against
// the stream last written.
class TxPath {
public:
  using NoticeFn = std::function<void(v1::Notice)>;
  using LostFn = std::function<void(const std::string &reason)>;
  static constexpr size_t kQueueDepth = 64;
  // Consecutive failed writes after which the device is taken as gone.
  static constexpr int kLostAfter = 10;
  enum class Push { OK, FULL, CLOSED };

  TxPath();
  ~TxPath();
  TxPath(const TxPath &) = delete;
  TxPath &operator=(const TxPath &) = delete;

  void set_notice(NoticeFn fn);
  void set_lost(LostFn fn);
  // How long a write or status call waits before the threads look again.
  void set_timeout(int64_t us);

  // Start writing to target (not owned) with the given streamer.
  void open(TxTarget *target, TxStreamer streamer);
  // Return once neither thread calls the target, so the streamer may close.
  // Queued chunks are kept.
  void pause();
  // Stop both threads for good.
  void stop();

  // Queue a chunk, waiting up to timeout for room; the chunk is moved from
  // only when queued. FULL on timeout, CLOSED once the path is stopped.
  Push push(TxChunk &chunk, std::chrono::milliseconds timeout);
  // Drop the stream's queued chunks and end its burst if one is open.
  void flush(const std::string &stream_id);

  TxStreamer streamer() const;
  bool is_open() const;
  TxCounters counters(const std::string &stream_id) const;
  void forget(const std::string &stream_id);

private:
  void writer_loop();
  void status_loop();
  void write_chunk(std::unique_lock<std::mutex> &lock, const TxChunk &chunk);
  // Write meta's end of burst with no samples.
  void end_burst(std::unique_lock<std::mutex> &lock);
  void on_write_error(std::unique_lock<std::mutex> &lock, const TxWrite &w,
                      const std::string &stream_id);
  void on_status(std::unique_lock<std::mutex> &lock, const TxStatus &s);
  void publish(std::unique_lock<std::mutex> &lock, v1::Notice n);
  bool usable() const;
  void start_threads();

  mutable std::mutex m_;
  std::condition_variable cv_;
  NoticeFn notice_;
  LostFn lost_fn_;
  TxTarget *target_ = nullptr;
  TxStreamer streamer_;
  int64_t timeout_us_ = 100000;
  bool stopping_ = false;
  bool paused_ = true;
  bool lost_ = false;
  bool in_write_ = false;
  bool in_status_ = false;
  // The stream whose burst is open on the device, if any, and the stream
  // whose chunk is being written.
  std::optional<std::string> open_burst_;
  std::optional<std::string> writing_;
  // The stream last written, to which device reports are counted.
  std::string current_;
  // The open burst must be ended before anything else is written.
  bool end_pending_ = false;
  // Generation of each stream's flushes, so a write in progress for a
  // flushed stream is abandoned.
  std::map<std::string, uint64_t> flushes_;
  int hard_errors_ = 0;
  std::deque<TxChunk> queue_;
  std::map<std::string, TxCounters> counters_;
  std::thread writer_;
  std::thread status_;
};

} // namespace sdrstreamd
