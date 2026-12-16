#pragma once

#include "sdrstream/v1/sdrstream.pb.h"

#include <condition_variable>
#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

namespace sdrstreamd {

namespace v1 = sdrstream::v1;

// One read from a driver's receive streamer.
struct RxRead {
  enum class Error { NONE, OVERFLOW, LATE, BROKEN_CHAIN, TIMEOUT, OTHER };
  size_t n = 0;
  bool has_time = false;
  int64_t time_ns = 0; // of the first item, or of the error
  bool end_burst = false;
  Error error = Error::NONE;
  std::string message;
};

// A backend's receive streamer as the reader sees it. read() is called from
// the reader thread only, never while the path is paused.
class RxSource {
public:
  virtual ~RxSource() = default;
  // Read up to max items into one buffer per streamer channel.
  virtual RxRead read(void *const *buffs, size_t max, int64_t timeout_us) = 0;
};

// The shape of an open receive streamer.
struct RxStreamer {
  std::vector<uint32_t> channels;
  v1::SampleFormat format = v1::CS16;
  size_t mtu = 0;
  // Per channel, parallel to channels: rate and centre frequency at open.
  std::vector<double> rate;
  std::vector<double> freq;
};

// A tag at an absolute reader offset, for every channel or one channel.
struct RxTag {
  uint64_t offset = 0;
  std::string key;
  v1::Value value;
  std::optional<uint32_t> channel;
};

// Items of one driver read (n may be 0 for tags alone) in the host format,
// one buffer per streamer channel.
struct RxChunk {
  uint64_t offset = 0;
  size_t n = 0;
  v1::SampleFormat format = v1::CS16;
  std::vector<uint32_t> channels;
  std::vector<std::string> data;
  std::vector<RxTag> tags;
  // The time of the first item (from the driver, else estimated from the
  // host clock), and the rate and centre frequency per channel there, for
  // tags a sink adds at its own start or after a gap.
  int64_t time_ns = 0;
  std::map<uint32_t, double> rate;
  std::map<uint32_t, double> freq;
  // No further items are expected: the streamer is stopped or every burst
  // it was asked for has ended.
  bool idle = false;
};
using RxChunkPtr = std::shared_ptr<const RxChunk>;

// A consumer of a radio's receive chunks.
class RxSink {
public:
  virtual ~RxSink() = default;
  virtual const std::string &sink_id() const = 0;
  // Called from the reader thread; must not block.
  virtual void offer(const RxChunkPtr &chunk) = 0;
};

// Sample index of device time t at rate: the nearest sample, or with ceil
// the first sample at or after t.
int64_t sample_index(int64_t t_ns, double rate, bool ceil);

// Tags for the start of a run of samples: rx_time, rx_rate and rx_freq.
std::vector<RxTag> timing_tags(uint64_t offset, int64_t time_ns,
                               const std::vector<uint32_t> &channels,
                               const std::map<uint32_t, double> &rates,
                               const std::map<uint32_t, double> &freqs);

// An rx_error tag value: {kind: symbol, time: rx_time tuple}.
v1::Value rx_error_value(const std::string &kind, int64_t time_ns);

// One radio's receive data path: a reader thread reading the backend's
// streamer, assigning absolute item offsets from the path's creation,
// placing tags and handing chunks to sinks.
//
// Tags: rx_time with rx_rate and rx_freq at the first read, every burst
// start and after any gap or error; rx_rate / rx_freq at the sample where a
// change took effect (the first sample at or after its device time, or the
// next sample read); rx_eob on the last item of a burst; rx_error at the
// current offset in a chunk of its own; markers and request tags as given.
// A chunk without items is marked idle when no further items are expected,
// and an empty idle chunk is sent when the path becomes idle.
class RxPath {
public:
  using NoticeFn = std::function<void(v1::Notice)>;
  using LostFn = std::function<void(const std::string &reason)>;
  // Consecutive hard read errors (Error::OTHER) after which the device is
  // taken as gone: the reader stops until the next open and fn is called.
  static constexpr int kLostAfter = 10;

  RxPath();
  ~RxPath();
  RxPath(const RxPath &) = delete;
  RxPath &operator=(const RxPath &) = delete;

  void set_notice(NoticeFn fn);
  // Called once, from the reader thread, when the device is lost.
  void set_lost(LostFn fn);

  // Start reading source (not owned) with the given streamer.
  void open(RxSource *source, RxStreamer streamer);
  // Return once the reader no longer reads, so the streamer may close.
  void pause();
  // Stop the reader thread for good.
  void stop();

  // The device was told to stream (any mode but STOP) or to stop.
  void on_command(v1::StreamCommand::Mode mode);
  // A channel's rate or centre frequency changed, at a device time or, with
  // none, from the next sample read.
  void set_rate(uint32_t channel, double rate, std::optional<int64_t> at);
  void set_freq(uint32_t channel, double freq, std::optional<int64_t> at);
  void add_tags(const std::vector<v1::Tag> &tags, std::optional<int64_t> at);
  void mark(uint64_t marker);

  void attach(std::shared_ptr<RxSink> sink);
  void detach(const std::string &sink_id);
  std::vector<std::string> sink_ids() const;

  uint64_t offset() const;
  RxStreamer streamer() const;
  bool reading() const;

  // How long a read waits, and how long a burst may go without samples
  // before it is reported as timed out.
  void set_timeouts(int64_t read_us, int64_t burst_ns);

private:
  struct Pending {
    enum class Kind { RATE, FREQ, TAGS, MARKER };
    Kind kind = Kind::TAGS;
    std::optional<int64_t> at;
    uint32_t channel = 0;
    double value = 0;
    std::vector<v1::Tag> tags;
    uint64_t marker = 0;
  };

  struct Due {
    uint64_t offset = 0;
    Pending entry;
  };

  void loop();
  void enqueue(Pending p);
  bool untimed_pending() const;
  // Remove and return pending entries due within n items from offset_,
  // whose first sample has sample index idx0 (untimed ones only if n is 0).
  std::vector<Due> take_due(size_t n, int64_t idx0);
  void apply(const Due &d, bool tag, std::vector<RxTag> &tags);
  void emit(const std::shared_ptr<RxChunk> &chunk);
  void flush_untimed();
  void on_error(std::unique_lock<std::mutex> &lock, const RxRead &r);
  void on_idle();
  void on_data(const RxRead &r, const std::shared_ptr<RxChunk> &chunk);
  double rate() const;
  bool idle() const;
  void signal_idle();
  std::shared_ptr<RxChunk> new_chunk(size_t items) const;

  mutable std::mutex m_;
  std::condition_variable cv_;
  NoticeFn notice_;
  LostFn lost_fn_;
  int hard_errors_ = 0;
  bool lost_ = false;
  RxSource *source_ = nullptr;
  RxStreamer streamer_;
  bool stopping_ = false;
  bool paused_ = true;
  bool in_read_ = false;
  bool armed_ = false;
  bool draining_ = false;
  bool in_burst_ = false;
  bool continuous_ = false;
  bool chain_ = false;
  int outstanding_ = 0;
  bool last_idle_ = true;
  bool need_time_ = true;
  uint64_t offset_ = 0;
  // (time, offset) of the last rx_time; a read whose time is half a sample
  // or more from following on from it gets a new one.
  std::optional<std::pair<int64_t, uint64_t>> base_;
  int64_t next_time_ns_ = 0;
  int64_t last_data_ns_ = 0;
  int64_t read_timeout_us_ = 100000;
  int64_t burst_timeout_ns_ = 1000000000;
  std::map<uint32_t, double> rates_;
  std::map<uint32_t, double> freqs_;
  std::vector<Pending> pending_;
  std::vector<std::shared_ptr<RxSink>> sinks_;
  std::thread thread_;
};

} // namespace sdrstreamd
