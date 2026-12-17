#pragma once

// The pieces of sdrstreamctl rx that do not talk to the server: where the
// data stream goes, the progress line, and writing what was read.

#include "sdrstream/common/sigmf.hpp"
#include "sdrstream/stream_reader.hpp"

#include <chrono>
#include <cstdint>
#include <fstream>
#include <iosfwd>
#include <memory>
#include <optional>
#include <span>
#include <string>
#include <vector>

namespace sdrstream::ctl {

// The host part of a server target ("host:port", "[v6]:port"), or empty for
// a Unix socket target.
std::string server_host(const std::string &server);

// The directory of a Unix socket target, or empty.
std::string server_socket_dir(const std::string &server);

// The data endpoint for the server to bind: data if given (a tcp:// host is
// replaced by *, since the server binds every interface), else an ipc://
// path beside the server's Unix socket named PREFIX-UNIQUE.ipc, else
// tcp://*:0.
std::string bind_endpoint(const std::string &data, const std::string &server,
                          const std::string &unique,
                          const std::string &prefix = "rx");

// The endpoint to connect to the server's bound endpoint: ipc:// as bound;
// tcp:// on the host of data if it names one, else the server's host.
std::string connect_endpoint(const std::string &bound, const std::string &data,
                             const std::string &server);

// "1.23M"-style count.
std::string si(double v);
// "mm:ss" or "h:mm:ss".
std::string clock_text(double seconds);

// "forever" (none) or a count of retries.
std::optional<uint64_t> parse_retry(const std::string &text);

// When rx retries after a failed attempt: up to max_retries failures in a
// row (none: forever), waiting initial seconds, doubling up to max_delay.
// An attempt that streamed for at least max_delay seconds resets both.
class RetryPolicy {
public:
  RetryPolicy(std::optional<uint64_t> max_retries, double initial,
              double max_delay);
  // After a failed attempt that streamed for this many seconds: the delay
  // before the next attempt, or none to give up.
  std::optional<double> next(double streamed);
  // Failures in a row so far.
  uint64_t failures() const { return failures_; }

private:
  std::optional<uint64_t> max_retries_;
  double initial_;
  double max_delay_;
  double delay_;
  uint64_t failures_ = 0;
};

// A tqdm-style progress line on err, redrawn in place at most every
// interval and once at the end: "LABEL: samples [time, rate, FIELDS]".
class Progress {
public:
  Progress(std::ostream &err, bool enabled, std::optional<uint64_t> total,
           std::chrono::milliseconds interval = std::chrono::milliseconds(500),
           std::string label = "rx");
  void set_total(std::optional<uint64_t> total) { total_ = total; }
  // With the fields "errors N, dropped N".
  void update(uint64_t samples, uint64_t errors, uint64_t dropped);
  void finish(uint64_t samples, uint64_t errors, uint64_t dropped);
  void update(uint64_t samples, const std::string &fields);
  void finish(uint64_t samples, const std::string &fields);
  static std::string error_fields(uint64_t errors, uint64_t dropped);
  // A line of its own on err, whether or not the progress line is shown.
  void log(const std::string &line);
  // The stream was lost with samples written so far: count a reconnect and
  // wait for more.
  void reconnecting(uint64_t samples);
  // Bytes received so far on the wire and after decompression; from the
  // first call the line shows the wire rate and, when compressed, the
  // compression ratio.
  void set_wire(uint64_t wire_bytes, uint64_t message_bytes, bool compressed);
  // Those fields for a wire rate in bytes per second, e.g.
  // ", wire 1.20 Mbps, ratio 3.50"; empty before set_wire.
  std::string wire_fields(double wire_rate) const;
  // Samples a squelch passed of those received; from the first call the
  // line shows the open fraction.
  void set_squelch(uint64_t open, uint64_t samples);
  // The squelch's estimated noise floor, dBFS; from the first call the line
  // shows it.
  void set_floor(double db);
  // Those fields, e.g. ", open 12.5%, floor -42.1 dBFS"; empty before
  // either is set.
  std::string squelch_fields() const;
  // elapsed: seconds since the start; rate: samples per second, or none
  // while waiting for the first sample.
  std::string line(uint64_t samples, uint64_t errors, uint64_t dropped,
                   double elapsed, std::optional<double> rate) const;
  std::string line(uint64_t samples, const std::string &fields, double elapsed,
                   std::optional<double> rate) const;
  // The rate from the samples received after the first read and the
  // seconds since it; 0 until a quarter second has passed.
  static double rate(uint64_t since_first, double streaming);

private:
  std::ostream &err_;
  bool enabled_;
  std::optional<uint64_t> total_;
  std::chrono::milliseconds interval_;
  std::chrono::steady_clock::time_point start_;
  std::chrono::steady_clock::time_point last_;
  std::optional<std::chrono::steady_clock::time_point> first_;
  uint64_t first_samples_ = 0;
  uint64_t reconnects_ = 0;
  bool wire_ = false;
  bool compressed_ = false;
  uint64_t wire_bytes_ = 0;
  uint64_t message_bytes_ = 0;
  uint64_t first_wire_ = 0;
  bool squelch_ = false;
  uint64_t squelch_open_ = 0;
  uint64_t squelch_samples_ = 0;
  std::optional<double> floor_db_;
  bool drawn_ = false;
  std::string label_;
  void draw(uint64_t samples, const std::string &fields);
};

// How many received samples a squelch passed, from its tags: open from
// each squelch_sob up to the next squelch_eob.
class SquelchMeter {
public:
  // n samples from offset, with the tags within them (absolute offsets).
  void add(uint64_t offset, size_t n, const std::vector<wire::Tag> &tags);
  // A new stream starts closed.
  void restart() { open_ = false; }
  uint64_t open() const { return open_items_; }
  uint64_t samples() const { return samples_; }

private:
  bool open_ = false;
  uint64_t open_items_ = 0;
  uint64_t samples_ = 0;
};

struct RecorderOptions {
  // A SigMF base path, a raw file, or "-" for raw samples on out.
  std::string output;
  bool raw = false;
  v1::SampleFormat format = v1::CF32;
  size_t channels = 1;
  double rate = 0;
  double freq = 0;
  bool have_freq = false;
  // Added to stream times to get UTC: host time minus device time.
  int64_t time_offset_ns = 0;
  sigmf::Global global; // hw, recorder, description, author
};

// Writes reads to SigMF, a raw file or a stream. With SigMF, a capture
// segment starts at the first sample, at each rx_time that does not follow
// on from the previous one, and at each rx_freq change; rx_error reads and
// gaps in item offsets become annotations.
class Recorder {
public:
  Recorder(RecorderOptions options, std::ostream &out);
  ~Recorder();
  // Write the first n samples of a read from per-channel buffers. False if
  // the output was closed (a pipe whose reader exited).
  bool add(const ReadResult &r, std::span<void *const> buffers, size_t n);
  // The stream was interrupted: annotate the point (SigMF label
  // "reconnect", once until samples resume) and start a new capture
  // segment at the next sample, with the time offset and frequency resume
  // gives.
  void interrupted(const std::string &why);
  void resume(int64_t time_offset_ns, std::optional<double> freq);
  void finish();
  uint64_t samples() const { return samples_; }
  uint64_t errors() const { return errors_; }
  uint64_t dropped() const { return dropped_; }

private:
  bool write(const void *items, size_t n);
  void capture(uint64_t index, std::optional<int64_t> time_ns);

  RecorderOptions o_;
  std::ostream &out_;
  std::ofstream file_;
  std::unique_ptr<sigmf::Writer> sigmf_;
  size_t sample_size_ = 0;
  std::vector<uint8_t> items_;
  uint64_t samples_ = 0;
  uint64_t errors_ = 0;
  uint64_t dropped_ = 0;
  std::optional<uint64_t> next_offset_;
  // The last capture's start and UTC time, to tell a continuing rx_time.
  std::optional<uint64_t> capture_index_;
  std::optional<int64_t> capture_time_;
  bool first_ = true;
  bool interrupted_ = false;
};

} // namespace sdrstream::ctl
