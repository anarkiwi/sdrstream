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
// path beside the server's Unix socket, else tcp://*:0.
std::string bind_endpoint(const std::string &data, const std::string &server,
                          const std::string &unique);

// The endpoint to connect to the server's bound endpoint: ipc:// as bound;
// tcp:// on the host of data if it names one, else the server's host.
std::string connect_endpoint(const std::string &bound, const std::string &data,
                             const std::string &server);

// "1.23M"-style count.
std::string si(double v);
// "mm:ss" or "h:mm:ss".
std::string clock_text(double seconds);

// A tqdm-style progress line on err, redrawn in place at most every
// interval and once at the end.
class Progress {
public:
  Progress(std::ostream &err, bool enabled, std::optional<uint64_t> total,
           std::chrono::milliseconds interval = std::chrono::milliseconds(500));
  void update(uint64_t samples, uint64_t errors, uint64_t dropped);
  void finish(uint64_t samples, uint64_t errors, uint64_t dropped);
  // elapsed: seconds since the start; streaming: seconds since the first
  // sample, for the rate.
  std::string line(uint64_t samples, uint64_t errors, uint64_t dropped,
                   double elapsed, double streaming) const;

private:
  std::ostream &err_;
  bool enabled_;
  std::optional<uint64_t> total_;
  std::chrono::milliseconds interval_;
  std::chrono::steady_clock::time_point start_;
  std::chrono::steady_clock::time_point last_;
  std::optional<std::chrono::steady_clock::time_point> first_;
  bool drawn_ = false;
  void draw(uint64_t samples, uint64_t errors, uint64_t dropped);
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
};

} // namespace sdrstream::ctl
