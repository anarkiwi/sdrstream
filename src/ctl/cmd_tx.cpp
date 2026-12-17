#include "commands.hpp"
#include "ctl.hpp"
#include "options.hpp"
#include "rx_support.hpp"

#include "sdrstream/common/sigmf.hpp"
#include "sdrstream/common/time.hpp"
#include "sdrstream/stream_writer.hpp"
#include "sdrstream/wire/wire.hpp"

#include <algorithm>
#include <atomic>
#include <cerrno>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <mutex>
#include <ostream>
#include <poll.h>
#include <sstream>
#include <unistd.h>

namespace sdrstream::ctl {

namespace {

constexpr size_t kChunkSamples = 16384;
constexpr auto kPoll = std::chrono::milliseconds(200);
// How far ahead a timed start goes when none is given.
constexpr int64_t kDefaultLeadNs = 500000000;

struct TxOptions {
  RadioOptions radio;
  std::string input;
  bool raw = false;
  std::string format;
  std::string repeat = "1";
  std::string start_at;
  bool burst = false;
  double gap = 0;
  bool retune_captures = false;
  std::string data;
  double timeout = 10;
  bool strict = false;
  bool quiet = false;
};

// A failure after the radio was opened; exit status 1.
class TxError : public std::runtime_error {
public:
  using std::runtime_error::runtime_error;
};

v1::Reply call(Session &session, v1::Request req, const char *what) {
  auto f = session.send(std::move(req));
  auto reply = wait_reply(f);
  if (reply.has_error()) {
    throw TxError(std::string(what) + ": " +
                  v1::Error::Code_Name(reply.error().code()) + ": " +
                  reply.error().message());
  }
  return reply;
}

std::string number_text(double v) {
  char buf[64];
  std::snprintf(buf, sizeof(buf), "%.17g", v);
  return buf;
}

// The samples to send: a SigMF recording, a raw file or raw stdin, read as
// interleaved items and rewound for each repetition.
class Source {
public:
  explicit Source(const TxOptions &o) : o_(o) {
    if (o.input == "-" || o.raw) {
      format_ = parse_format(o.format.empty() ? "cf32" : o.format);
      item_ = wire::sample_size(format_);
      if (o.input != "-") {
        file_.open(o.input, std::ios::binary);
        if (!file_) {
          throw UsageError("cannot open " + o.input);
        }
        file_.seekg(0, std::ios::end);
        samples_ = static_cast<uint64_t>(file_.tellg()) / item_;
        file_.seekg(0);
      }
      return;
    }
    if (!o.format.empty()) {
      throw UsageError("--format is for raw input; SigMF gives the datatype");
    }
    try {
      sigmf_ = std::make_unique<sigmf::Reader>(o.input);
    } catch (const std::exception &e) {
      throw UsageError(e.what());
    }
    const auto &m = sigmf_->metadata();
    format_ = sigmf_->format();
    channels_ = m.global.num_channels;
    item_ = sigmf_->item_size() / channels_;
    rate_ = m.global.sample_rate;
    samples_ = sigmf_->samples();
    for (const auto &c : m.captures) {
      if (c.frequency) {
        captures_.push_back(c);
      }
    }
  }

  v1::SampleFormat format() const { return format_; }
  // Bytes of one channel's sample.
  size_t sample_size() const { return item_; }
  size_t channels() const { return channels_; }
  void set_channels(size_t n) { channels_ = n; }
  std::optional<double> rate() const { return rate_; }
  // Samples per channel, unless read from stdin.
  std::optional<uint64_t> samples() const { return samples_; }
  // The captures that give a frequency, in order.
  const std::vector<sigmf::Capture> &captures() const { return captures_; }
  bool rewindable() const { return o_.input != "-"; }

  void rewind() {
    if (sigmf_) {
      sigmf_ = std::make_unique<sigmf::Reader>(o_.input);
    } else {
      file_.clear();
      file_.seekg(0);
    }
  }

  // True once stdin's last sample has been read.
  bool at_end() const { return eof_ && carry_.empty(); }

  // Up to n interleaved items; 0 at the end. Stdin gives what has arrived,
  // holding back one item until more arrive or the input ends, so that the
  // read giving the last item knows it is the last.
  size_t read(void *items, size_t n) {
    if (sigmf_) {
      return sigmf_->read(items, n);
    }
    const size_t item = item_ * channels_;
    auto *p = static_cast<char *>(items);
    if (o_.input != "-") {
      size_t got = 0;
      while (got < n * item && file_) {
        file_.read(p + got, static_cast<std::streamsize>(n * item - got));
        got += static_cast<size_t>(file_.gcount());
      }
      return got / item;
    }
    for (;;) {
      const size_t whole = carry_.size() / item;
      const size_t ready = std::min(n, eof_ ? whole : whole - (whole > 0));
      if (ready > 0 || eof_) {
        std::memcpy(p, carry_.data(), ready * item);
        carry_.erase(0, ready * item);
        if (eof_ && carry_.size() < item) {
          carry_.clear();
        }
        return ready;
      }
      if (stop_requested()) {
        return 0;
      }
      pollfd pfd{STDIN_FILENO, POLLIN, 0};
      const int ready_fds = ::poll(&pfd, 1, static_cast<int>(kPoll.count()));
      if (ready_fds == 0 || (ready_fds < 0 && errno == EINTR)) {
        continue;
      }
      char buf[65536];
      const auto r = ::read(STDIN_FILENO, buf, sizeof(buf));
      if (r < 0 && errno == EINTR) {
        continue;
      }
      if (r <= 0) {
        eof_ = true;
      } else {
        carry_.append(buf, static_cast<size_t>(r));
      }
    }
  }

private:
  const TxOptions &o_;
  v1::SampleFormat format_ = v1::CF32;
  size_t item_ = 0;
  size_t channels_ = 1;
  std::optional<double> rate_;
  std::optional<uint64_t> samples_;
  std::vector<sigmf::Capture> captures_;
  std::unique_ptr<sigmf::Reader> sigmf_;
  std::ifstream file_;
  std::string carry_;
  bool eof_ = false;
};

// The notices about the transmit stream and its radio.
class TxWatch {
public:
  TxWatch(std::string radio_id, std::string stream_id)
      : radio_id_(std::move(radio_id)), stream_id_(std::move(stream_id)) {}

  void on_notice(const v1::Notice &n) {
    std::lock_guard lock(m_);
    if (n.has_radio_lost() && n.radio_id() == radio_id_) {
      lost_ = n.radio_lost().reason();
    }
    if (n.stream_id() != stream_id_) {
      return;
    }
    if (n.has_burst_ack()) {
      ++acks_;
    } else if (n.has_burst_error()) {
      switch (n.burst_error().kind()) {
      case v1::BurstError::UNDERFLOW:
        ++underflows_;
        break;
      case v1::BurstError::LATE:
        ++late_;
        break;
      default:
        ++errors_;
      }
    }
    cv_.notify_all();
  }

  // Wait until acks and late bursts reach n, the radio is lost, a stop is
  // requested or the deadline passes.
  bool wait_done(uint64_t n, std::chrono::steady_clock::time_point deadline) {
    std::unique_lock lock(m_);
    while (acks_ + late_ < n && !lost_ && !stop_requested()) {
      if (cv_.wait_until(
              lock, std::min(deadline, std::chrono::steady_clock::now() +
                                           kPoll)) == std::cv_status::timeout &&
          std::chrono::steady_clock::now() >= deadline) {
        return false;
      }
    }
    return acks_ + late_ >= n;
  }

  std::optional<std::string> lost() const {
    std::lock_guard lock(m_);
    return lost_;
  }
  uint64_t underflows() const {
    std::lock_guard lock(m_);
    return underflows_;
  }
  uint64_t late() const {
    std::lock_guard lock(m_);
    return late_;
  }
  uint64_t errors() const {
    std::lock_guard lock(m_);
    return errors_;
  }
  uint64_t acks() const {
    std::lock_guard lock(m_);
    return acks_;
  }

private:
  std::string radio_id_;
  std::string stream_id_;
  mutable std::mutex m_;
  std::condition_variable cv_;
  std::optional<std::string> lost_;
  uint64_t acks_ = 0;
  uint64_t underflows_ = 0;
  uint64_t late_ = 0;
  uint64_t errors_ = 0;
};

std::string unique_id() {
  static std::atomic<unsigned> n{0};
  return std::to_string(getpid()) + "-" + std::to_string(n++);
}

const v1::ChannelState *tx_state(const v1::ConfigureReply &c,
                                 uint32_t channel) {
  for (const auto &s : c.state()) {
    if (s.channel() == channel && s.direction() == v1::TX) {
      return &s;
    }
  }
  return nullptr;
}

class Transmitter {
public:
  Transmitter(Context &ctx, const TxOptions &o) : ctx_(ctx), o_(o), src_(o) {}

  int run();

private:
  void open();
  void send_all();
  // Send n items from per-channel buffers, retrying until all are queued;
  // false if stopped first.
  bool send(std::vector<const void *> ptrs, size_t n, BurstMeta meta);
  void tune_at(double freq, int64_t device_ns);
  std::string fields() const;
  void check();

  Context &ctx_;
  const TxOptions &o_;
  Source src_;
  std::optional<uint64_t> reps_;
  std::vector<uint32_t> channels_;
  std::string radio_id_;
  std::string stream_id_;
  std::shared_ptr<TxWatch> watch_;
  std::unique_ptr<Client> client_;
  std::unique_ptr<Session> session_;
  std::unique_ptr<StreamWriter> writer_;
  std::unique_ptr<Progress> progress_;
  double rate_ = 0;
  bool device_timed_ = false;
  // Device time of the first sample, for timed starts.
  std::optional<int64_t> start_ns_;
  // Host minus device time.
  int64_t offset_ns_ = 0;
  uint64_t sent_ = 0;
  uint64_t rep_ = 0;
  uint64_t bursts_ = 0;
  bool stopped_ = false;
};

std::string Transmitter::fields() const {
  std::string f = "underflows " + std::to_string(watch_->underflows()) +
                  ", late " + std::to_string(watch_->late()) + ", rep " +
                  std::to_string(reps_ ? std::min(rep_ + 1, *reps_) : rep_ + 1);
  if (reps_) {
    f += "/" + std::to_string(*reps_);
  }
  return f;
}

void Transmitter::check() {
  if (const auto why = watch_->lost()) {
    throw TxError("radio lost: " + *why);
  }
  if (session_->closed()) {
    throw TxError("session ended: " + session_->end_reason());
  }
}

void Transmitter::open() {
  auto ro = o_.radio;
  if (!ro.direction.empty() && parse_direction(ro.direction) != v1::TX) {
    throw UsageError("tx transmits: --direction must be tx");
  }
  ro.direction = "tx";
  if (ro.rate.empty() && src_.rate()) {
    ro.rate = number_text(*src_.rate());
  }
  if (ro.freq.empty() && !src_.captures().empty()) {
    ro.freq = number_text(*src_.captures().front().frequency);
  }
  auto open = load_radio(ro);
  channels_ = radio_channels(open, ro);
  if (o_.input == "-" || o_.raw) {
    src_.set_channels(channels_.size());
  } else if (src_.channels() != channels_.size()) {
    throw UsageError("the input has " + std::to_string(src_.channels()) +
                     " channel(s) but " + std::to_string(channels_.size()) +
                     " are selected");
  }
  if ((o_.burst || o_.retune_captures) && !src_.samples()) {
    throw UsageError("--burst and --retune-captures need a file input");
  }
  if (o_.retune_captures && src_.captures().empty()) {
    throw UsageError("--retune-captures needs SigMF captures with "
                     "core:frequency");
  }
  const auto unique = unique_id();
  if (open.radio_id().empty()) {
    open.set_radio_id("tx-" + unique);
  }
  open.set_lifetime(v1::SESSION);
  radio_id_ = open.radio_id();
  stream_id_ = "tx-" + unique;
  watch_ = std::make_shared<TxWatch>(radio_id_, stream_id_);
  client_ = ctx_.connect();
  session_ =
      client_->session([w = watch_](const v1::Notice &n) { w->on_notice(n); });

  v1::Request req;
  *req.mutable_radio_open() = open;
  const auto configured = call(*session_, req, "radio open").configure();
  req.Clear();
  req.mutable_radio_info()->set_radio_id(radio_id_);
  const auto info = call(*session_, req, "radio info").radio_info();
  device_timed_ = info.capabilities().hardware_time() &&
                  info.capabilities().timed_streams();
  if (const auto *st = tx_state(configured, channels_[0])) {
    rate_ = st->rate();
  }

  req.Clear();
  auto *sc = req.mutable_stream_create();
  sc->set_stream_id(stream_id_);
  sc->set_radio_id(radio_id_);
  sc->set_direction(v1::TX);
  for (auto c : channels_) {
    sc->add_channels(c);
  }
  const auto layout = channels_.size() > 1 ? v1::INTERLEAVED : v1::SEPARATE;
  sc->set_layout(layout);
  sc->set_wire_format(src_.format());
  sc->set_lifetime(v1::SESSION);
  auto *z = sc->mutable_zmq();
  z->set_socket(v1::ZmqTransport::PULL);
  z->add_endpoints(bind_endpoint(o_.data, ctx_.server, unique, "tx"));
  z->set_tags(true);
  const auto created = call(*session_, req, "stream create").stream_create();

  StreamWriterConfig wc;
  wc.endpoints = {connect_endpoint(created.endpoints(0), o_.data, ctx_.server)};
  wc.socket = v1::ZmqTransport::PUSH;
  wc.wire_format = src_.format();
  wc.input_format = src_.format();
  wc.layout = layout;
  wc.channels = channels_.size();
  writer_ = std::make_unique<StreamWriter>(wc);

  req.Clear();
  req.mutable_stream_start()->set_stream_id(stream_id_);
  call(*session_, req, "stream start");

  const bool timed = !o_.start_at.empty() || o_.burst || o_.retune_captures;
  if (!timed) {
    return;
  }
  if ((o_.burst || o_.retune_captures) && rate_ <= 0) {
    throw TxError("the radio reports no transmit sample rate");
  }
  if (!device_timed_) {
    if (o_.retune_captures) {
      throw TxError("--retune-captures needs a radio with timed streams");
    }
    // A host-timed start: wait, then send untimed.
    if (!o_.start_at.empty()) {
      const auto at = parse_timing(o_.start_at, "host");
      const int64_t when =
          at.has_rel_ns() ? host_now_ns() + at.rel_ns() : at.abs_ns();
      const auto wait =
          std::chrono::nanoseconds(std::max<int64_t>(0, when - host_now_ns()));
      if (wait_stop(
              std::chrono::duration_cast<std::chrono::milliseconds>(wait))) {
        stopped_ = true;
      }
    }
    return;
  }
  req.Clear();
  req.mutable_get_time()->set_radio_id(radio_id_);
  const auto t = call(*session_, req, "time get").time();
  offset_ns_ =
      (t.host_before_ns() + t.host_after_ns()) / 2 - t.device_time_ns();
  if (o_.start_at.empty()) {
    start_ns_ = t.device_time_ns() + kDefaultLeadNs;
  } else {
    const auto at = parse_timing(o_.start_at, "device");
    start_ns_ = at.has_rel_ns() ? t.device_time_ns() + at.rel_ns()
                                : at.abs_ns() - offset_ns_;
  }
}

void Transmitter::tune_at(double freq, int64_t device_ns) {
  v1::Request req;
  auto *tune = req.mutable_tune();
  tune->set_radio_id(radio_id_);
  tune->set_direction(v1::TX);
  for (auto c : channels_) {
    tune->add_channels(c);
  }
  tune->set_freq(freq);
  auto *at = req.mutable_at();
  at->set_clock(v1::Timing::DEVICE);
  at->set_abs_ns(device_ns);
  call(*session_, req, "tune");
}

bool Transmitter::send(std::vector<const void *> ptrs, size_t n,
                       BurstMeta meta) {
  const size_t size = src_.sample_size();
  size_t done = 0;
  while (done < n) {
    if (stop_requested()) {
      return false;
    }
    check();
    const size_t k = writer_->send(ptrs, n - done, meta, kPoll);
    done += k;
    sent_ += k;
    for (auto &p : ptrs) {
      p = static_cast<const char *>(p) + k * size;
    }
    if (k > 0) {
      meta.sob = false;
      meta.time_ns.reset();
    }
    progress_->update(sent_, fields());
  }
  return true;
}

void Transmitter::send_all() {
  const size_t nch = channels_.size();
  const size_t size = src_.sample_size();
  const auto len = src_.samples();
  const auto &captures = src_.captures();
  // Device time offset of each repetition from the start.
  const auto rep_offset_ns = [&](uint64_t k) -> int64_t {
    const double per = static_cast<double>(*len) / rate_;
    return static_cast<int64_t>(std::llround(
        static_cast<double>(k) * (per + (o_.burst ? o_.gap : 0)) * 1e9));
  };
  std::vector<uint8_t> items(kChunkSamples * size * nch);
  std::vector<std::vector<uint8_t>> chans(
      nch, std::vector<uint8_t>(kChunkSamples * size));
  bool first = true;
  for (rep_ = 0; !reps_ || rep_ < *reps_; ++rep_) {
    if (rep_ > 0) {
      src_.rewind();
    }
    const bool last_rep = reps_ && rep_ + 1 == *reps_;
    std::optional<int64_t> rep_start;
    if (start_ns_ && len) {
      rep_start = *start_ns_ + rep_offset_ns(rep_);
    } else if (start_ns_) {
      rep_start = start_ns_;
    }
    size_t next_capture = 0;
    uint64_t pos = 0;
    bool burst_open = false;
    for (;;) {
      size_t want = kChunkSamples;
      if (o_.retune_captures) {
        while (next_capture < captures.size() &&
               captures[next_capture].sample_start <= pos) {
          const auto &c = captures[next_capture++];
          if (rep_start) {
            tune_at(*c.frequency,
                    *rep_start + static_cast<int64_t>(std::llround(
                                     static_cast<double>(c.sample_start) * 1e9 /
                                     rate_)));
          }
        }
        if (next_capture < captures.size()) {
          want = static_cast<size_t>(std::min<uint64_t>(
              want, captures[next_capture].sample_start - pos));
        }
      }
      const size_t n = src_.read(items.data(), want);
      const bool end = n == 0 || (len ? pos + n >= *len : src_.at_end());
      BurstMeta meta;
      if (o_.burst ? !burst_open : first) {
        meta.sob = true;
        if (o_.burst && start_ns_ && len) {
          meta.time_ns = rep_start;
        } else if (first) {
          meta.time_ns = start_ns_;
        }
        burst_open = true;
      }
      meta.eob = end && (o_.burst || last_rep || !src_.rewindable());
      if (n > 0) {
        std::vector<const void *> ptrs;
        if (nch == 1) {
          ptrs.push_back(items.data());
        } else {
          std::vector<void *> outs;
          for (auto &c : chans) {
            outs.push_back(c.data());
          }
          wire::deinterleave(items.data(), size, outs, n);
          for (auto &c : chans) {
            ptrs.push_back(c.data());
          }
        }
        if (!send(ptrs, n, meta)) {
          stopped_ = true;
          return;
        }
        first = false;
        if (meta.eob) {
          ++bursts_;
        }
      }
      pos += n;
      if (end) {
        break;
      }
    }
    if (!src_.rewindable()) {
      ++rep_;
      return;
    }
  }
}

int Transmitter::run() {
  const auto reps = parse_retry(o_.repeat);
  if (reps && *reps == 0) {
    throw UsageError("--repeat is at least 1, or forever");
  }
  reps_ = reps;
  if (o_.raw && o_.input == "-") {
    throw UsageError("--raw names a file; - is already raw");
  }
  if (o_.input == "-" && reps_ != std::optional<uint64_t>(1)) {
    throw UsageError("stdin cannot be repeated");
  }
  progress_ = std::make_unique<Progress>(
      ctx_.err, !o_.quiet,
      src_.samples() && reps_
          ? std::optional<uint64_t>(*src_.samples() * *reps_)
          : std::nullopt,
      std::chrono::milliseconds(500), "tx");
  int status = 0;
  try {
    open();
    if (!stopped_) {
      send_all();
    }
    if (!stopped_) {
      // Wait for the device to finish: its acknowledgements, or the end of
      // the samples' time plus the stall timeout.
      auto deadline =
          std::chrono::steady_clock::now() +
          std::chrono::milliseconds(static_cast<int64_t>(o_.timeout * 1000));
      if (start_ns_ && src_.samples() && rate_ > 0 && reps_) {
        const double per = static_cast<double>(*src_.samples()) / rate_;
        const double total =
            static_cast<double>(*reps_) * (per + (o_.burst ? o_.gap : 0));
        const int64_t end_host =
            *start_ns_ + offset_ns_ + static_cast<int64_t>(total * 1e9);
        deadline += std::chrono::nanoseconds(
            std::max<int64_t>(0, end_host - host_now_ns()));
      }
      if (!watch_->wait_done(bursts_, deadline) && !stop_requested()) {
        check();
        progress_->log("tx: " + std::to_string(watch_->acks()) + " of " +
                       std::to_string(bursts_) +
                       " burst(s) acknowledged before the timeout");
      }
      check();
    }
  } catch (const Interrupted &) {
    if (!session_) {
      throw;
    }
  } catch (const TxError &e) {
    progress_->log(std::string("error: ") + e.what());
    status = 1;
  } catch (const StreamBroken &e) {
    progress_->log(std::string("error: ") + e.what());
    status = 1;
  }
  if (session_) {
    session_->close(std::chrono::seconds(1));
  }
  progress_->finish(sent_, watch_ ? fields() : std::string());
  if (status == 0 && o_.strict && watch_ &&
      (watch_->underflows() > 0 || watch_->late() > 0 ||
       watch_->errors() > 0)) {
    progress_->log("tx: underflows or late bursts with --strict");
    status = 1;
  }
  return status;
}

} // namespace

void add_tx(CLI::App &app, Context &ctx) {
  auto o = std::make_shared<TxOptions>();
  auto *cmd = add_sub(app, "tx",
                      "Open a radio for this command's lifetime and transmit "
                      "a SigMF recording, a raw file or stdin");
  add_radio_options(cmd, o->radio, "--channels");
  cmd->add_option("-i,--input", o->input,
                  "SigMF recording (base path, .sigmf-meta or .sigmf-data), "
                  "a file with --raw, or - for raw samples on stdin")
      ->required();
  cmd->add_flag("--raw", o->raw, "Read a raw sample file instead of SigMF");
  cmd->add_option("--format", o->format,
                  "Raw input format: cf32 (default), cs16, cs8, cu8");
  cmd->add_option("--repeat", o->repeat,
                  "Times to transmit the input, or forever")
      ->capture_default_str();
  cmd->add_option("--start-at", o->start_at,
                  "Start at +SECONDS from now or at SECONDS since the epoch: "
                  "a device-timed burst where the radio has hardware time, "
                  "else a host-timed start");
  cmd->add_flag("--burst", o->burst,
                "Send each repetition as a timed burst (start and end of "
                "burst), --gap seconds apart");
  cmd->add_option("--gap", o->gap, "Seconds between bursts with --burst")
      ->capture_default_str()
      ->check(CLI::NonNegativeNumber);
  cmd->add_flag("--retune-captures", o->retune_captures,
                "Tune to each SigMF capture's core:frequency, device-timed "
                "at its first sample");
  cmd->add_option("--data", o->data,
                  "Data endpoint for the server to bind (default: ipc:// "
                  "beside a Unix socket server, else tcp on any port)");
  cmd->add_option("--timeout", o->timeout,
                  "Seconds to wait, after the last sample's time, for the "
                  "radio to acknowledge the end of transmission")
      ->capture_default_str()
      ->check(CLI::PositiveNumber);
  cmd->add_flag("--strict", o->strict,
                "Exit 1 if the radio reported an underflow or a late burst");
  cmd->add_flag("-q,--quiet", o->quiet, "No progress line");
  cmd->callback([&ctx, o] {
    ctx.action = [&ctx, o] {
      Transmitter t(ctx, *o);
      return t.run();
    };
  });
}

} // namespace sdrstream::ctl
