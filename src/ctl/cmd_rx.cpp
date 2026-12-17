#include "commands.hpp"
#include "ctl.hpp"
#include "options.hpp"
#include "rx_support.hpp"

#include "sdrstream/common/time.hpp"
#include "sdrstream/stream_reader.hpp"
#include "sdrstream/wire/wire.hpp"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <mutex>
#include <ostream>
#include <sstream>
#include <unistd.h>

namespace sdrstream::ctl {

namespace {

constexpr size_t kChunkSamples = 16384;
constexpr auto kPoll = std::chrono::milliseconds(200);

struct RxOptions {
  RadioOptions radio;
  std::string format = "cf32";
  std::string output;
  bool raw = false;
  double duration = 0;
  uint64_t nsamples = 0;
  std::string start_at;
  std::string data;
  bool tags = true;
  bool quiet = false;
  std::string socket = "push";
  std::string compress = "none";
  SquelchOptions squelch;
  double timeout = 10;
  std::string retry = "0";
  double retry_delay = 1;
  double retry_max_delay = 30;
  std::string description;
  std::string author;
};

std::string unique_id() {
  static std::atomic<unsigned> n{0};
  return std::to_string(getpid()) + "-" + std::to_string(n++);
}

// A request the server answered with an error.
class ReplyError : public std::runtime_error {
public:
  ReplyError(v1::Error::Code code, const std::string &message)
      : std::runtime_error(message), code_(code) {}
  v1::Error::Code code() const { return code_; }

private:
  v1::Error::Code code_;
};

// The reply to req, or a ReplyError naming what failed.
v1::Reply call(Session &session, v1::Request req, const char *what) {
  auto f = session.send(std::move(req));
  auto reply = wait_reply(f);
  if (reply.has_error()) {
    throw ReplyError(reply.error().code(),
                     std::string(what) + ": " +
                         v1::Error::Code_Name(reply.error().code()) + ": " +
                         reply.error().message());
  }
  return reply;
}

const v1::ChannelState *channel_state(const v1::ConfigureReply &c,
                                      uint32_t channel) {
  for (const auto &s : c.state()) {
    if (s.channel() == channel && s.direction() != v1::TX) {
      return &s;
    }
  }
  return nullptr;
}

// Seconds from now until a --start-at time, for the no-data timeout.
double start_delay(const std::string &start_at) {
  if (start_at.empty() || start_at == "pps") {
    return start_at.empty() ? 0 : 1;
  }
  if (start_at[0] == '+') {
    return parse_number(start_at.substr(1));
  }
  return std::max(0.0, parse_number(start_at) -
                           static_cast<double>(host_now_ns()) / 1e9);
}

// What rx keeps across attempts.
struct RxState {
  v1::RadioOpen open;
  std::vector<uint32_t> channels;
  v1::SampleFormat wire_format = v1::CF32;
  v1::ZmqTransport::Socket socket = v1::ZmqTransport::PUSH;
  v1::Compression compression;
  std::optional<v1::Squelch> squelch;
  SquelchMeter squelch_meter;
  // Received across attempts, on the wire and decompressed.
  uint64_t wire_bytes = 0;
  uint64_t message_bytes = 0;
  std::unique_ptr<Recorder> recorder;
  std::optional<uint64_t> total;
  Progress *progress = nullptr;
};

// How one attempt ended.
struct Attempt {
  enum class Outcome { DONE, STOPPED, FAILED };
  Outcome outcome = Outcome::DONE;
  std::string error;
  bool retryable = true;
  // Seconds from its first sample to its end.
  double streamed = 0;
};

Attempt failed(const std::string &error, bool retryable = true) {
  return {Attempt::Outcome::FAILED, error, retryable, 0};
}

// The radio's notices: whether it was lost, and why, and the squelch noise
// floor of its stream's periodic stats.
class LostWatch {
public:
  void on_notice(const std::string &radio_id, const v1::Notice &n) {
    if (n.radio_id() != radio_id) {
      return;
    }
    std::lock_guard lock(m_);
    if (n.has_radio_lost()) {
      reason_ = n.radio_lost().reason();
    }
    if (n.has_stats() && n.stats().has_squelch_noise_floor_db()) {
      floor_db_ = n.stats().squelch_noise_floor_db();
    }
  }
  std::optional<std::string> reason() const {
    std::lock_guard lock(m_);
    return reason_;
  }
  std::optional<double> floor_db() const {
    std::lock_guard lock(m_);
    return floor_db_;
  }

private:
  mutable std::mutex m_;
  std::optional<std::string> reason_;
  std::optional<double> floor_db_;
};

// Open the radio, stream from it and record until done, stopped or failed.
Attempt attempt(Context &ctx, const RxOptions &o, RxState &st) {
  auto open = st.open;
  const auto unique = unique_id();
  if (open.radio_id().empty()) {
    open.set_radio_id("rx-" + unique);
  }
  open.set_lifetime(v1::SESSION);
  // A timed start applies until samples have been written; a resumed
  // stream starts at once.
  const bool resumed = st.recorder && st.recorder->samples() > 0;
  const auto start_at = resumed ? std::string() : o.start_at;
  if (!start_at.empty()) {
    open.set_rx_mode(v1::RadioOpen::MANUAL);
  }
  const bool manual = open.rx_mode() == v1::RadioOpen::MANUAL;
  const auto radio_id = open.radio_id();
  const auto &channels = st.channels;

  auto lost = std::make_shared<LostWatch>();
  auto client = ctx.connect();
  auto session = client->session(
      [lost, radio_id](const v1::Notice &n) { lost->on_notice(radio_id, n); });
  v1::Request req;
  *req.mutable_radio_open() = open;
  const auto configured = call(*session, req, "radio open").configure();
  req.Clear();
  req.mutable_radio_info()->set_radio_id(radio_id);
  const auto info = call(*session, req, "radio info").radio_info();

  // Host minus device time, so stream times convert to UTC.
  int64_t time_offset_ns = 0;
  if (info.capabilities().hardware_time()) {
    req.Clear();
    req.mutable_get_time()->set_radio_id(radio_id);
    const auto t = call(*session, req, "time get").time();
    time_offset_ns =
        (t.host_before_ns() + t.host_after_ns()) / 2 - t.device_time_ns();
  }
  const auto *state = channel_state(configured, channels[0]);
  if (!st.recorder) {
    RecorderOptions ro;
    ro.output = o.output;
    ro.raw = o.raw;
    ro.format = st.wire_format;
    ro.channels = channels.size();
    if (state) {
      ro.rate = state->rate();
      ro.freq = state->freq();
      ro.have_freq = true;
    }
    ro.global.hw = info.driver() + " (" + info.hardware_key() + ")";
    ro.global.recorder = "sdrstream";
    ro.global.description = o.description;
    ro.global.author = o.author;
    ro.time_offset_ns = time_offset_ns;
    if (o.nsamples > 0) {
      st.total = o.nsamples;
    } else if (o.duration > 0) {
      if (ro.rate <= 0) {
        throw UsageError("--duration needs a sample rate for channel " +
                         std::to_string(channels[0]));
      }
      st.total = static_cast<uint64_t>(std::llround(o.duration * ro.rate));
    }
    try {
      st.recorder = std::make_unique<Recorder>(ro, ctx.out);
    } catch (const std::exception &e) {
      return failed(e.what(), false);
    }
    st.progress->set_total(st.total);
  } else {
    st.recorder->resume(time_offset_ns,
                        state ? std::optional(state->freq()) : std::nullopt);
  }
  auto &recorder = *st.recorder;
  const auto &total = st.total;

  req.Clear();
  auto *sc = req.mutable_stream_create();
  const std::string stream_id = "rx-" + unique;
  sc->set_stream_id(stream_id);
  sc->set_radio_id(radio_id);
  sc->set_direction(v1::RX);
  for (auto c : channels) {
    sc->add_channels(c);
  }
  sc->set_layout(channels.size() > 1 ? v1::INTERLEAVED : v1::SEPARATE);
  sc->set_wire_format(st.wire_format);
  sc->set_lifetime(v1::SESSION);
  auto *z = sc->mutable_zmq();
  z->set_socket(st.socket);
  z->add_endpoints(bind_endpoint(o.data, ctx.server, unique));
  z->set_tags(o.tags);
  *z->mutable_compression() = st.compression;
  if (st.squelch) {
    *z->mutable_squelch() = *st.squelch;
  }
  const auto created = call(*session, req, "stream create").stream_create();
  const bool metered =
      o.tags && created.has_squelch() && created.squelch().tags();
  st.squelch_meter.restart();

  StreamReaderConfig rc;
  rc.endpoints = {connect_endpoint(created.endpoints(0), o.data, ctx.server)};
  rc.socket = st.socket == v1::ZmqTransport::PUB ? v1::ZmqTransport::SUB
                                                 : v1::ZmqTransport::PULL;
  rc.tags = o.tags;
  rc.wire_format = st.wire_format;
  rc.layout = channels.size() > 1 ? v1::INTERLEAVED : v1::SEPARATE;
  rc.channels = channels.size();
  rc.compression = created.compression();
  StreamReader reader(rc);
  const bool compressed = wire::compressed(created.compression());
  uint64_t counted_wire = 0;
  uint64_t counted_message = 0;
  const auto count_wire = [&] {
    st.wire_bytes += reader.wire_bytes() - counted_wire;
    st.message_bytes += reader.message_bytes() - counted_message;
    counted_wire = reader.wire_bytes();
    counted_message = reader.message_bytes();
    st.progress->set_wire(st.wire_bytes, st.message_bytes, compressed);
  };

  req.Clear();
  req.mutable_stream_start()->set_stream_id(stream_id);
  call(*session, req, "stream start");

  std::optional<std::future<v1::Reply>> command;
  if (manual) {
    req.Clear();
    auto *cmd = req.mutable_stream_command();
    cmd->set_radio_id(radio_id);
    cmd->set_direction(v1::RX);
    if (total) {
      cmd->set_mode(v1::StreamCommand::NUM_SAMPS_AND_DONE);
      cmd->set_num_samples(*total - recorder.samples());
    } else {
      cmd->set_mode(v1::StreamCommand::START_CONTINUOUS);
    }
    if (!start_at.empty()) {
      const bool device = info.capabilities().timed_streams();
      auto at = parse_timing(start_at, device ? "device" : "host");
      if (device && at.has_abs_ns()) {
        at.set_abs_ns(at.abs_ns() - time_offset_ns);
      }
      *req.mutable_at() = at;
    }
    command = session->send(req);
  }

  std::vector<std::vector<uint8_t>> bufs(channels.size());
  std::vector<void *> ptrs;
  for (auto &b : bufs) {
    b.resize(kChunkSamples * wire::sample_size(st.wire_format));
    ptrs.push_back(b.data());
  }
  const double patience = o.timeout + start_delay(start_at);
  auto last_data = std::chrono::steady_clock::now();
  std::optional<std::chrono::steady_clock::time_point> first_data;
  Attempt result;
  const auto end = [&](Attempt a) {
    if (first_data) {
      a.streamed = std::chrono::duration<double>(
                       std::chrono::steady_clock::now() - *first_data)
                       .count();
    }
    session->close(std::chrono::seconds(1));
    return a;
  };
  for (;;) {
    if (stop_requested()) {
      return end({Attempt::Outcome::STOPPED, {}, false, 0});
    }
    if (const auto why = lost->reason()) {
      return end(failed("radio lost: " + *why));
    }
    if (command && command->wait_for(std::chrono::seconds(0)) ==
                       std::future_status::ready) {
      const auto r = command->get();
      command.reset();
      if (r.has_error()) {
        return end(
            failed("stream command: " + v1::Error::Code_Name(r.error().code()) +
                       ": " + r.error().message(),
                   r.error().code() != v1::Error::INVALID_ARGUMENT &&
                       r.error().code() != v1::Error::UNSUPPORTED));
      }
    }
    size_t want = kChunkSamples;
    if (total) {
      want = static_cast<size_t>(
          std::min<uint64_t>(want, *total - recorder.samples()));
    }
    const auto r = reader.recv(ptrs, want, kPoll);
    count_wire();
    const auto now = std::chrono::steady_clock::now();
    if (r.error == "timeout" && r.tags.empty()) {
      if (session->closed()) {
        return end(failed("session ended: " + session->end_reason()));
      }
      if (std::chrono::duration<double>(now - last_data).count() > patience) {
        std::ostringstream msg;
        msg << "no samples for " << patience << " s";
        return end(failed(msg.str()));
      }
      st.progress->update(recorder.samples(), recorder.errors(),
                          recorder.dropped());
      continue;
    }
    last_data = now;
    if (r.n > 0 && !first_data) {
      first_data = now;
    }
    if (metered) {
      st.squelch_meter.add(r.offset, r.n, r.tags);
      st.progress->set_squelch(st.squelch_meter.open(),
                               st.squelch_meter.samples());
    }
    if (const auto floor = lost->floor_db()) {
      st.progress->set_floor(*floor);
    }
    if (!recorder.add(r, ptrs, r.error.empty() ? r.n : 0)) {
      return end({Attempt::Outcome::DONE, {}, false, 0});
    }
    st.progress->update(recorder.samples(), recorder.errors(),
                        recorder.dropped());
    if (total && (recorder.samples() >= *total || (manual && r.eob))) {
      return end({Attempt::Outcome::DONE, {}, false, 0});
    }
  }
}

int rx(Context &ctx, const RxOptions &o) {
  if (o.duration > 0 && o.nsamples > 0) {
    throw UsageError("--duration and --nsamples are exclusive");
  }
  if (o.raw && o.output == "-") {
    throw UsageError("--raw names a file; - is already raw");
  }
  RxState st;
  st.wire_format = parse_format(o.format);
  st.socket = o.socket == "pub"    ? v1::ZmqTransport::PUB
              : o.socket == "push" ? v1::ZmqTransport::PUSH
                                   : v1::ZmqTransport::SOCKET_UNSPECIFIED;
  if (st.socket == v1::ZmqTransport::SOCKET_UNSPECIFIED) {
    throw UsageError("--socket is push or pub");
  }
  st.compression = parse_compression(o.compress);
  st.squelch = parse_squelch(o.squelch);
  RetryPolicy retry(parse_retry(o.retry), o.retry_delay, o.retry_max_delay);
  st.open = load_radio(o.radio);
  st.channels = radio_channels(st.open, o.radio);
  Progress progress(ctx.err, !o.quiet, std::nullopt);
  st.progress = &progress;

  int status = 0;
  for (;;) {
    Attempt a;
    try {
      a = attempt(ctx, o, st);
    } catch (const UsageError &) {
      throw;
    } catch (const Interrupted &) {
      if (!st.recorder) {
        throw;
      }
      a.outcome = Attempt::Outcome::STOPPED;
    } catch (const ReplyError &e) {
      a = failed(e.what(), e.code() != v1::Error::INVALID_ARGUMENT &&
                               e.code() != v1::Error::UNSUPPORTED);
    } catch (const std::exception &e) {
      a = failed(e.what());
    }
    if (a.outcome != Attempt::Outcome::FAILED) {
      break;
    }
    const auto delay = a.retryable ? retry.next(a.streamed) : std::nullopt;
    if (!delay) {
      progress.log("error: " + a.error);
      status = 1;
      break;
    }
    std::ostringstream msg;
    msg << "rx: attempt " << retry.failures() << " failed: " << a.error
        << "; retrying in " << *delay << " s";
    progress.log(msg.str());
    progress.reconnecting(st.recorder ? st.recorder->samples() : 0);
    if (st.recorder) {
      st.recorder->interrupted(a.error);
    }
    if (wait_stop(std::chrono::milliseconds(
            static_cast<int64_t>(std::llround(*delay * 1000))))) {
      if (!st.recorder) {
        throw Interrupted();
      }
      break;
    }
  }
  if (st.recorder) {
    st.recorder->finish();
    progress.finish(st.recorder->samples(), st.recorder->errors(),
                    st.recorder->dropped());
  }
  return status;
}

} // namespace

void add_rx(CLI::App &app, Context &ctx) {
  auto o = std::make_shared<RxOptions>();
  auto *cmd = add_sub(app, "rx",
                      "Open a radio for this command's lifetime, stream from "
                      "it and record to SigMF, a raw file or stdout");
  add_radio_options(cmd, o->radio, "--channels");
  cmd->add_option("-o,--output", o->output,
                  "SigMF base path (writes BASE.sigmf-data and "
                  "BASE.sigmf-meta), a file with --raw, or - for raw samples "
                  "on stdout")
      ->required();
  cmd->add_flag("--raw", o->raw, "Write a raw sample file instead of SigMF");
  cmd->add_option("--format", o->format,
                  "Wire and file format: cf32, cs16, "
                  "cs8, cu8")
      ->capture_default_str();
  cmd->add_option("--duration", o->duration, "Seconds to record")
      ->check(CLI::PositiveNumber);
  cmd->add_option("--nsamples", o->nsamples, "Samples to record")
      ->check(CLI::PositiveNumber);
  cmd->add_option("--start-at", o->start_at,
                  "Start at +SECONDS from now or at SECONDS since the epoch, "
                  "on the device clock where the radio has one");
  cmd->add_option("--data", o->data,
                  "Data endpoint for the server to bind (default: ipc:// "
                  "beside a Unix socket server, else tcp on any port)");
  cmd->add_flag("--tags,!--no-tags", o->tags,
                "Tagged stream (needed for SigMF times and frequencies, "
                "default on)");
  cmd->add_option("--socket", o->socket, "push (no loss, one reader) or pub")
      ->capture_default_str();
  cmd->add_option("--compress", o->compress,
                  "none, zstd or zstd:LEVEL: compress each data message")
      ->capture_default_str();
  add_squelch_options(cmd, o->squelch);
  cmd->add_option("--stall-timeout,--timeout", o->timeout,
                  "Seconds without samples, while streaming, that count as a "
                  "failure")
      ->capture_default_str()
      ->check(CLI::PositiveNumber);
  cmd->add_option("--retry", o->retry,
                  "Failed attempts in a row to retry, or forever: each retry "
                  "reconnects, reopens the radio and resumes the output")
      ->capture_default_str();
  cmd->add_option("--retry-delay", o->retry_delay,
                  "Seconds before the first retry, doubling after each")
      ->capture_default_str()
      ->check(CLI::PositiveNumber);
  cmd->add_option("--retry-max-delay", o->retry_max_delay,
                  "Longest delay between retries; streaming this long "
                  "resets the delay and the count")
      ->capture_default_str()
      ->check(CLI::PositiveNumber);
  cmd->add_option("--description", o->description, "SigMF description");
  cmd->add_option("--author", o->author, "SigMF author");
  cmd->add_flag("-q,--quiet", o->quiet, "No progress line");
  cmd->callback([&ctx, o] { ctx.action = [&ctx, o] { return rx(ctx, *o); }; });
}

} // namespace sdrstream::ctl
