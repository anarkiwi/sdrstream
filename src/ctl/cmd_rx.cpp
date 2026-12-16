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
#include <ostream>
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
  double timeout = 10;
  std::string description;
  std::string author;
};

std::string unique_id() {
  static std::atomic<unsigned> n{0};
  return std::to_string(getpid()) + "-" + std::to_string(n++);
}

// The reply to req, or a runtime_error naming what failed.
v1::Reply call(Session &session, v1::Request req, const char *what) {
  auto f = session.send(std::move(req));
  auto reply = wait_reply(f);
  if (reply.has_error()) {
    throw std::runtime_error(std::string(what) + ": " +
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

int rx(Context &ctx, const RxOptions &o) {
  if (o.duration > 0 && o.nsamples > 0) {
    throw UsageError("--duration and --nsamples are exclusive");
  }
  if (o.raw && o.output == "-") {
    throw UsageError("--raw names a file; - is already raw");
  }
  const auto wire_format = parse_format(o.format);
  const auto socket = o.socket == "pub" ? v1::ZmqTransport::PUB
                      : o.socket == "push"
                          ? v1::ZmqTransport::PUSH
                          : v1::ZmqTransport::SOCKET_UNSPECIFIED;
  if (socket == v1::ZmqTransport::SOCKET_UNSPECIFIED) {
    throw UsageError("--socket is push or pub");
  }
  auto open = load_radio(o.radio);
  const auto unique = unique_id();
  if (open.radio_id().empty()) {
    open.set_radio_id("rx-" + unique);
  }
  open.set_lifetime(v1::SESSION);
  const auto channels = radio_channels(open, o.radio);
  if (!o.start_at.empty()) {
    open.set_rx_mode(v1::RadioOpen::MANUAL);
  }
  const bool manual = open.rx_mode() == v1::RadioOpen::MANUAL;
  const auto radio_id = open.radio_id();

  auto client = ctx.connect();
  auto session = client->session();
  v1::Request req;
  *req.mutable_radio_open() = open;
  const auto configured = call(*session, req, "radio open").configure();
  req.Clear();
  req.mutable_radio_info()->set_radio_id(radio_id);
  const auto info = call(*session, req, "radio info").radio_info();

  RecorderOptions ro;
  ro.output = o.output;
  ro.raw = o.raw;
  ro.format = wire_format;
  ro.channels = channels.size();
  if (const auto *st = channel_state(configured, channels[0])) {
    ro.rate = st->rate();
    ro.freq = st->freq();
    ro.have_freq = true;
  }
  ro.global.hw = info.driver() + " (" + info.hardware_key() + ")";
  ro.global.recorder = "sdrstream";
  ro.global.description = o.description;
  ro.global.author = o.author;

  // Host minus device time, so stream times convert to UTC.
  if (info.capabilities().hardware_time()) {
    req.Clear();
    req.mutable_get_time()->set_radio_id(radio_id);
    const auto t = call(*session, req, "time get").time();
    ro.time_offset_ns =
        (t.host_before_ns() + t.host_after_ns()) / 2 - t.device_time_ns();
  }

  std::optional<uint64_t> total;
  if (o.nsamples > 0) {
    total = o.nsamples;
  } else if (o.duration > 0) {
    if (ro.rate <= 0) {
      throw UsageError("--duration needs a sample rate for channel " +
                       std::to_string(channels[0]));
    }
    total = static_cast<uint64_t>(std::llround(o.duration * ro.rate));
  }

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
  sc->set_wire_format(wire_format);
  sc->set_lifetime(v1::SESSION);
  auto *z = sc->mutable_zmq();
  z->set_socket(socket);
  z->add_endpoints(bind_endpoint(o.data, ctx.server, unique));
  z->set_tags(o.tags);
  const auto created = call(*session, req, "stream create").stream_create();

  StreamReaderConfig rc;
  rc.endpoints = {connect_endpoint(created.endpoints(0), o.data, ctx.server)};
  rc.socket = socket == v1::ZmqTransport::PUB ? v1::ZmqTransport::SUB
                                              : v1::ZmqTransport::PULL;
  rc.tags = o.tags;
  rc.wire_format = wire_format;
  rc.layout = channels.size() > 1 ? v1::INTERLEAVED : v1::SEPARATE;
  rc.channels = channels.size();
  StreamReader reader(rc);

  Recorder recorder(ro, ctx.out);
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
      cmd->set_num_samples(*total);
    } else {
      cmd->set_mode(v1::StreamCommand::START_CONTINUOUS);
    }
    if (!o.start_at.empty()) {
      const bool device = info.capabilities().timed_streams();
      auto at = parse_timing(o.start_at, device ? "device" : "host");
      if (device && at.has_abs_ns()) {
        at.set_abs_ns(at.abs_ns() - ro.time_offset_ns);
      }
      *req.mutable_at() = at;
    }
    command = session->send(req);
  }

  Progress progress(ctx.err, !o.quiet, total);
  std::vector<std::vector<uint8_t>> bufs(channels.size());
  std::vector<void *> ptrs;
  for (auto &b : bufs) {
    b.resize(kChunkSamples * wire::sample_size(wire_format));
    ptrs.push_back(b.data());
  }
  const double patience = o.timeout + start_delay(o.start_at);
  auto last_data = std::chrono::steady_clock::now();
  int status = 0;
  for (;;) {
    if (stop_requested()) {
      break;
    }
    if (command && command->wait_for(std::chrono::seconds(0)) ==
                       std::future_status::ready) {
      const auto r = command->get();
      command.reset();
      if (r.has_error()) {
        ctx.err << "error: stream command: "
                << v1::Error::Code_Name(r.error().code()) << ": "
                << r.error().message() << "\n";
        status = 1;
        break;
      }
    }
    size_t want = kChunkSamples;
    if (total) {
      want = static_cast<size_t>(
          std::min<uint64_t>(want, *total - recorder.samples()));
    }
    const auto r = reader.recv(ptrs, want, kPoll);
    const auto now = std::chrono::steady_clock::now();
    if (r.error == "timeout" && r.tags.empty()) {
      if (session->closed()) {
        ctx.err << "error: " << ctx.server << ": session ended\n";
        status = 1;
        break;
      }
      if (std::chrono::duration<double>(now - last_data).count() > patience) {
        ctx.err << "error: no samples for " << patience << " s\n";
        status = 1;
        break;
      }
      continue;
    }
    last_data = now;
    if (!recorder.add(r, ptrs, r.error.empty() ? r.n : 0)) {
      break;
    }
    progress.update(recorder.samples(), recorder.errors(), recorder.dropped());
    if (total && (recorder.samples() >= *total || (manual && r.eob))) {
      break;
    }
  }
  recorder.finish();
  progress.finish(recorder.samples(), recorder.errors(), recorder.dropped());
  session->close(std::chrono::seconds(1));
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
  cmd->add_option("--timeout", o->timeout,
                  "Give up after this many seconds without samples")
      ->capture_default_str()
      ->check(CLI::PositiveNumber);
  cmd->add_option("--description", o->description, "SigMF description");
  cmd->add_option("--author", o->author, "SigMF author");
  cmd->add_flag("-q,--quiet", o->quiet, "No progress line");
  cmd->callback([&ctx, o] { ctx.action = [&ctx, o] { return rx(ctx, *o); }; });
}

} // namespace sdrstream::ctl
