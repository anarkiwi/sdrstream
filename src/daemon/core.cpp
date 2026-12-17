#include "sdrstreamd/core.hpp"

#include "sdrstream/common/time.hpp"
#include "sdrstream/wire/wire.hpp"
#include "sdrstreamd/rtltcp.hpp"
#include "sdrstreamd/rtltcp_stream.hpp"
#include "sdrstreamd/rx_path.hpp"
#include "sdrstreamd/rx_stream.hpp"
#include "sdrstreamd/tx_path.hpp"
#include "sdrstreamd/tx_stream.hpp"

#include <spdlog/fmt/ranges.h>
#include <spdlog/spdlog.h>

#include <algorithm>
#include <deque>
#include <future>
#include <optional>
#include <set>

#ifndef SDRSTREAM_VERSION
#define SDRSTREAM_VERSION "0.0.0"
#endif

namespace sdrstreamd {

namespace wire = sdrstream::wire;
using sdrstream::host_now_ns;

namespace {

// The stream's compression as applied; only receive streams compress.
v1::Compression stream_compression(const v1::StreamCreate &cmd) {
  const auto &c = cmd.zmq().compression();
  if (cmd.direction() == v1::TX && wire::compressed(c)) {
    throw CommandError(v1::Error::UNSUPPORTED,
                       "transmit streams take uncompressed samples");
  }
  try {
    return wire::resolve_compression(c);
  } catch (const std::invalid_argument &e) {
    throw CommandError(v1::Error::INVALID_ARGUMENT, e.what());
  }
}

} // namespace

struct Restore {
  std::weak_ptr<Radio> radio;
  v1::DriverAccess set;
};

struct SeqFrame {
  uint64_t id = 0;
  const SeqFrame *parent = nullptr;
  std::atomic<bool> cancelled{false};
  std::atomic<uint64_t> passes{0};
  std::mutex m;
  std::vector<Restore> restores;
};

struct SessionState {
  std::string id;
  std::string peer;

  std::mutex sink_m;
  EventSink sink;
  bool sink_closed = false;

  std::mutex m;
  std::condition_variable cv;
  std::deque<v1::Request> queue;
  bool closing = false;
  int outstanding = 0;
  std::set<std::string> radios_used;
  std::vector<SeqFrame *> sequences;
  std::vector<Restore> session_restores;
  std::atomic<bool> aborting{false};
  uint64_t bus_sub = 0;
  std::thread dispatcher;

  void emit(const v1::Event &ev) {
    std::lock_guard lock(sink_m);
    if (!sink_closed && sink) {
      sink(ev);
    }
  }
  void use_radio(const std::string &radio_id) {
    std::lock_guard lock(m);
    radios_used.insert(radio_id);
  }
  bool uses_radio(const std::string &radio_id) {
    std::lock_guard lock(m);
    return radios_used.count(radio_id) > 0;
  }
};

struct Core::Ctx {
  SessionPtr session;
  SeqFrame *frame = nullptr;

  bool cancelled() const {
    if (session->aborting) {
      return true;
    }
    for (const SeqFrame *f = frame; f; f = f->parent) {
      if (f->cancelled) {
        return true;
      }
    }
    return false;
  }
  std::vector<uint64_t> groups() const {
    std::vector<uint64_t> out;
    for (const SeqFrame *f = frame; f; f = f->parent) {
      out.insert(out.begin(), f->id);
    }
    return out;
  }
};

struct Core::RadioResult {
  bool ok = true;
  v1::Error error;
  v1::Barrier::Level reached = v1::Barrier::ISSUED;
  std::optional<int64_t> device_time_ns;
};

namespace {

v1::Reply error_reply(uint64_t id, v1::Error::Code code,
                      const std::string &message) {
  v1::Reply r;
  r.set_request_id(id);
  r.mutable_error()->set_code(code);
  r.mutable_error()->set_message(message);
  return r;
}

v1::Reply ok_reply(uint64_t id) {
  v1::Reply r;
  r.set_request_id(id);
  r.mutable_ok();
  return r;
}

const std::string &radio_id_of(const v1::Request &req) {
  static const std::string none;
  switch (req.cmd_case()) {
  case v1::Request::kRadioOpen:
    return req.radio_open().radio_id();
  case v1::Request::kRadioConfigure:
    return req.radio_configure().radio_id();
  case v1::Request::kRadioClose:
    return req.radio_close().radio_id();
  case v1::Request::kRadioInfo:
    return req.radio_info().radio_id();
  case v1::Request::kTune:
    return req.tune().radio_id();
  case v1::Request::kStreamCommand:
    return req.stream_command().radio_id();
  case v1::Request::kSetChannels:
    return req.set_channels().radio_id();
  case v1::Request::kGetTime:
    return req.get_time().radio_id();
  case v1::Request::kSetTime:
    return req.set_time().radio_id();
  case v1::Request::kDriverAccess:
    return req.driver_access().radio_id();
  case v1::Request::kBarrier:
    return req.barrier().radio_id();
  case v1::Request::kStreamCreate:
    return req.stream_create().radio_id();
  default:
    return none;
  }
}

std::string summary_of(const v1::Request &req) {
  const auto *f = req.GetDescriptor()->FindFieldByNumber(req.cmd_case());
  std::string s = f ? std::string(f->name()) : "none";
  const auto &radio = radio_id_of(req);
  if (!radio.empty()) {
    s += " radio=" + radio;
  }
  return s;
}

// Whether the device can apply this command at a device time itself.
bool device_timeable(const v1::Request &req, const v1::Capabilities &caps) {
  switch (req.cmd_case()) {
  case v1::Request::kStreamCommand:
    return caps.timed_streams();
  case v1::Request::kRadioConfigure:
  case v1::Request::kTune:
    return caps.timed_commands();
  case v1::Request::kDriverAccess:
    return caps.timed_commands() &&
           req.driver_access().op() == v1::DriverAccess::SET;
  default:
    return false;
  }
}

v1::Barrier::Level min_level(v1::Barrier::Level a, v1::Barrier::Level b) {
  return static_cast<int>(a) < static_cast<int>(b) ? a : b;
}

} // namespace

Core::Core(CoreOptions options) : options_(std::move(options)) {
  scheduler_.set_on_change([this] { radios_.poke_all(); });
  if (options_.status_interval.count() > 0) {
    status_thread_ = std::thread([this] { status_loop(); });
  }
}

Core::~Core() { shutdown(); }

void Core::set_listen(std::vector<std::string> listen) {
  std::lock_guard lock(m_);
  listen_ = std::move(listen);
}

const std::string &Core::session_id(const SessionPtr &session) {
  return session->id;
}

SessionPtr Core::open_session(const std::string &peer, EventSink sink) {
  auto s = std::make_shared<SessionState>();
  s->id = "s" + std::to_string(next_session_++);
  s->peer = peer;
  s->sink = std::move(sink);
  {
    std::lock_guard lock(m_);
    sessions_[s->id] = s;
  }
  std::weak_ptr<SessionState> weak = s;
  const auto id = s->id;
  s->bus_sub = bus_.subscribe(
      [weak, id](const v1::Notice &n, const std::string &origin) {
        if (!origin.empty()) {
          return origin == id;
        }
        auto s = weak.lock();
        return s && (n.radio_id().empty() || s->uses_radio(n.radio_id()));
      },
      [weak](const v1::Notice &n) {
        if (auto s = weak.lock()) {
          v1::Event ev;
          *ev.mutable_notice() = n;
          s->emit(ev);
        }
      });
  v1::Event ev;
  ev.mutable_notice()->set_host_time_ns(host_now_ns());
  *ev.mutable_notice()->mutable_vendor() = options_.vendor;
  s->emit(ev);
  s->dispatcher = std::thread([this, s] { dispatcher_loop(s); });
  spdlog::info("session {} opened from {}", s->id, peer);
  return s;
}

void Core::submit(const SessionPtr &s, v1::Request req) {
  {
    std::lock_guard lock(s->m);
    ++s->outstanding;
  }
  const auto cmd = req.cmd_case();
  if (cmd == v1::Request::kCancel || cmd == v1::Request::kListPending) {
    auto r = cmd == v1::Request::kCancel ? cancel(s, req) : list_pending(req);
    if (req.has_at()) {
      r = error_reply(req.id(), v1::Error::INVALID_ARGUMENT,
                      "this command cannot be timed");
    }
    v1::Event ev;
    *ev.mutable_reply() = std::move(r);
    s->emit(ev);
    std::lock_guard lock(s->m);
    --s->outstanding;
    s->cv.notify_all();
    return;
  }
  std::lock_guard lock(s->m);
  s->queue.push_back(std::move(req));
  s->cv.notify_all();
}

void Core::dispatcher_loop(const SessionPtr &s) {
  for (;;) {
    v1::Request req;
    {
      std::unique_lock lock(s->m);
      s->cv.wait(lock, [&] { return s->closing || !s->queue.empty(); });
      if (s->queue.empty()) {
        return;
      }
      req = std::move(s->queue.front());
      s->queue.pop_front();
    }
    auto done = [s](v1::Reply r) {
      v1::Event ev;
      *ev.mutable_reply() = std::move(r);
      s->emit(ev);
      std::lock_guard lock(s->m);
      --s->outstanding;
      s->cv.notify_all();
    };
    if (s->aborting) {
      done(error_reply(req.id(), v1::Error::CANCELLED, "session ended"));
      continue;
    }
    dispatch(Ctx{s, nullptr}, req, done);
  }
}

bool Core::wait_idle(const SessionPtr &s, std::chrono::milliseconds timeout) {
  std::unique_lock lock(s->m);
  return s->cv.wait_for(lock, timeout, [&] { return s->outstanding == 0; });
}

void Core::end_session(const SessionPtr &s) {
  {
    std::lock_guard lock(s->m);
    if (s->closing) {
      return;
    }
    s->closing = true;
    s->aborting = true;
    s->cv.notify_all();
  }
  scheduler_.cancel_if(
      [&](const Scheduler::Entry &e) { return e.session == s->id; },
      "session ended");
  if (s->dispatcher.joinable()) {
    s->dispatcher.join();
  }
  std::vector<Restore> restores;
  {
    std::lock_guard lock(s->m);
    std::swap(restores, s->session_restores);
  }
  run_restores(std::move(restores));
  std::vector<std::pair<std::string, std::string>> owned;
  {
    std::lock_guard lock(m_);
    for (const auto &[id, e] : streams_) {
      if (e.session == s->id && e.lifetime == v1::SESSION) {
        owned.emplace_back(id, e.radio_id);
      }
    }
  }
  for (const auto &[id, radio_id] : owned) {
    auto radio = radios_.get(radio_id);
    if (radio) {
      spdlog::info("session {} ended: deleting stream {}", s->id, id);
      run_on(radio, [this, radio, id = id] { stream_delete(radio, id); });
    }
  }
  for (const auto &radio : radios_.all()) {
    if (radio->owner_session == s->id && radio->lifetime() == v1::SESSION) {
      spdlog::info("session {} ended: closing radio {}", s->id, radio->id);
      run_on(radio, [this, radio] { close_radio(radio); });
    }
  }
  bus_.unsubscribe(s->bus_sub);
  {
    std::lock_guard lock(s->sink_m);
    s->sink_closed = true;
  }
  {
    std::lock_guard lock(m_);
    sessions_.erase(s->id);
  }
  spdlog::info("session {} closed", s->id);
}

void Core::dispatch(const Ctx &ctx, const v1::Request &req, Done done) {
  const auto seq = next_seq_++;
  if (ctx.cancelled()) {
    done(error_reply(req.id(), v1::Error::CANCELLED, "cancelled"));
    return;
  }
  const auto cmd = req.cmd_case();
  switch (cmd) {
  case v1::Request::CMD_NOT_SET:
    done(error_reply(req.id(), v1::Error::INVALID_ARGUMENT,
                     "request has no command"));
    return;
  default:
    break;
  }
  const bool untimed =
      cmd == v1::Request::kRadioOpen || cmd == v1::Request::kBarrier ||
      cmd == v1::Request::kSequence || cmd == v1::Request::kCancel ||
      cmd == v1::Request::kListPending;
  if (untimed && req.has_at()) {
    done(error_reply(req.id(), v1::Error::INVALID_ARGUMENT,
                     summary_of(req) + " cannot be timed"));
    return;
  }
  switch (cmd) {
  case v1::Request::kRadioOpen:
    dispatch_open(ctx, req, std::move(done));
    return;
  case v1::Request::kBarrier:
    barrier(ctx, req, seq, std::move(done));
    return;
  case v1::Request::kSequence:
    sequence(ctx, req, std::move(done));
    return;
  case v1::Request::kCancel:
    done(cancel(ctx.session, req));
    return;
  case v1::Request::kListPending:
    done(list_pending(req));
    return;
  default:
    dispatch_radio(ctx, req, seq, std::move(done));
  }
}

v1::Reply Core::dispatch_sync(const Ctx &ctx, const v1::Request &req) {
  std::promise<v1::Reply> p;
  auto f = p.get_future();
  dispatch(ctx, req, [&p](v1::Reply r) { p.set_value(std::move(r)); });
  return f.get();
}

void Core::dispatch_open(const Ctx &ctx, const v1::Request &req, Done done) {
  std::shared_ptr<Radio> radio;
  try {
    radio = radios_.create(req.radio_open(), ctx.session->id);
  } catch (const CommandError &e) {
    done(error_reply(req.id(), e.code(), e.what()));
    return;
  }
  ctx.session->use_radio(radio->id);
  radio->exec.post([this, radio, req, done] {
    v1::Reply r;
    r.set_request_id(req.id());
    auto *ex = r.mutable_execution();
    ex->set_mode(v1::Execution::IMMEDIATE);
    ex->set_host_before_ns(host_now_ns());
    try {
      radio->device = options_.backends.open(req.radio_open());
      radio->caps = radio->device->capabilities();
      const auto &o = req.radio_open();
      v1::RadioConfigure cfg;
      cfg.set_radio_id(o.radio_id());
      *cfg.mutable_channels() = o.channels();
      *cfg.mutable_settings() = o.settings();
      if (!o.clock_source().empty()) {
        cfg.set_clock_source(o.clock_source());
      }
      if (!o.time_source().empty()) {
        cfg.set_time_source(o.time_source());
      }
      cfg.set_format(o.format());
      auto reply = radio->device->configure(cfg, std::nullopt);
      radio->set_state(reply);
      *r.mutable_configure() = std::move(reply);
      if (auto *rx = radio->device->rx_path()) {
        rx->set_notice([this, id = radio->id](v1::Notice n) {
          n.set_radio_id(id);
          bus_.publish(std::move(n));
        });
        rx->set_lost([this, weak = std::weak_ptr<Radio>(radio)](
                         const std::string &reason) {
          auto lost = weak.lock();
          if (!lost) {
            return;
          }
          lost->exec.post([this, weak, reason] {
            if (auto r = weak.lock()) {
              radio_lost(r, reason);
            }
          });
        });
        v1::SetChannelsReply sc;
        for (const auto ch : rx->streamer().channels) {
          sc.add_channels(ch);
        }
        radio->set_channels(v1::RX, sc);
      }
      if (auto *tx = radio->device->tx_path()) {
        tx->set_notice([this, id = radio->id](v1::Notice n) {
          n.set_radio_id(id);
          bus_.publish(std::move(n));
        });
        tx->set_lost([this, weak = std::weak_ptr<Radio>(radio)](
                         const std::string &reason) {
          auto lost = weak.lock();
          if (!lost) {
            return;
          }
          lost->exec.post([this, weak, reason] {
            if (auto r = weak.lock()) {
              radio_lost(r, reason);
            }
          });
        });
      }
      if (req.tags_size() > 0) {
        radio->device->emit_tags({req.tags().begin(), req.tags().end()},
                                 std::nullopt);
      }
      spdlog::info("radio {} opened ({} {})", radio->id,
                   v1::Backend_Name(effective_backend(o.backend())),
                   o.driver_args());
    } catch (const std::exception &e) {
      const auto *ce = dynamic_cast<const CommandError *>(&e);
      r.mutable_error()->set_code(ce ? ce->code() : v1::Error::DRIVER_ERROR);
      r.mutable_error()->set_message(e.what());
      spdlog::warn("radio {} failed to open: {}", radio->id, e.what());
      if (radio->device) {
        try {
          radio->device->close();
        } catch (const std::exception &) {
        }
        radio->device.reset();
      }
      radios_.remove(radio);
    }
    ex->set_host_after_ns(host_now_ns());
    done(std::move(r));
  });
}

std::string Core::radio_for(const v1::Request &req) const {
  std::string stream;
  switch (req.cmd_case()) {
  case v1::Request::kStreamStart:
    stream = req.stream_start().stream_id();
    break;
  case v1::Request::kStreamStop:
    stream = req.stream_stop().stream_id();
    break;
  case v1::Request::kStreamDelete:
    stream = req.stream_delete().stream_id();
    break;
  default:
    return radio_id_of(req);
  }
  std::lock_guard lock(m_);
  const auto it = streams_.find(stream);
  if (it != streams_.end()) {
    return it->second.radio_id;
  }
  const auto creating = creating_.find(stream);
  if (creating != creating_.end()) {
    return creating->second.first;
  }
  throw CommandError(v1::Error::NOT_FOUND, "stream '" + stream + "' not found");
}

void Core::dispatch_radio(const Ctx &ctx, const v1::Request &req, uint64_t seq,
                          Done done) {
  std::string id;
  try {
    id = radio_for(req);
  } catch (const CommandError &e) {
    done(error_reply(req.id(), e.code(), e.what()));
    return;
  }
  auto radio = radios_.get(id);
  if (!radio) {
    done(error_reply(req.id(), v1::Error::NOT_FOUND,
                     "radio '" + id + "' is not open"));
    return;
  }
  ctx.session->use_radio(id);
  const bool creating = req.cmd_case() == v1::Request::kStreamCreate;
  if (creating) {
    std::lock_guard lock(m_);
    auto &entry = creating_[req.stream_create().stream_id()];
    entry.first = id;
    ++entry.second;
  }
  const auto created = [this, req, creating] {
    if (!creating) {
      return;
    }
    std::lock_guard lock(m_);
    const auto it = creating_.find(req.stream_create().stream_id());
    if (it != creating_.end() && --it->second.second == 0) {
      creating_.erase(it);
    }
  };
  auto task = [this, ctx, req, seq, radio, done, created] {
    run_turn(ctx, req, seq, radio, done);
    created();
  };
  if (!radio->exec.post(std::move(task))) {
    created();
    done(error_reply(req.id(), v1::Error::NOT_FOUND,
                     "radio '" + id + "' is closed"));
  }
}

void Core::run_turn(const Ctx &ctx, const v1::Request &req, uint64_t seq,
                    const std::shared_ptr<Radio> &radio, const Done &done) {
  if (!radio->device) {
    done(error_reply(req.id(), v1::Error::NOT_FOUND,
                     "radio '" + radio->id + "' is not open"));
    return;
  }
  if (!req.has_at()) {
    done(execute(ctx, req, radio, v1::Execution::IMMEDIATE, std::nullopt));
    return;
  }
  try {
    const auto &at = req.at();
    if (at.when_case() == v1::Timing::WHEN_NOT_SET) {
      throw CommandError(v1::Error::INVALID_ARGUMENT,
                         "timing needs abs_ns, rel_ns or next_pps");
    }
    if (at.clock() == v1::Timing::HOST) {
      if (at.has_next_pps()) {
        throw CommandError(v1::Error::INVALID_ARGUMENT,
                           "next_pps needs the DEVICE clock");
      }
      const auto deadline =
          at.has_abs_ns() ? at.abs_ns() : host_now_ns() + at.rel_ns();
      schedule(ctx, req, seq, radio, deadline, done);
      return;
    }
    if (at.clock() != v1::Timing::DEVICE) {
      throw CommandError(v1::Error::INVALID_ARGUMENT,
                         "timing clock must be HOST or DEVICE");
    }
    const auto &caps = radio->caps;
    const bool timed = device_timeable(req, caps);
    if (at.has_next_pps()) {
      if (!timed || !caps.pps()) {
        throw CommandError(v1::Error::UNSUPPORTED,
                           "radio '" + radio->id + "' cannot run " +
                               summary_of(req) + " at the next PPS");
      }
      done(execute(ctx, req, radio, v1::Execution::DEVICE_TIMED,
                   DeviceTime{0, true}));
      return;
    }
    if (!caps.hardware_time()) {
      throw CommandError(v1::Error::UNSUPPORTED,
                         "radio '" + radio->id + "' has no device clock");
    }
    if (timed) {
      const auto target =
          at.has_abs_ns()
              ? at.abs_ns()
              : radio->device->get_time("").device_time_ns() + at.rel_ns();
      done(execute(ctx, req, radio, v1::Execution::DEVICE_TIMED,
                   DeviceTime{target, false}));
      return;
    }
    const auto t = radio->device->get_time("");
    const auto host_mid =
        t.host_before_ns() + (t.host_after_ns() - t.host_before_ns()) / 2;
    const auto target =
        at.has_abs_ns() ? at.abs_ns() : t.device_time_ns() + at.rel_ns();
    schedule(ctx, req, seq, radio, host_mid + (target - t.device_time_ns()),
             done);
  } catch (const CommandError &e) {
    done(error_reply(req.id(), e.code(), e.what()));
  } catch (const std::exception &e) {
    done(error_reply(req.id(), v1::Error::DRIVER_ERROR, e.what()));
  }
}

void Core::schedule(const Ctx &ctx, const v1::Request &req, uint64_t seq,
                    const std::shared_ptr<Radio> &radio, int64_t deadline_ns,
                    const Done &done) {
  Scheduler::Entry e;
  e.request_id = req.id();
  e.groups = ctx.groups();
  e.session = ctx.session->id;
  e.radio_id = radio->id;
  e.seq = seq;
  e.at = req.at();
  e.summary = summary_of(req);
  e.deadline_ns = deadline_ns;
  e.fire = [this, ctx, req, radio, done](uint64_t token) {
    const bool posted =
        radio->exec.post_priority([this, ctx, req, radio, done, token] {
          v1::Reply r;
          if (radio->device) {
            r = execute(ctx, req, radio, v1::Execution::HOST_SCHEDULED,
                        std::nullopt);
          } else {
            r = error_reply(req.id(), v1::Error::NOT_FOUND,
                            "radio '" + radio->id + "' is closed");
          }
          v1::Notice n;
          n.set_radio_id(radio->id);
          n.mutable_timed_executed()->set_request_id(req.id());
          *n.mutable_timed_executed()->mutable_execution() = r.execution();
          bus_.publish(std::move(n), ctx.session->id);
          done(std::move(r));
          scheduler_.complete(token);
        });
    if (!posted) {
      done(error_reply(req.id(), v1::Error::NOT_FOUND,
                       "radio '" + radio->id + "' is closed"));
      scheduler_.complete(token);
    }
  };
  e.cancel = [done, id = req.id()](const std::string &reason) {
    done(error_reply(id, v1::Error::CANCELLED, reason));
  };
  scheduler_.add(std::move(e));
  if (ctx.cancelled()) {
    scheduler_.cancel_if(
        [seq](const Scheduler::Entry &x) { return x.seq == seq; }, "cancelled");
  }
}

v1::Reply Core::execute(const Ctx &ctx, const v1::Request &req,
                        const std::shared_ptr<Radio> &radio,
                        v1::Execution::Mode mode, const At &at) {
  v1::Reply r;
  r.set_request_id(req.id());
  auto *ex = r.mutable_execution();
  ex->set_mode(mode);
  auto &dev = *radio->device;
  ex->set_host_before_ns(host_now_ns());
  try {
    switch (req.cmd_case()) {
    case v1::Request::kRadioConfigure: {
      auto reply = dev.configure(req.radio_configure(), at);
      radio->set_state(reply);
      *r.mutable_configure() = std::move(reply);
      break;
    }
    case v1::Request::kRadioClose:
      close_radio(radio);
      r.mutable_ok();
      break;
    case v1::Request::kRadioInfo: {
      auto info = dev.info();
      info.set_radio_id(radio->id);
      info.set_backend(effective_backend(radio->config.backend()));
      *r.mutable_radio_info() = std::move(info);
      break;
    }
    case v1::Request::kTune:
      *r.mutable_tune() = dev.tune(req.tune(), at);
      break;
    case v1::Request::kStreamCommand:
      dev.stream_command(req.stream_command(), at);
      r.mutable_ok();
      break;
    case v1::Request::kSetChannels:
      *r.mutable_set_channels() = reopen(radio, req.set_channels());
      break;
    case v1::Request::kStreamCreate:
      *r.mutable_stream_create() =
          stream_create(ctx, radio, req.stream_create());
      break;
    case v1::Request::kStreamStart:
      stream_start(radio, req.stream_start().stream_id());
      r.mutable_ok();
      break;
    case v1::Request::kStreamStop:
      stream_stop(radio, req.stream_stop().stream_id());
      r.mutable_ok();
      break;
    case v1::Request::kStreamDelete:
      stream_delete(radio, req.stream_delete().stream_id());
      r.mutable_ok();
      break;
    case v1::Request::kGetTime:
      *r.mutable_time() = dev.get_time(req.get_time().what());
      break;
    case v1::Request::kSetTime:
      dev.set_time(req.set_time());
      r.mutable_ok();
      break;
    case v1::Request::kDriverAccess:
      *r.mutable_driver_access() =
          driver_access(ctx, radio, req.driver_access(), at);
      break;
    default:
      throw CommandError(v1::Error::INTERNAL,
                         "not a radio command: " + summary_of(req));
    }
    if (req.tags_size() > 0 && radio->device) {
      radio->device->emit_tags({req.tags().begin(), req.tags().end()}, at);
    }
  } catch (const CommandError &e) {
    r.mutable_error()->set_code(e.code());
    r.mutable_error()->set_message(e.what());
  } catch (const std::exception &e) {
    r.mutable_error()->set_code(v1::Error::DRIVER_ERROR);
    r.mutable_error()->set_message(e.what());
  }
  ex->set_host_after_ns(host_now_ns());
  if (at && !at->next_pps) {
    ex->set_device_time_ns(at->ns);
  }
  return r;
}

v1::DriverAccessReply Core::driver_access(const Ctx &ctx,
                                          const std::shared_ptr<Radio> &radio,
                                          const v1::DriverAccess &cmd,
                                          const At &at) {
  const auto restore = cmd.restore();
  const bool restoring = restore == v1::DriverAccess::SEQUENCE_END ||
                         restore == v1::DriverAccess::SESSION_END;
  if (!restoring) {
    return radio->device->driver_access(cmd, at);
  }
  if (cmd.op() != v1::DriverAccess::SET) {
    throw CommandError(v1::Error::INVALID_ARGUMENT, "restore needs op SET");
  }
  if (restore == v1::DriverAccess::SEQUENCE_END && !ctx.frame) {
    throw CommandError(v1::Error::INVALID_ARGUMENT,
                       "restore SEQUENCE_END outside a sequence");
  }
  auto get = cmd;
  get.set_op(v1::DriverAccess::GET);
  get.clear_value();
  get.set_restore(v1::DriverAccess::NONE);
  const auto old = radio->device->driver_access(get, std::nullopt);
  auto reply = radio->device->driver_access(cmd, at);
  Restore back{radio, cmd};
  back.set.set_restore(v1::DriverAccess::NONE);
  *back.set.mutable_value() = old.value();
  if (restore == v1::DriverAccess::SEQUENCE_END) {
    std::lock_guard lock(ctx.frame->m);
    ctx.frame->restores.push_back(std::move(back));
  } else {
    std::lock_guard lock(ctx.session->m);
    ctx.session->session_restores.push_back(std::move(back));
  }
  return reply;
}

void Core::radio_lost(const std::shared_ptr<Radio> &radio,
                      const std::string &reason) {
  if (radios_.get(radio->id) != radio) {
    return;
  }
  spdlog::warn("radio {} lost: {}", radio->id, reason);
  v1::Notice n;
  n.set_host_time_ns(host_now_ns());
  n.set_radio_id(radio->id);
  n.mutable_radio_lost()->set_reason(reason);
  bus_.publish(std::move(n));
  close_radio(radio);
}

void Core::close_radio(const std::shared_ptr<Radio> &radio) {
  scheduler_.cancel_if(
      [&](const Scheduler::Entry &e) { return e.radio_id == radio->id; },
      "radio closed");
  std::vector<std::string> ids;
  {
    std::lock_guard lock(m_);
    for (const auto &[id, e] : streams_) {
      if (e.radio_id == radio->id) {
        ids.push_back(id);
      }
    }
  }
  for (const auto &id : ids) {
    try {
      stream_delete(radio, id);
    } catch (const std::exception &e) {
      spdlog::warn("radio {}: deleting stream {}: {}", radio->id, id, e.what());
    }
  }
  if (radio->device) {
    try {
      radio->device->close();
    } catch (const std::exception &e) {
      spdlog::warn("radio {}: close failed: {}", radio->id, e.what());
    }
    radio->device.reset();
  }
  radios_.remove(radio);
  spdlog::info("radio {} closed", radio->id);
}

bool Core::run_on(const std::shared_ptr<Radio> &radio,
                  std::function<void()> fn) {
  std::promise<void> p;
  auto f = p.get_future();
  if (!radio->exec.post([&p, &fn] {
        try {
          fn();
        } catch (const std::exception &e) {
          spdlog::warn("{}", e.what());
        }
        p.set_value();
      })) {
    return false;
  }
  f.wait();
  return true;
}

v1::SetChannelsReply Core::reopen(const std::shared_ptr<Radio> &radio,
                                  const v1::SetChannels &cmd) {
  if (cmd.direction() == v1::TX) {
    const std::vector<uint32_t> want(cmd.channels().begin(),
                                     cmd.channels().end());
    std::lock_guard lock(m_);
    for (const auto &[id, e] : streams_) {
      if (e.radio_id == radio->id && e.direction == v1::TX &&
          e.state == v1::StreamStateChange::STARTED &&
          e.stream->channels() != want) {
        throw CommandError(v1::Error::FAILED_PRECONDITION,
                           "transmit stream '" + id + "' is started");
      }
    }
  } else {
    std::set<uint32_t> keep(cmd.channels().begin(), cmd.channels().end());
    std::lock_guard lock(m_);
    for (const auto &[id, e] : streams_) {
      if (e.radio_id != radio->id || e.direction == v1::TX) {
        continue;
      }
      for (const auto ch : e.stream->channels()) {
        if (!keep.count(ch)) {
          throw CommandError(v1::Error::FAILED_PRECONDITION,
                             "stream '" + id + "' uses channel " +
                                 std::to_string(ch));
        }
      }
    }
  }
  auto reply = radio->device->set_channels(cmd);
  radio->set_channels(cmd.direction(), reply);
  v1::Notice n;
  n.set_host_time_ns(host_now_ns());
  n.set_radio_id(radio->id);
  auto *sr = n.mutable_streamer_reopened();
  sr->set_direction(cmd.direction());
  *sr->mutable_channels() = reply.channels();
  *sr->mutable_side_effects() = reply.side_effects();
  bus_.publish(std::move(n));
  return reply;
}

void Core::stream_notice(const std::string &radio_id,
                         const std::string &stream_id,
                         v1::StreamStateChange::State state) {
  v1::Notice n;
  n.set_host_time_ns(host_now_ns());
  n.set_radio_id(radio_id);
  n.set_stream_id(stream_id);
  n.mutable_stream_state()->set_state(state);
  bus_.publish(std::move(n));
}

v1::StreamCreateReply Core::stream_create(const Ctx &ctx,
                                          const std::shared_ptr<Radio> &radio,
                                          const v1::StreamCreate &cmd) {
  const auto &id = cmd.stream_id();
  if (id.empty()) {
    throw CommandError(v1::Error::INVALID_ARGUMENT, "stream_id is required");
  }
  {
    std::lock_guard lock(m_);
    if (streams_.count(id)) {
      throw CommandError(v1::Error::ALREADY_EXISTS,
                         "stream '" + id + "' already exists");
    }
  }
  if (cmd.direction() == v1::TX) {
    return stream_create_tx(ctx, radio, cmd);
  }
  const auto compression = stream_compression(cmd);
  const bool rtl = cmd.transport_case() == v1::StreamCreate::kRtltcp;
  if (rtl) {
    if (cmd.channels_size() > 1) {
      throw CommandError(v1::Error::INVALID_ARGUMENT,
                         "rtl_tcp streams carry one channel");
    }
    if (cmd.wire_format() != v1::FORMAT_UNSPECIFIED &&
        cmd.wire_format() != v1::CU8) {
      throw CommandError(v1::Error::INVALID_ARGUMENT,
                         "rtl_tcp streams are always CU8");
    }
  }
  auto *rx = radio->device->rx_path();
  if (!rx) {
    throw CommandError(v1::Error::UNSUPPORTED,
                       "radio '" + radio->id + "' has no receive data path");
  }
  auto streamer = rx->streamer();
  std::vector<uint32_t> chans(cmd.channels().begin(), cmd.channels().end());
  if (chans.empty()) {
    chans = streamer.channels.empty() ? std::vector<uint32_t>{0}
                                      : streamer.channels;
    if (rtl) {
      chans.resize(1);
    }
  }
  std::set<uint32_t> all(streamer.channels.begin(), streamer.channels.end());
  if (std::set<uint32_t>(chans.begin(), chans.end()).size() != chans.size()) {
    throw CommandError(v1::Error::INVALID_ARGUMENT, "stream channels repeat");
  }
  if (cmd.zmq().has_squelch()) {
    check_squelch(cmd.zmq().squelch(), chans);
  }
  bool missing = false;
  for (const auto ch : chans) {
    missing |= all.insert(ch).second;
  }
  if (missing) {
    if (radio->config.rx_mode() == v1::RadioOpen::MANUAL) {
      throw CommandError(v1::Error::FAILED_PRECONDITION,
                         "stream channels are not all in the radio's receive "
                         "streamer; SetChannels first");
    }
    v1::SetChannels sc;
    sc.set_radio_id(radio->id);
    sc.set_direction(v1::RX);
    for (const auto ch : all) {
      sc.add_channels(ch);
    }
    reopen(radio, sc);
    streamer = rx->streamer();
  }
  std::shared_ptr<DataStream> stream;
  std::shared_ptr<RxSink> sink;
  std::optional<v1::Squelch> squelch;
  if (rtl) {
    auto s = make_rtltcp(radio, cmd, chans.front());
    stream = s;
    sink = s;
  } else {
    // The squelch's reference channel: its trigger channel, else the first.
    const auto &sq = cmd.zmq().squelch();
    const uint32_t ref =
        sq.has_trigger_channel() ? sq.trigger_channel() : chans.front();
    double rate = 0;
    for (size_t i = 0; i < streamer.channels.size(); ++i) {
      if (streamer.channels[i] == ref && i < streamer.rate.size()) {
        rate = streamer.rate[i];
      }
    }
    auto s = std::make_shared<RxStream>(
        cmd, chans, streamer.format, rx->offset(), options_.ipc_access, rate);
    squelch = s->squelch();
    stream = s;
    sink = s;
  }
  {
    std::lock_guard lock(m_);
    if (streams_.count(id)) {
      throw CommandError(v1::Error::ALREADY_EXISTS,
                         "stream '" + id + "' already exists");
    }
    StreamEntry e;
    e.stream = stream;
    e.radio_id = radio->id;
    e.session = ctx.session->id;
    e.lifetime =
        cmd.lifetime() == v1::PERSISTENT ? v1::PERSISTENT : v1::SESSION;
    e.direction = v1::RX;
    e.rtltcp = rtl;
    streams_[id] = std::move(e);
  }
  rx->attach(sink);
  stream_notice(radio->id, id, v1::StreamStateChange::CREATED);
  spdlog::info("radio {}: stream {} created: {}", radio->id, id,
               fmt::join(stream->endpoints(), " "));
  v1::StreamCreateReply reply;
  for (const auto &ep : stream->endpoints()) {
    reply.add_endpoints(ep);
  }
  reply.set_max_packet_samples(static_cast<uint32_t>(streamer.mtu));
  reply.set_item_size(stream->item_size());
  if (!rtl) {
    *reply.mutable_compression() = compression;
  }
  if (squelch) {
    *reply.mutable_squelch() = *squelch;
  }
  return reply;
}

std::vector<uint32_t> Core::tx_channels_for(const std::shared_ptr<Radio> &radio,
                                            const v1::StreamCreate &cmd) {
  std::vector<uint32_t> chans(cmd.channels().begin(), cmd.channels().end());
  if (chans.empty()) {
    if (auto *tx = radio->device->tx_path(); tx && tx->is_open()) {
      chans = tx->streamer().channels;
    }
  }
  if (chans.empty()) {
    for (const auto &c : radio->config.channels()) {
      if (c.direction() == v1::TX &&
          std::find(chans.begin(), chans.end(), c.channel()) == chans.end()) {
        chans.push_back(c.channel());
      }
    }
  }
  if (chans.empty()) {
    chans.push_back(0);
  }
  if (std::set<uint32_t>(chans.begin(), chans.end()).size() != chans.size()) {
    throw CommandError(v1::Error::INVALID_ARGUMENT, "stream channels repeat");
  }
  return chans;
}

void Core::ensure_tx_streamer(const std::shared_ptr<Radio> &radio,
                              const std::vector<uint32_t> &chans) {
  auto *tx = radio->device->tx_path();
  if (tx->is_open() && tx->streamer().channels == chans) {
    return;
  }
  v1::SetChannels sc;
  sc.set_radio_id(radio->id);
  sc.set_direction(v1::TX);
  for (const auto ch : chans) {
    sc.add_channels(ch);
  }
  reopen(radio, sc);
}

v1::StreamCreateReply
Core::stream_create_tx(const Ctx &ctx, const std::shared_ptr<Radio> &radio,
                       const v1::StreamCreate &cmd) {
  const auto &id = cmd.stream_id();
  if (cmd.transport_case() == v1::StreamCreate::kRtltcp) {
    throw CommandError(v1::Error::INVALID_ARGUMENT,
                       "transmit streams take samples over ZeroMQ");
  }
  const auto compression = stream_compression(cmd);
  if (cmd.zmq().has_squelch()) {
    throw CommandError(v1::Error::UNSUPPORTED,
                       "transmit streams take no squelch");
  }
  auto *tx = radio->device->tx_path();
  if (!tx) {
    throw CommandError(v1::Error::UNSUPPORTED,
                       "radio '" + radio->id + "' has no transmit data path");
  }
  const auto chans = tx_channels_for(radio, cmd);
  {
    std::lock_guard lock(m_);
    for (const auto &[other, e] : streams_) {
      if (e.radio_id == radio->id && e.direction == v1::TX &&
          e.state == v1::StreamStateChange::STARTED &&
          e.stream->channels() != chans) {
        throw CommandError(v1::Error::FAILED_PRECONDITION,
                           "transmit stream '" + other +
                               "' is started on other channels");
      }
    }
  }
  ensure_tx_streamer(radio, chans);
  const auto streamer = tx->streamer();
  auto stream = std::make_shared<TxStream>(cmd, chans, streamer.format, tx,
                                           options_.ipc_access);
  {
    std::lock_guard lock(m_);
    if (streams_.count(id)) {
      throw CommandError(v1::Error::ALREADY_EXISTS,
                         "stream '" + id + "' already exists");
    }
    StreamEntry e;
    e.stream = stream;
    e.radio_id = radio->id;
    e.session = ctx.session->id;
    e.lifetime =
        cmd.lifetime() == v1::PERSISTENT ? v1::PERSISTENT : v1::SESSION;
    e.direction = v1::TX;
    streams_[id] = std::move(e);
  }
  stream_notice(radio->id, id, v1::StreamStateChange::CREATED);
  spdlog::info("radio {}: transmit stream {} created: {}", radio->id, id,
               fmt::join(stream->endpoints(), " "));
  v1::StreamCreateReply reply;
  for (const auto &ep : stream->endpoints()) {
    reply.add_endpoints(ep);
  }
  reply.set_max_packet_samples(static_cast<uint32_t>(streamer.mtu));
  reply.set_item_size(stream->item_size());
  *reply.mutable_compression() = compression;
  return reply;
}

std::shared_ptr<RtlTcpStream>
Core::make_rtltcp(const std::shared_ptr<Radio> &radio,
                  const v1::StreamCreate &cmd, uint32_t channel) {
  const auto &t = cmd.rtltcp();
  uint32_t tuner = t.tuner_type();
  if (tuner == 0) {
    const auto info = radio->device->info();
    tuner = rtltcp::tuner_type(info.driver(), info.hardware_key());
  }
  RtlTcpStream::Hooks hooks;
  const auto radio_id = radio->id;
  const auto stream_id = cmd.stream_id();
  hooks.client = [this, radio_id, stream_id](const std::string &peer,
                                             bool connected) {
    rtltcp_notice(radio_id, stream_id, peer, connected, {});
  };
  hooks.command = [this, weak = std::weak_ptr<Radio>(radio), stream_id, channel,
                   allow = t.allow_control()](const std::string &peer,
                                              const rtltcp::Command &c) {
    rtltcp_command(weak, stream_id, channel, allow, peer, c);
  };
  return std::make_shared<RtlTcpStream>(stream_id, t.listen(), channel, tuner,
                                        std::move(hooks));
}

void Core::rtltcp_notice(const std::string &radio_id,
                         const std::string &stream_id, const std::string &peer,
                         bool connected, const std::string &command) {
  v1::Notice n;
  n.set_host_time_ns(host_now_ns());
  n.set_radio_id(radio_id);
  n.set_stream_id(stream_id);
  auto *c = n.mutable_rtltcp_client();
  c->set_peer(peer);
  c->set_connected(connected);
  c->set_command(command);
  bus_.publish(std::move(n));
}

void Core::rtltcp_command(const std::weak_ptr<Radio> &weak,
                          const std::string &stream_id, uint32_t channel,
                          bool allow_control, const std::string &peer,
                          const rtltcp::Command &cmd) {
  auto radio = weak.lock();
  if (!radio) {
    return;
  }
  const auto text = rtltcp::describe(cmd);
  if (!allow_control) {
    spdlog::info("stream {}: rtl_tcp {} from {} ignored: control disabled",
                 stream_id, text, peer);
    rtltcp_notice(radio->id, stream_id, peer, true,
                  text + " ignored: control disabled");
    return;
  }
  radio->exec.post([this, weak, stream_id, channel, peer, cmd, text] {
    auto radio = weak.lock();
    if (!radio || !radio->device) {
      return;
    }
    std::string result;
    try {
      auto info = radio->device->info();
      auto target = rtltcp::target_from(info, radio->id, channel);
      for (const bool chan : {false, true}) {
        v1::DriverAccess list;
        list.set_radio_id(radio->id);
        list.set_kind(v1::DriverAccess::SETTING);
        list.set_op(v1::DriverAccess::LIST);
        if (chan) {
          list.set_channel(channel);
          list.set_direction(v1::RX);
        }
        try {
          const auto names = radio->device->driver_access(list, std::nullopt);
          auto &into = chan ? target.channel_settings : target.settings;
          into.insert(names.names().begin(), names.names().end());
        } catch (const std::exception &) {
        }
      }
      const auto mapped = rtltcp::map_command(cmd, target);
      if (!mapped.request) {
        result = text + " ignored: " + mapped.ignored;
      } else {
        const auto r = execute(Ctx{}, *mapped.request, radio,
                               v1::Execution::IMMEDIATE, std::nullopt);
        result = r.has_error() ? text + " failed: " + r.error().message()
                               : text + " applied";
      }
    } catch (const std::exception &e) {
      result = text + " failed: " + e.what();
    }
    spdlog::info("stream {}: rtl_tcp {} from {}", stream_id, result, peer);
    rtltcp_notice(radio->id, stream_id, peer, true, result);
  });
}

std::size_t Core::started_streams(const std::string &radio_id) const {
  std::lock_guard lock(m_);
  std::size_t n = 0;
  for (const auto &[id, e] : streams_) {
    n += e.radio_id == radio_id && e.direction == v1::RX &&
         e.state == v1::StreamStateChange::STARTED;
  }
  return n;
}

void Core::stream_start(const std::shared_ptr<Radio> &radio,
                        const std::string &id) {
  std::shared_ptr<DataStream> stream;
  v1::Direction direction = v1::RX;
  {
    std::lock_guard lock(m_);
    const auto it = streams_.find(id);
    if (it == streams_.end()) {
      throw CommandError(v1::Error::NOT_FOUND, "stream '" + id + "' not found");
    }
    if (it->second.state == v1::StreamStateChange::STARTED) {
      return;
    }
    stream = it->second.stream;
    direction = it->second.direction;
    if (direction == v1::TX) {
      for (const auto &[other, e] : streams_) {
        if (e.radio_id == radio->id && e.direction == v1::TX &&
            e.state == v1::StreamStateChange::STARTED) {
          throw CommandError(v1::Error::FAILED_PRECONDITION,
                             "transmit stream '" + other +
                                 "' is started; one transmits at a time");
        }
      }
    }
  }
  if (direction == v1::TX) {
    ensure_tx_streamer(radio, stream->channels());
    stream->start();
    {
      std::lock_guard lock(m_);
      streams_[id].state = v1::StreamStateChange::STARTED;
    }
    stream_notice(radio->id, id, v1::StreamStateChange::STARTED);
    return;
  }
  const bool first = started_streams(radio->id) == 0;
  stream->start();
  if (first && radio->config.rx_mode() != v1::RadioOpen::MANUAL) {
    v1::StreamCommand sc;
    sc.set_radio_id(radio->id);
    sc.set_mode(v1::StreamCommand::START_CONTINUOUS);
    try {
      radio->device->stream_command(sc, std::nullopt);
    } catch (...) {
      stream->stop();
      throw;
    }
  }
  {
    std::lock_guard lock(m_);
    streams_[id].state = v1::StreamStateChange::STARTED;
  }
  stream_notice(radio->id, id, v1::StreamStateChange::STARTED);
}

void Core::stream_stop(const std::shared_ptr<Radio> &radio,
                       const std::string &id) {
  std::shared_ptr<DataStream> stream;
  v1::Direction direction = v1::RX;
  {
    std::lock_guard lock(m_);
    const auto it = streams_.find(id);
    if (it == streams_.end()) {
      throw CommandError(v1::Error::NOT_FOUND, "stream '" + id + "' not found");
    }
    if (it->second.state != v1::StreamStateChange::STARTED) {
      return;
    }
    it->second.state = v1::StreamStateChange::STOPPED;
    stream = it->second.stream;
    direction = it->second.direction;
  }
  stream->stop();
  if (direction == v1::RX && started_streams(radio->id) == 0 &&
      radio->config.rx_mode() != v1::RadioOpen::MANUAL && radio->device) {
    v1::StreamCommand sc;
    sc.set_radio_id(radio->id);
    sc.set_mode(v1::StreamCommand::STOP);
    radio->device->stream_command(sc, std::nullopt);
  }
  stream_notice(radio->id, id, v1::StreamStateChange::STOPPED);
}

void Core::stream_delete(const std::shared_ptr<Radio> &radio,
                         const std::string &id) {
  stream_stop(radio, id);
  std::shared_ptr<DataStream> stream;
  {
    std::lock_guard lock(m_);
    const auto it = streams_.find(id);
    if (it == streams_.end()) {
      return;
    }
    stream = std::move(it->second.stream);
    streams_.erase(it);
  }
  if (radio->device) {
    if (auto *rx = radio->device->rx_path()) {
      rx->detach(id);
    }
  }
  stream.reset();
  stream_notice(radio->id, id, v1::StreamStateChange::DELETED);
  spdlog::info("radio {}: stream {} deleted", radio->id, id);
}

Core::RadioResult Core::barrier_on_radio(const std::shared_ptr<Radio> &radio,
                                         v1::Barrier::Level level,
                                         uint64_t marker) {
  RadioResult res;
  if (!radio->device) {
    res.ok = false;
    res.error.set_code(v1::Error::NOT_FOUND);
    res.error.set_message("radio '" + radio->id + "' is not open");
    return res;
  }
  try {
    if (level == v1::Barrier::DEVICE && radio->caps.device_barrier()) {
      res.device_time_ns = radio->device->readback_time().device_time_ns();
      res.reached = v1::Barrier::DEVICE;
    }
    if (marker) {
      radio->device->mark_streams(marker);
    }
  } catch (const std::exception &e) {
    const auto *ce = dynamic_cast<const CommandError *>(&e);
    res.ok = false;
    res.error.set_code(ce ? ce->code() : v1::Error::DRIVER_ERROR);
    res.error.set_message(e.what());
  }
  return res;
}

void Core::barrier(const Ctx &ctx, const v1::Request &req, uint64_t seq,
                   Done done) {
  const auto &b = req.barrier();
  const auto level = b.level() == v1::Barrier::LEVEL_UNSPECIFIED
                         ? v1::Barrier::ISSUED
                         : b.level();
  const auto scope = b.scope() == v1::Barrier::SCOPE_UNSPECIFIED
                         ? v1::Barrier::RADIO
                         : b.scope();
  const uint64_t marker = b.mark_streams() ? next_marker_++ : 0;
  const auto before = host_now_ns();
  auto make_reply = [id = req.id(), marker,
                     before](v1::Barrier::Level reached,
                             std::optional<int64_t> device_time) {
    v1::Reply r;
    r.set_request_id(id);
    r.mutable_execution()->set_mode(v1::Execution::IMMEDIATE);
    r.mutable_execution()->set_host_before_ns(before);
    auto *br = r.mutable_barrier();
    br->set_reached(reached);
    if (device_time) {
      br->set_device_time_ns(*device_time);
      r.mutable_execution()->set_device_time_ns(*device_time);
    }
    br->set_marker_id(marker);
    const auto now = host_now_ns();
    br->set_host_time_ns(now);
    r.mutable_execution()->set_host_after_ns(now);
    return r;
  };
  auto mark_only = [marker](const std::shared_ptr<Radio> &radio) {
    radio->exec.post([radio, marker] {
      if (radio->device) {
        radio->device->mark_streams(marker);
      }
    });
  };

  if (scope == v1::Barrier::RADIO) {
    auto radio = radios_.get(b.radio_id());
    if (!radio) {
      done(error_reply(req.id(), v1::Error::NOT_FOUND,
                       "radio '" + b.radio_id() + "' is not open"));
      return;
    }
    ctx.session->use_radio(radio->id);
    if (level == v1::Barrier::ACCEPTED && !b.include_scheduled()) {
      if (marker) {
        mark_only(radio);
      }
      done(make_reply(v1::Barrier::ACCEPTED, std::nullopt));
      return;
    }
    Executor::Ready ready;
    if (b.include_scheduled()) {
      ready = [this, id = radio->id, seq] {
        return !scheduler_.any([&](const Scheduler::Entry &e) {
          return e.radio_id == id && e.seq < seq;
        });
      };
    }
    auto task = [this, radio, level, marker, make_reply, done, id = req.id()] {
      auto res = level == v1::Barrier::ACCEPTED
                     ? RadioResult{}
                     : barrier_on_radio(radio, level, marker);
      if (!res.ok) {
        done(error_reply(id, res.error.code(), res.error.message()));
        return;
      }
      if (level == v1::Barrier::ACCEPTED) {
        res.reached = v1::Barrier::ACCEPTED;
        if (marker && radio->device) {
          radio->device->mark_streams(marker);
        }
      }
      done(make_reply(res.reached, res.device_time_ns));
    };
    if (!radio->exec.post(std::move(task), std::move(ready))) {
      done(error_reply(req.id(), v1::Error::NOT_FOUND,
                       "radio '" + radio->id + "' is closed"));
    }
    return;
  }

  std::vector<std::shared_ptr<Radio>> radios;
  if (scope == v1::Barrier::SESSION) {
    std::set<std::string> used;
    {
      std::lock_guard lock(ctx.session->m);
      used = ctx.session->radios_used;
    }
    for (const auto &id : used) {
      if (auto r = radios_.get(id)) {
        radios.push_back(std::move(r));
      }
    }
  } else {
    radios = radios_.all();
  }
  const auto in_scope = [&, sid = ctx.session->id](const Scheduler::Entry &e) {
    return e.seq < seq && (scope == v1::Barrier::ALL || e.session == sid);
  };
  if (level == v1::Barrier::ACCEPTED) {
    if (marker) {
      for (const auto &r : radios) {
        mark_only(r);
      }
    }
    if (b.include_scheduled()) {
      scheduler_.wait_none(in_scope);
    }
    done(make_reply(v1::Barrier::ACCEPTED, std::nullopt));
    return;
  }

  struct Arrival {
    std::shared_ptr<Radio> radio;
    std::promise<RadioResult> result;
    std::future<RadioResult> future;
  };
  std::vector<std::shared_ptr<Arrival>> arrivals;
  auto release = std::make_shared<std::atomic<bool>>(false);
  {
    std::unique_lock all_lock(all_barrier_m_, std::defer_lock);
    if (scope == v1::Barrier::ALL) {
      all_lock.lock();
    }
    for (const auto &radio : radios) {
      auto a = std::make_shared<Arrival>();
      a->radio = radio;
      a->future = a->result.get_future();
      const bool posted = radio->exec.post([this, a, level, marker] {
        a->result.set_value(barrier_on_radio(a->radio, level, marker));
      });
      if (!posted) {
        continue;
      }
      if (scope == v1::Barrier::ALL) {
        radio->exec.post([] {}, [release] { return release->load(); });
      }
      arrivals.push_back(std::move(a));
    }
  }
  std::optional<v1::Reply> failure;
  auto reached = level;
  std::optional<int64_t> device_time;
  for (auto &a : arrivals) {
    auto res = a->future.get();
    if (!res.ok && !failure) {
      failure = error_reply(req.id(), res.error.code(),
                            a->radio->id + ": " + res.error.message());
    }
    reached = min_level(reached, res.reached);
    if (arrivals.size() == 1) {
      device_time = res.device_time_ns;
    }
  }
  if (b.include_scheduled()) {
    scheduler_.wait_none(in_scope);
  }
  release->store(true);
  for (auto &a : arrivals) {
    a->radio->exec.poke();
  }
  done(failure ? *failure : make_reply(reached, device_time));
}

void Core::sequence(const Ctx &ctx, const v1::Request &req, Done done) {
  const auto &sq = req.sequence();
  SeqFrame frame;
  frame.id = req.id();
  frame.parent = ctx.frame;
  Ctx child{ctx.session, &frame};
  {
    std::lock_guard lock(ctx.session->m);
    ctx.session->sequences.emplace_back(&frame);
  }
  const uint64_t target = sq.forever() ? 0 : std::max<uint32_t>(1, sq.repeat());
  const bool repeating = sq.forever() || target > 1;
  std::vector<v1::Reply> last;
  std::optional<v1::Reply> failure;
  while (!child.cancelled()) {
    last.clear();
    for (int i = 0; i < sq.steps_size() && !child.cancelled(); ++i) {
      auto r = dispatch_sync(child, sq.steps(i));
      const bool failed = r.has_error();
      last.push_back(std::move(r));
      if (failed && !sq.continue_on_error()) {
        failure = error_reply(req.id(), last.back().error().code(),
                              "step " + std::to_string(i) + ": " +
                                  last.back().error().message());
        break;
      }
    }
    if (child.cancelled()) {
      break;
    }
    const auto passes = ++frame.passes;
    if (repeating) {
      v1::Notice n;
      auto *p = n.mutable_sequence_progress();
      p->set_request_id(req.id());
      p->set_passes(passes);
      for (const auto &r : last) {
        *p->add_last_pass() = r;
      }
      bus_.publish(std::move(n), ctx.session->id);
    }
    if (failure || (!sq.forever() && passes >= target)) {
      break;
    }
  }
  {
    std::lock_guard lock(ctx.session->m);
    auto &v = ctx.session->sequences;
    v.erase(std::remove(v.begin(), v.end(), &frame), v.end());
  }
  std::vector<Restore> restores;
  {
    std::lock_guard lock(frame.m);
    std::swap(restores, frame.restores);
  }
  run_restores(std::move(restores));
  if (child.cancelled()) {
    done(error_reply(req.id(), v1::Error::CANCELLED,
                     "sequence cancelled after " +
                         std::to_string(frame.passes.load()) + " passes"));
    return;
  }
  if (failure) {
    done(std::move(*failure));
    return;
  }
  v1::Reply r;
  r.set_request_id(req.id());
  auto *sr = r.mutable_sequence();
  sr->set_passes(frame.passes);
  if (!repeating) {
    for (auto &step : last) {
      *sr->add_steps() = std::move(step);
    }
  }
  done(std::move(r));
}

void Core::run_restores(std::vector<Restore> restores) {
  for (auto it = restores.rbegin(); it != restores.rend(); ++it) {
    auto radio = it->radio.lock();
    if (!radio) {
      continue;
    }
    const auto set = it->set;
    run_on(radio, [radio, set] {
      if (!radio->device) {
        return;
      }
      radio->device->driver_access(set, std::nullopt);
      spdlog::info("radio {}: restored {}", radio->id, set.name());
    });
  }
}

v1::Reply Core::cancel(const SessionPtr &s, const v1::Request &req) {
  const auto target = req.cancel().request_id();
  std::vector<SessionPtr> order{s};
  {
    std::lock_guard lock(m_);
    for (const auto &[id, weak] : sessions_) {
      if (auto other = weak.lock(); other && other != s) {
        order.push_back(std::move(other));
      }
    }
  }
  for (const auto &session : order) {
    std::size_t n = 0;
    {
      std::lock_guard lock(session->m);
      for (auto *f : session->sequences) {
        if (f->id == target) {
          f->cancelled = true;
          ++n;
        }
      }
    }
    n += scheduler_.cancel_if(
        [&](const Scheduler::Entry &e) {
          return e.session == session->id &&
                 (e.request_id == target ||
                  std::find(e.groups.begin(), e.groups.end(), target) !=
                      e.groups.end());
        },
        "cancelled by request " + std::to_string(req.id()));
    if (n > 0) {
      spdlog::info("session {}: cancelled request {} of session {}", s->id,
                   target, session->id);
      return ok_reply(req.id());
    }
  }
  return error_reply(req.id(), v1::Error::NOT_FOUND,
                     "no pending request " + std::to_string(target));
}

std::vector<v1::PendingCommand> Core::pending() const {
  auto out = scheduler_.list();
  std::vector<SessionPtr> sessions;
  {
    std::lock_guard lock(m_);
    for (const auto &[id, weak] : sessions_) {
      if (auto s = weak.lock()) {
        sessions.push_back(std::move(s));
      }
    }
  }
  for (const auto &s : sessions) {
    std::lock_guard lock(s->m);
    for (const auto *f : s->sequences) {
      v1::PendingCommand p;
      p.set_request_id(f->id);
      p.set_session(s->id);
      p.set_summary("sequence, " + std::to_string(f->passes.load()) +
                    " passes done");
      out.push_back(std::move(p));
    }
  }
  return out;
}

v1::Reply Core::list_pending(const v1::Request &req) const {
  v1::Reply r;
  r.set_request_id(req.id());
  r.mutable_pending();
  for (auto &p : pending()) {
    *r.mutable_pending()->add_pending() = std::move(p);
  }
  return r;
}

uint64_t Core::watch(const v1::WatchRequest &request, NoticeSink sink) {
  std::set<std::string> ids(request.radio_ids().begin(),
                            request.radio_ids().end());
  v1::Notice vendor;
  vendor.set_host_time_ns(host_now_ns());
  *vendor.mutable_vendor() = options_.vendor;
  sink(vendor);
  return bus_.subscribe(
      [ids](const v1::Notice &n, const std::string &) {
        return ids.empty() || n.radio_id().empty() || ids.count(n.radio_id());
      },
      std::move(sink));
}

void Core::unwatch(uint64_t id) { bus_.unsubscribe(id); }

v1::Status Core::status() const {
  v1::Status st;
  st.set_version(SDRSTREAM_VERSION);
  {
    std::lock_guard lock(m_);
    for (const auto &l : listen_) {
      st.add_listen(l);
    }
    st.set_sessions(static_cast<uint32_t>(sessions_.size()));
  }
  for (const auto &radio : radios_.all()) {
    *st.add_radios() = radio->status();
  }
  for (auto &p : pending()) {
    *st.add_pending() = std::move(p);
  }
  {
    std::lock_guard lock(m_);
    for (const auto &[id, e] : streams_) {
      auto *ss = st.add_streams();
      ss->set_stream_id(id);
      ss->set_radio_id(e.radio_id);
      ss->set_direction(e.direction);
      ss->set_state(e.state);
      for (const auto &ep : e.stream->endpoints()) {
        ss->add_endpoints(ep);
      }
      *ss->mutable_stats() = e.stream->stats();
      ss->set_lifetime(e.lifetime);
    }
  }
  *st.mutable_vendor() = options_.vendor;
  return st;
}

void Core::status_loop() {
  std::unique_lock lock(status_m_);
  while (!stopping_) {
    status_cv_.wait_for(lock, options_.status_interval);
    if (stopping_) {
      break;
    }
    const auto st = status();
    std::map<std::string, uint64_t> rtl_commands;
    {
      std::lock_guard streams_lock(m_);
      for (const auto &[id, e] : streams_) {
        if (e.rtltcp) {
          rtl_commands[id] =
              std::static_pointer_cast<RtlTcpStream>(e.stream)->commands();
        }
      }
    }
    std::string streams;
    for (const auto &ss : st.streams()) {
      const auto &x = ss.stats();
      if (ss.direction() == v1::TX) {
        streams += fmt::format(
            " {}=tx {:.3g}/s items={} drops={} underflows={} late={} "
            "bursts={}",
            ss.stream_id(), x.items_per_second(), x.items(),
            x.dropped_messages(), x.underflows(), x.late(), x.bursts());
      } else {
        streams += fmt::format(" {}={:.3g}/s items={} drops={} overflows={}",
                               ss.stream_id(), x.items_per_second(), x.items(),
                               x.dropped_messages(), x.overflows());
      }
      if (const auto it = rtl_commands.find(ss.stream_id());
          it != rtl_commands.end()) {
        streams +=
            fmt::format(" clients={} commands={}", x.clients(), it->second);
      }
      v1::Notice n;
      n.set_host_time_ns(host_now_ns());
      n.set_radio_id(ss.radio_id());
      n.set_stream_id(ss.stream_id());
      *n.mutable_stats() = x;
      bus_.publish(std::move(n));
    }
    spdlog::info("status: sessions={} radios={} pending={} streams={}{}",
                 st.sessions(), st.radios_size(), st.pending_size(),
                 st.streams_size(), streams);
  }
}

void Core::shutdown() {
  if (stopping_.exchange(true)) {
    return;
  }
  {
    std::lock_guard lock(status_m_);
    status_cv_.notify_all();
  }
  if (status_thread_.joinable()) {
    status_thread_.join();
  }
  std::vector<SessionPtr> sessions;
  {
    std::lock_guard lock(m_);
    for (const auto &[id, weak] : sessions_) {
      if (auto s = weak.lock()) {
        sessions.push_back(std::move(s));
      }
    }
  }
  for (const auto &s : sessions) {
    end_session(s);
  }
  for (const auto &radio : radios_.all()) {
    run_on(radio, [this, radio] { close_radio(radio); });
  }
  scheduler_.stop();
  spdlog::info("core stopped");
}

} // namespace sdrstreamd
