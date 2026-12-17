#include "sdrstreamd/rx_stream.hpp"

#include "sdrstream/common/time.hpp"
#include "sdrstream/wire/wire.hpp"
#include "sdrstreamd/device.hpp"

#include <zmq.hpp>

#include <algorithm>
#include <cmath>
#include <iterator>
#include <limits>
#include <stdexcept>
#include <tuple>
#include <utility>

namespace sdrstreamd {

namespace wire = sdrstream::wire;
namespace dsp = sdrstream::dsp;
using sdrstream::host_now_ns;

namespace {

constexpr int kSendTimeoutMs = 100;
constexpr int64_t kRateWindowNs = 1000000000LL;

zmq::context_t &context() {
  static zmq::context_t ctx;
  return ctx;
}

bool timing_key(const std::string &key) {
  return key == wire::RX_TIME || key == wire::RX_RATE || key == wire::RX_FREQ;
}

[[noreturn]] void invalid(const std::string &what) {
  throw CommandError(v1::Error::INVALID_ARGUMENT, "squelch: " + what);
}

unsigned hold_items(double seconds, double rate) {
  const double items = std::round(seconds * rate);
  constexpr auto most = std::numeric_limits<unsigned>::max();
  return items >= static_cast<double>(most) ? most
                                            : static_cast<unsigned>(items);
}

// As hold_items, but a positive duration is at least one item.
unsigned some_items(double seconds, double rate) {
  return seconds > 0.0 ? std::max(1u, hold_items(seconds, rate)) : 0u;
}

constexpr double kNoiseBlockSeconds = 50e-6;
constexpr unsigned kMinNoiseBlock = 16;
constexpr double kDefaultNoiseWindow = 0.5;
constexpr double kMaxNoiseWindow = 10.0;
constexpr double kMaxPre = 1.0;

bool needs_rate(const v1::Squelch &squelch) {
  return squelch.reference() == v1::Squelch::NOISE_FLOOR ||
         squelch.pre() > 0.0 || squelch.min_open() > 0.0;
}

// The noise floor estimate's block size and count at rate.
std::pair<unsigned, unsigned> noise_window(double seconds, double rate) {
  const unsigned block =
      std::max(kMinNoiseBlock, hold_items(kNoiseBlockSeconds, rate));
  const double blocks = std::ceil(seconds * rate / block);
  return {block, static_cast<unsigned>(std::clamp(
                     blocks, 1.0, static_cast<double>(dsp::MAX_NOISE_BLOCKS)))};
}

bool finite_non_negative(double v) { return v >= 0.0 && std::isfinite(v); }

v1::Value nil() {
  v1::Value v;
  v.mutable_nil();
  return v;
}

} // namespace

void check_squelch(const v1::Squelch &squelch,
                   const std::vector<uint32_t> &channels) {
  if (!std::isfinite(squelch.threshold_db())) {
    invalid("threshold must be finite");
  }
  if (!(squelch.alpha() >= 0.0 && squelch.alpha() <= 1.0)) {
    invalid("alpha must be in [0, 1]");
  }
  if (squelch.alpha() == 0.0 &&
      !(squelch.tau() > 0.0 && std::isfinite(squelch.tau()))) {
    invalid("alpha 0 needs a positive tau");
  }
  if (!(squelch.hold() >= 0.0 && std::isfinite(squelch.hold()))) {
    invalid("hold must be a non-negative number of seconds");
  }
  if (squelch.ramp() > dsp::MAX_RAMP) {
    invalid("ramp longer than " + std::to_string(dsp::MAX_RAMP) + " samples");
  }
  if (!v1::Squelch::Reference_IsValid(squelch.reference())) {
    invalid("unknown reference");
  }
  if (!finite_non_negative(squelch.noise_window()) ||
      squelch.noise_window() > kMaxNoiseWindow) {
    invalid("noise_window must be from 0 to " +
            std::to_string(kMaxNoiseWindow) + " seconds");
  }
  if (!finite_non_negative(squelch.pre()) || squelch.pre() > kMaxPre) {
    invalid("pre must be from 0 to " + std::to_string(kMaxPre) + " seconds");
  }
  if (squelch.pre() > 0.0 && squelch.ramp() > 0) {
    invalid("pre needs ramp 0");
  }
  if (!finite_non_negative(squelch.min_open())) {
    invalid("min_open must be a non-negative number of seconds");
  }
  if (squelch.has_trigger_channel() &&
      std::find(channels.begin(), channels.end(), squelch.trigger_channel()) ==
          channels.end()) {
    invalid("trigger channel " + std::to_string(squelch.trigger_channel()) +
            " is not a stream channel");
  }
}

v1::Squelch resolve_squelch(const v1::Squelch &squelch,
                            const std::vector<uint32_t> &channels,
                            double rate) {
  check_squelch(squelch, channels);
  auto out = squelch;
  const bool known = rate > 0.0 && std::isfinite(rate);
  if (squelch.alpha() == 0.0) {
    if (!known) {
      throw CommandError(v1::Error::FAILED_PRECONDITION,
                         "squelch: tau needs the channel's sample rate");
    }
    out.set_alpha(dsp::alpha_from_tau(squelch.tau(), rate));
  }
  if (needs_rate(squelch) && !known) {
    throw CommandError(v1::Error::FAILED_PRECONDITION,
                       "squelch: noise floor, pre and min_open need the "
                       "channel's sample rate");
  }
  if (squelch.reference() == v1::Squelch::REFERENCE_UNSPECIFIED) {
    out.set_reference(v1::Squelch::ABSOLUTE);
  }
  if (squelch.reference() == v1::Squelch::NOISE_FLOOR &&
      squelch.noise_window() == 0.0) {
    out.set_noise_window(kDefaultNoiseWindow);
  }
  return out;
}

dsp::SquelchConfig squelch_config(const v1::Squelch &squelch, double rate) {
  dsp::SquelchConfig c{.threshold_db = squelch.threshold_db(),
                       .alpha = squelch.alpha(),
                       .ramp = squelch.ramp()};
  if (rate > 0) {
    if (squelch.alpha() == 0.0) {
      c.alpha = dsp::alpha_from_tau(squelch.tau(), rate);
    }
    c.hold = hold_items(squelch.hold(), rate);
    c.pre = some_items(squelch.pre(), rate);
    c.min_open = some_items(squelch.min_open(), rate);
  }
  if (squelch.reference() == v1::Squelch::NOISE_FLOOR) {
    c.reference = dsp::Reference::NOISE_FLOOR;
    std::tie(c.noise_block, c.noise_blocks) =
        noise_window(squelch.noise_window() > 0 ? squelch.noise_window()
                                                : kDefaultNoiseWindow,
                     rate);
  }
  return c;
}

RxStream::RxStream(const v1::StreamCreate &cfg, std::vector<uint32_t> channels,
                   v1::SampleFormat host_format, uint64_t base_offset,
                   const std::optional<SocketAccess> &ipc_access, double rate)
    : id_(cfg.stream_id()), cfg_(cfg), channels_(std::move(channels)),
      wire_format_(cfg.wire_format() == v1::FORMAT_UNSPECIFIED
                       ? host_format
                       : cfg.wire_format()),
      base_(base_offset), interleaved_(cfg.layout() == v1::INTERLEAVED),
      per_message_(cfg.zmq().items_per_message()) {
  try {
    codec_ = wire::Codec(cfg.zmq().compression());
  } catch (const std::invalid_argument &e) {
    throw CommandError(v1::Error::INVALID_ARGUMENT, e.what());
  }
  const auto &z = cfg.zmq();
  if (z.has_squelch()) {
    const auto &sq = z.squelch();
    squelch_cfg_ = resolve_squelch(sq, channels_, rate);
    squelch_ref_ =
        sq.has_trigger_channel() ? sq.trigger_channel() : channels_.front();
    if (sq.has_trigger_channel()) {
      trigger_ = static_cast<size_t>(
          std::find(channels_.begin(), channels_.end(), squelch_ref_) -
          channels_.begin());
    }
    squelch_rate_ = rate;
    squelch_ = std::make_unique<dsp::PowerSquelch>(squelch_config(sq, rate));
  }
  int type = ZMQ_PUB;
  switch (z.socket()) {
  case v1::ZmqTransport::SOCKET_UNSPECIFIED:
  case v1::ZmqTransport::PUB:
    break;
  case v1::ZmqTransport::PUSH:
    type = ZMQ_PUSH;
    break;
  default:
    throw CommandError(v1::Error::INVALID_ARGUMENT,
                       "receive streams send on PUB or PUSH sockets");
  }
  const size_t count = interleaved_ ? 1 : channels_.size();
  std::vector<std::string> wanted(z.endpoints().begin(), z.endpoints().end());
  if (wanted.empty()) {
    wanted.assign(count, "tcp://*:0");
  }
  if (wanted.size() != count) {
    throw CommandError(v1::Error::INVALID_ARGUMENT,
                       "stream needs " + std::to_string(count) +
                           " endpoints, got " + std::to_string(wanted.size()));
  }
  try {
    for (const auto &ep : wanted) {
      auto s = std::make_unique<zmq::socket_t>(context(), type);
      s->set(zmq::sockopt::linger, 0);
      s->set(zmq::sockopt::sndtimeo, kSendTimeoutMs);
      if (z.hwm() > 0) {
        s->set(zmq::sockopt::sndhwm, static_cast<int>(z.hwm()));
      }
      if (z.connect()) {
        s->connect(ep);
        endpoints_.push_back(ep);
      } else {
        s->bind(ep);
        endpoints_.push_back(s->get(zmq::sockopt::last_endpoint));
        const auto path = ipc_path(endpoints_.back());
        if (ipc_access && !path.empty()) {
          set_unix_socket_access(path, ipc_access->mode, ipc_access->group);
        }
      }
      sockets_.push_back(std::move(s));
    }
  } catch (const zmq::error_t &e) {
    throw CommandError(v1::Error::INVALID_ARGUMENT,
                       "stream " + id_ + ": " + e.what());
  } catch (const std::runtime_error &e) {
    throw CommandError(v1::Error::INTERNAL, "stream " + id_ + ": " + e.what());
  }
  window_start_ns_ = host_now_ns();
  thread_ = std::thread([this] { loop(); });
}

RxStream::~RxStream() {
  {
    std::lock_guard lock(m_);
    running_ = false;
    started_ = false;
    queue_.clear();
    cv_.notify_all();
  }
  thread_.join();
}

uint32_t RxStream::item_size() const {
  const auto size = wire::sample_size(wire_format_);
  return static_cast<uint32_t>(interleaved_ ? size * channels_.size() : size);
}

void RxStream::start() {
  std::lock_guard lock(m_);
  if (!started_) {
    started_ = true;
    fresh_ = true;
    restart_ = true;
    gap_ = false;
    carried_.clear();
  }
}

void RxStream::stop() {
  std::lock_guard lock(m_);
  if (!started_) {
    return;
  }
  started_ = false;
  Item item;
  if (!waiting_.empty() || !carried_.empty()) {
    auto c = std::make_shared<RxChunk>();
    c->offset = next_offset_;
    c->channels = channels_;
    for (auto *list : {&carried_, &waiting_}) {
      for (auto &t : *list) {
        t.offset = next_offset_;
        c->tags.push_back(std::move(t));
      }
      list->clear();
    }
    item.chunk = std::move(c);
  }
  queue_.push_back(std::move(item));
  cv_.notify_all();
}

bool RxStream::started() const {
  std::lock_guard lock(m_);
  return started_;
}

void RxStream::offer(const RxChunkPtr &chunk) {
  std::lock_guard lock(m_);
  if (!started_) {
    return;
  }
  for (const auto &t : chunk->tags) {
    if (t.key == wire::RX_ERROR && t.value.dict().items().count("kind") &&
        t.value.dict().items().at("kind").s() == "overflow") {
      ++overflows_;
    }
  }
  next_offset_ = chunk->offset + chunk->n;
  if (chunk->n == 0 && !chunk->idle) {
    waiting_.insert(waiting_.end(), chunk->tags.begin(), chunk->tags.end());
    return;
  }
  if (queue_.size() >= kQueueDepth) {
    if (!gap_) {
      gap_time_ns_ = chunk->time_ns;
    }
    gap_ = true;
    ++dropped_;
    for (const auto *list : {&std::as_const(waiting_), &chunk->tags}) {
      for (const auto &t : *list) {
        if (!timing_key(t.key) && t.key != wire::RX_EOB) {
          carried_.push_back(t);
        }
      }
    }
    waiting_.clear();
    return;
  }
  Item item{chunk, {}};
  const bool has_items = chunk->n > 0;
  if (has_items) {
    item.restart = restart_;
    restart_ = false;
  }
  for (auto &t : waiting_) {
    t.offset = chunk->offset;
    item.extra.push_back(std::move(t));
  }
  waiting_.clear();
  if (gap_) {
    item.extra.push_back({chunk->offset, std::string(wire::RX_ERROR),
                          rx_error_value("overflow", gap_time_ns_),
                          std::nullopt});
    for (auto &t : carried_) {
      t.offset = chunk->offset;
      item.extra.push_back(std::move(t));
    }
    carried_.clear();
    gap_ = false;
    fresh_ = true;
  }
  const bool timed_here =
      std::any_of(chunk->tags.begin(), chunk->tags.end(), [&](const RxTag &t) {
        return t.key == wire::RX_TIME && t.offset == chunk->offset;
      });
  if (fresh_ && has_items) {
    if (!timed_here) {
      auto t = timing_tags(chunk->offset, chunk->time_ns, chunk->channels,
                           chunk->rate, chunk->freq);
      item.extra.insert(item.extra.end(), t.begin(), t.end());
    }
    fresh_ = false;
  }
  queue_.push_back(std::move(item));
  cv_.notify_all();
}

bool RxStream::wanted(const RxTag &t, size_t endpoint) const {
  if (!t.channel) {
    return true;
  }
  return *t.channel == channels_[interleaved_ ? 0 : endpoint];
}

void RxStream::set_squelch_rate(double rate) {
  if (!(rate > 0.0) || !std::isfinite(rate) || rate == squelch_rate_) {
    return;
  }
  squelch_rate_ = rate;
  const auto c = squelch_config(cfg_.zmq().squelch(), rate);
  squelch_->set_alpha(c.alpha);
  squelch_->set_hold(c.hold);
  squelch_->set_pre(c.pre);
  squelch_->set_min_open(c.min_open);
  if (c.reference == dsp::Reference::NOISE_FLOOR) {
    squelch_->set_noise_window(c.noise_block, c.noise_blocks);
  }
}

void RxStream::analyse(const Item &item, Raw &raw) {
  const auto &c = *item.chunk;
  if (item.restart) {
    release(true);
    if (squelch_tagged_open_ && squelch_cfg_->tags()) {
      raw.tags.push_back(
          {c.offset, std::string(wire::SQUELCH_EOB), nil(), std::nullopt});
    }
    squelch_tagged_open_ = false;
    squelch_->reset();
  }
  // Where the reference channel's rate changes within the chunk.
  std::vector<std::pair<size_t, double>> changes;
  for (const auto &t : raw.tags) {
    if (t.key == wire::RX_RATE && t.value.has_d() && t.offset > c.offset &&
        t.offset < c.offset + c.n &&
        (!t.channel || *t.channel == squelch_ref_)) {
      changes.emplace_back(static_cast<size_t>(t.offset - c.offset),
                           t.value.d());
    }
  }
  std::stable_sort(
      changes.begin(), changes.end(),
      [](const auto &a, const auto &b) { return a.first < b.first; });
  if (const auto it = c.rate.find(squelch_ref_); it != c.rate.end()) {
    set_squelch_rate(it->second);
  }
  const auto size = wire::sample_size(wire_format_);
  std::vector<void *> ptrs(raw.channels.size());
  size_t from = 0;
  for (size_t k = 0; k <= changes.size(); ++k) {
    const size_t to = k < changes.size() ? changes[k].first : c.n;
    for (size_t ch = 0; ch < raw.channels.size(); ++ch) {
      ptrs[ch] = raw.channels[ch].data() + from * size;
    }
    squelch_->analyse(wire_format_, ptrs, to - from, trigger_);
    if (k < changes.size()) {
      set_squelch_rate(changes[k].second);
    }
    from = to;
  }
}

void RxStream::release(bool flush) {
  if (flush) {
    squelch_->flush();
  }
  const auto size = wire::sample_size(wire_format_);
  const bool tagged = squelch_cfg_->tags();
  std::vector<void *> ptrs;
  std::vector<dsp::Edge> edges;
  for (size_t ready = squelch_->ready(); ready > 0 && !pending_.empty();) {
    auto &front = pending_.front();
    Raw part;
    if (front.n <= ready) {
      part = std::move(front);
      pending_.pop_front();
    } else {
      part.offset = front.offset;
      part.n = ready;
      for (auto &ch : front.channels) {
        part.channels.push_back(ch.substr(0, ready * size));
        ch.erase(0, ready * size);
      }
      const auto split = std::stable_partition(
          front.tags.begin(), front.tags.end(),
          [&](const RxTag &t) { return t.offset < front.offset + ready; });
      part.tags.assign(std::make_move_iterator(front.tags.begin()),
                       std::make_move_iterator(split));
      front.tags.erase(front.tags.begin(), split);
      front.offset += ready;
      front.n -= ready;
    }
    ready -= part.n;
    ptrs.clear();
    for (auto &ch : part.channels) {
      ptrs.push_back(ch.data());
    }
    edges.clear();
    squelch_->gate(wire_format_, ptrs, part.n, edges);
    for (const auto &e : edges) {
      squelch_tagged_open_ = e.kind == dsp::Edge::SOB;
      if (tagged) {
        part.tags.push_back(
            {part.offset + e.index,
             std::string(e.kind == dsp::Edge::SOB ? wire::SQUELCH_SOB
                                                  : wire::SQUELCH_EOB),
             nil(), std::nullopt});
      }
    }
    append(emit(std::move(part)));
  }
  squelch_passed_ = squelch_->passed();
  squelch_opens_ = squelch_->opens();
  squelch_floor_db_ = squelch_->noise_floor_db().value_or(
      std::numeric_limits<double>::quiet_NaN());
}

RxStream::Raw RxStream::convert(const Item &item) const {
  const auto &c = *item.chunk;
  Raw raw;
  raw.offset = c.offset;
  raw.n = c.n;
  const auto host_size = wire::sample_size(c.format);
  const auto wire_size = wire::sample_size(wire_format_);
  for (const auto ch : channels_) {
    const auto it = std::find(c.channels.begin(), c.channels.end(), ch);
    std::string buf(c.n * wire_size, '\0');
    if (it != c.channels.end() && c.n > 0) {
      const auto &src = c.data[static_cast<size_t>(it - c.channels.begin())];
      if (src.size() >= c.n * host_size) {
        wire::convert(c.format, src.data(), wire_format_, buf.data(), c.n);
      }
    }
    raw.channels.push_back(std::move(buf));
  }
  raw.tags = c.tags;
  raw.tags.insert(raw.tags.end(), item.extra.begin(), item.extra.end());
  return raw;
}

RxStream::Out RxStream::emit(Raw raw) const {
  Out out;
  out.offset = raw.offset - base_;
  out.n = raw.n;
  const size_t endpoints = sockets_.size();
  out.bytes.resize(endpoints);
  out.tags.resize(endpoints);
  const auto wire_size = wire::sample_size(wire_format_);
  if (interleaved_) {
    std::vector<const void *> ptrs;
    for (const auto &b : raw.channels) {
      ptrs.push_back(b.data());
    }
    out.bytes[0].resize(raw.n * wire_size * channels_.size());
    if (raw.n > 0) {
      wire::interleave(ptrs, wire_size, out.bytes[0].data(), raw.n);
    }
  } else {
    out.bytes = std::move(raw.channels);
  }
  for (size_t e = 0; e < endpoints; ++e) {
    for (const auto &t : raw.tags) {
      if (wanted(t, e)) {
        auto copy = t;
        copy.offset -= base_;
        out.tags[e].push_back(std::move(copy));
      }
    }
    std::stable_sort(
        out.tags[e].begin(), out.tags[e].end(),
        [](const RxTag &a, const RxTag &b) { return a.offset < b.offset; });
  }
  return out;
}

bool RxStream::send_one(size_t endpoint, std::string_view msg) {
  auto &s = *sockets_[endpoint];
  for (;;) {
    try {
      if (s.send(zmq::buffer(msg), zmq::send_flags::none)) {
        return true;
      }
    } catch (const zmq::error_t &) {
      return false;
    }
    std::lock_guard lock(m_);
    if (!running_) {
      return false;
    }
  }
}

bool RxStream::send(Out &out, size_t n) {
  const size_t item = item_size();
  uint64_t sent_bytes = 0;
  uint64_t sent_wire = 0;
  for (size_t e = 0; e < sockets_.size(); ++e) {
    std::vector<wire::Tag> tags;
    auto &held = out.tags[e];
    auto split =
        std::partition_point(held.begin(), held.end(), [&](const RxTag &t) {
          return n == 0 || t.offset < out.offset + n;
        });
    for (auto it = held.begin(); it != split; ++it) {
      tags.push_back({it->offset, it->key, it->value});
    }
    held.erase(held.begin(), split);
    const std::string_view items(out.bytes[e].data(), n * item);
    const auto msg =
        wire::encode_message(out.offset, tags, items, cfg_.zmq().tags());
    out.bytes[e].erase(0, n * item);
    const auto frame = codec_.compress(msg);
    if (!send_one(e, frame)) {
      out = Out{};
      return false;
    }
    sent_bytes += items.size();
    sent_wire += frame.size();
  }
  out.offset += n;
  out.n -= n;
  items_ += n;
  bytes_ += sent_bytes;
  wire_bytes_ += sent_wire;
  std::lock_guard lock(rate_m_);
  const auto now = host_now_ns();
  const auto total = items_.load();
  if (now - window_start_ns_ >= kRateWindowNs) {
    rate_ = static_cast<double>(total - window_items_) * 1e9 /
            static_cast<double>(now - window_start_ns_);
    window_start_ns_ = now;
    window_items_ = total;
  }
  return true;
}

void RxStream::append(Out out) {
  if (held_.n > 0 && held_.offset + held_.n != out.offset) {
    send(held_, held_.n);
  }
  if (out.n == 0) {
    if (held_.n > 0) {
      send(held_, held_.n);
    }
    send(out, 0);
    return;
  }
  if (held_.n == 0) {
    held_ = std::move(out);
  } else {
    for (size_t e = 0; e < held_.bytes.size(); ++e) {
      held_.bytes[e] += out.bytes[e];
      held_.tags[e].insert(held_.tags[e].end(), out.tags[e].begin(),
                           out.tags[e].end());
    }
    held_.n += out.n;
  }
  if (per_message_ == 0) {
    send(held_, held_.n);
    return;
  }
  while (held_.n >= per_message_ && send(held_, per_message_)) {
  }
}

void RxStream::process(const Item &item) {
  if (squelch_ && (!item.chunk || item.chunk->n == 0)) {
    release(true);
  }
  if (item.chunk) {
    auto raw = convert(item);
    if (!squelch_ || raw.n == 0) {
      append(emit(std::move(raw)));
    } else {
      analyse(item, raw);
      pending_.push_back(std::move(raw));
      release(item.chunk->idle);
    }
  }
  // No items follow until the radio streams again: send what is held.
  if ((!item.chunk || item.chunk->idle) && held_.n > 0) {
    send(held_, held_.n);
  }
}

void RxStream::loop() {
  for (;;) {
    Item item;
    {
      std::unique_lock lock(m_);
      cv_.wait(lock, [&] { return !running_ || !queue_.empty(); });
      if (!running_) {
        return;
      }
      item = std::move(queue_.front());
      queue_.pop_front();
    }
    process(item);
  }
}

v1::StreamStats RxStream::stats() const {
  v1::StreamStats s;
  s.set_stream_id(id_);
  s.set_items(items_);
  s.set_bytes(bytes_);
  s.set_wire_bytes(wire_bytes_);
  s.set_overflows(overflows_);
  s.set_dropped_messages(dropped_);
  s.set_squelch_open_items(squelch_passed_);
  s.set_squelch_opens(squelch_opens_);
  if (const double floor = squelch_floor_db_; !std::isnan(floor)) {
    s.set_squelch_noise_floor_db(floor);
  }
  std::lock_guard lock(rate_m_);
  const bool idle = host_now_ns() - window_start_ns_ > 2 * kRateWindowNs;
  s.set_items_per_second(idle ? 0.0 : rate_);
  return s;
}

} // namespace sdrstreamd
