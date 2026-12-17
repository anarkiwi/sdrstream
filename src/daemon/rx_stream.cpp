#include "sdrstreamd/rx_stream.hpp"

#include "sdrstream/common/time.hpp"
#include "sdrstream/wire/wire.hpp"
#include "sdrstreamd/device.hpp"

#include <zmq.hpp>

#include <algorithm>
#include <utility>

namespace sdrstreamd {

namespace wire = sdrstream::wire;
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

} // namespace

RxStream::RxStream(const v1::StreamCreate &cfg, std::vector<uint32_t> channels,
                   v1::SampleFormat host_format, uint64_t base_offset,
                   const std::optional<SocketAccess> &ipc_access)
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

RxStream::Out RxStream::convert(const Item &item) const {
  const auto &c = *item.chunk;
  Out out;
  out.offset = c.offset - base_;
  out.n = c.n;
  const size_t endpoints = sockets_.size();
  out.bytes.resize(endpoints);
  out.tags.resize(endpoints);
  const auto host_size = wire::sample_size(c.format);
  const auto wire_size = wire::sample_size(wire_format_);
  std::vector<std::string> converted;
  for (const auto ch : channels_) {
    const auto it = std::find(c.channels.begin(), c.channels.end(), ch);
    std::string buf(c.n * wire_size, '\0');
    if (it != c.channels.end() && c.n > 0) {
      const auto &src = c.data[static_cast<size_t>(it - c.channels.begin())];
      if (src.size() >= c.n * host_size) {
        wire::convert(c.format, src.data(), wire_format_, buf.data(), c.n);
      }
    }
    converted.push_back(std::move(buf));
  }
  if (interleaved_) {
    std::vector<const void *> ptrs;
    for (const auto &b : converted) {
      ptrs.push_back(b.data());
    }
    out.bytes[0].resize(c.n * wire_size * channels_.size());
    if (c.n > 0) {
      wire::interleave(ptrs, wire_size, out.bytes[0].data(), c.n);
    }
  } else {
    out.bytes = std::move(converted);
  }
  for (size_t e = 0; e < endpoints; ++e) {
    for (const auto *list : {&c.tags, &item.extra}) {
      for (const auto &t : *list) {
        if (wanted(t, e)) {
          auto copy = t;
          copy.offset -= base_;
          out.tags[e].push_back(std::move(copy));
        }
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
  if (!item.chunk) {
    if (held_.n > 0) {
      send(held_, held_.n);
    }
    return;
  }
  append(convert(item));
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
  std::lock_guard lock(rate_m_);
  const bool idle = host_now_ns() - window_start_ns_ > 2 * kRateWindowNs;
  s.set_items_per_second(idle ? 0.0 : rate_);
  return s;
}

} // namespace sdrstreamd
