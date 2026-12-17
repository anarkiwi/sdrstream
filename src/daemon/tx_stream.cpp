#include "sdrstreamd/tx_stream.hpp"

#include "sdrstream/common/time.hpp"
#include "sdrstream/stream_reader.hpp"
#include "sdrstream/wire/wire.hpp"
#include "sdrstreamd/device.hpp"

#include <spdlog/spdlog.h>

#include <map>
#include <set>

namespace sdrstreamd {

namespace wire = sdrstream::wire;
using sdrstream::host_now_ns;

namespace {

constexpr auto kPoll = std::chrono::milliseconds(100);
constexpr int64_t kRateWindowNs = 1000000000LL;

} // namespace

TxStream::TxStream(const v1::StreamCreate &cfg, std::vector<uint32_t> channels,
                   v1::SampleFormat host_format, TxPath *path,
                   const std::optional<SocketAccess> &ipc_access)
    : id_(cfg.stream_id()), channels_(std::move(channels)),
      wire_format_(cfg.wire_format() == v1::FORMAT_UNSPECIFIED
                       ? host_format
                       : cfg.wire_format()),
      host_format_(host_format), interleaved_(cfg.layout() == v1::INTERLEAVED),
      path_(path) {
  const auto &z = cfg.zmq();
  sdrstream::StreamReaderConfig rc;
  switch (z.socket()) {
  case v1::ZmqTransport::SOCKET_UNSPECIFIED:
  case v1::ZmqTransport::PULL:
    rc.socket = v1::ZmqTransport::PULL;
    break;
  case v1::ZmqTransport::SUB:
    rc.socket = v1::ZmqTransport::SUB;
    break;
  default:
    throw CommandError(v1::Error::INVALID_ARGUMENT,
                       "transmit streams take samples on PULL or SUB sockets");
  }
  const size_t count = interleaved_ ? 1 : channels_.size();
  rc.endpoints.assign(z.endpoints().begin(), z.endpoints().end());
  if (rc.endpoints.empty() && !z.connect()) {
    rc.endpoints.assign(count, "tcp://*:0");
  }
  if (rc.endpoints.size() != count) {
    throw CommandError(v1::Error::INVALID_ARGUMENT,
                       "stream needs " + std::to_string(count) +
                           " endpoints, got " +
                           std::to_string(rc.endpoints.size()));
  }
  rc.connect = z.connect();
  rc.tags = z.tags();
  rc.wire_format = wire_format_;
  rc.layout = interleaved_ ? v1::INTERLEAVED : v1::SEPARATE;
  rc.channels = channels_.size();
  rc.output_format = host_format_;
  rc.rcvhwm = z.hwm() > 0 ? static_cast<int>(z.hwm()) : -1;
  try {
    reader_ = std::make_unique<sdrstream::StreamReader>(rc);
  } catch (const std::exception &e) {
    throw CommandError(v1::Error::INVALID_ARGUMENT,
                       "stream " + id_ + ": " + e.what());
  }
  endpoints_ = z.connect() ? rc.endpoints : reader_->endpoints();
  if (!z.connect() && ipc_access) {
    for (const auto &ep : endpoints_) {
      const auto p = ipc_path(ep);
      if (!p.empty()) {
        set_unix_socket_access(p, ipc_access->mode, ipc_access->group);
      }
    }
  }
  window_start_ns_ = host_now_ns();
  thread_ = std::thread([this] { loop(); });
}

TxStream::~TxStream() {
  {
    std::lock_guard lock(m_);
    running_ = false;
    started_ = false;
    ++generation_;
    cv_.notify_all();
  }
  thread_.join();
  path_->flush(id_);
  path_->forget(id_);
}

uint32_t TxStream::item_size() const {
  const auto size = wire::sample_size(wire_format_);
  return static_cast<uint32_t>(interleaved_ ? size * channels_.size() : size);
}

void TxStream::start() {
  std::lock_guard lock(m_);
  started_ = true;
  cv_.notify_all();
}

void TxStream::stop() {
  {
    std::unique_lock lock(m_);
    if (!started_) {
      return;
    }
    started_ = false;
    ++generation_;
    cv_.notify_all();
    cv_.wait(lock, [&] { return !pushing_; });
  }
  path_->flush(id_);
}

bool TxStream::started() const {
  std::lock_guard lock(m_);
  return started_;
}

bool TxStream::push(TxChunk &chunk, uint64_t generation) {
  for (;;) {
    {
      std::lock_guard lock(m_);
      if (!running_ || generation_ != generation) {
        return false;
      }
      pushing_ = true;
    }
    const auto r = path_->push(chunk, kPoll);
    {
      std::lock_guard lock(m_);
      pushing_ = false;
      cv_.notify_all();
    }
    if (r == TxPath::Push::OK) {
      return true;
    }
    if (r == TxPath::Push::CLOSED) {
      return false;
    }
  }
}

bool TxStream::queue(const sdrstream::ReadResult &r,
                     const std::vector<std::vector<uint8_t>> &bufs,
                     uint64_t generation) {
  // Where chunks start, and the burst flags at those points.
  std::set<size_t> starts{0};
  std::set<size_t> sob;
  std::set<size_t> eob;
  std::map<size_t, int64_t> times;
  for (const auto &t : r.tags) {
    if (t.offset < r.offset || t.offset >= r.offset + r.n) {
      continue;
    }
    const auto rel = static_cast<size_t>(t.offset - r.offset);
    if (t.key == wire::TX_SOB) {
      starts.insert(rel);
      sob.insert(rel);
    } else if (t.key == wire::TX_EOB) {
      eob.insert(rel);
      if (rel + 1 < r.n) {
        starts.insert(rel + 1);
      }
    } else if (t.key == wire::TX_TIME) {
      try {
        times[rel] = wire::time_ns(t.value);
        starts.insert(rel);
      } catch (const std::invalid_argument &e) {
        spdlog::warn("stream {}: tx_time ignored: {}", id_, e.what());
      }
    }
  }
  const auto size = wire::sample_size(host_format_);
  for (auto it = starts.begin(); it != starts.end(); ++it) {
    const size_t a = *it;
    const size_t b = std::next(it) == starts.end() ? r.n : *std::next(it);
    TxChunk c;
    c.stream_id = id_;
    c.format = host_format_;
    c.n = b - a;
    for (const auto &buf : bufs) {
      c.data.emplace_back(reinterpret_cast<const char *>(buf.data()) + a * size,
                          c.n * size);
    }
    c.meta.sob = sob.count(a) > 0;
    c.meta.eob = eob.count(b - 1) > 0;
    if (const auto t = times.find(a); t != times.end()) {
      c.meta.time_ns = t->second;
    }
    if (!push(c, generation)) {
      return false;
    }
  }
  return true;
}

void TxStream::loop() {
  const auto size = wire::sample_size(host_format_);
  std::vector<std::vector<uint8_t>> bufs(
      channels_.size(), std::vector<uint8_t>(kChunkSamples * size));
  std::vector<void *> ptrs;
  for (auto &b : bufs) {
    ptrs.push_back(b.data());
  }
  for (;;) {
    uint64_t generation = 0;
    {
      std::unique_lock lock(m_);
      cv_.wait(lock, [&] { return !running_ || started_; });
      if (!running_) {
        return;
      }
      generation = generation_;
    }
    sdrstream::ReadResult r;
    try {
      r = reader_->recv(ptrs, kChunkSamples, kPoll);
    } catch (const std::invalid_argument &e) {
      ++malformed_;
      spdlog::warn("stream {}: {}", id_, e.what());
      continue;
    }
    if (r.n == 0) {
      continue;
    }
    received_ += r.n;
    queue(r, bufs, generation);
  }
}

v1::StreamStats TxStream::stats() const {
  const auto c = path_->counters(id_);
  v1::StreamStats s;
  s.set_stream_id(id_);
  s.set_items(c.items);
  s.set_bytes(received_ * item_size());
  s.set_underflows(c.underflows);
  s.set_late(c.late);
  s.set_bursts(c.bursts);
  s.set_dropped_messages(c.discarded + malformed_);
  std::lock_guard lock(rate_m_);
  const auto now = host_now_ns();
  if (now - window_start_ns_ >= kRateWindowNs) {
    rate_ = static_cast<double>(c.items - window_items_) * 1e9 /
            static_cast<double>(now - window_start_ns_);
    window_start_ns_ = now;
    window_items_ = c.items;
  }
  s.set_items_per_second(rate_);
  return s;
}

} // namespace sdrstreamd
