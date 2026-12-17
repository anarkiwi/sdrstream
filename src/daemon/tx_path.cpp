#include "sdrstreamd/tx_path.hpp"

#include "sdrstream/common/time.hpp"
#include "sdrstream/wire/wire.hpp"

#include <spdlog/spdlog.h>

#include <algorithm>

namespace sdrstreamd {

namespace wire = sdrstream::wire;
using sdrstream::host_now_ns;

namespace {

v1::BurstError::Kind error_kind(TxStatus::Kind k) {
  switch (k) {
  case TxStatus::Kind::UNDERFLOW:
    return v1::BurstError::UNDERFLOW;
  case TxStatus::Kind::LATE:
    return v1::BurstError::LATE;
  case TxStatus::Kind::SEQUENCE:
    return v1::BurstError::SEQUENCE;
  default:
    return v1::BurstError::OTHER;
  }
}

} // namespace

TxPath::TxPath() = default;

TxPath::~TxPath() { stop(); }

void TxPath::set_notice(NoticeFn fn) {
  std::lock_guard lock(m_);
  notice_ = std::move(fn);
}

void TxPath::set_lost(LostFn fn) {
  std::lock_guard lock(m_);
  lost_fn_ = std::move(fn);
}

void TxPath::set_timeout(int64_t us) {
  std::lock_guard lock(m_);
  timeout_us_ = us;
}

void TxPath::start_threads() {
  if (!writer_.joinable()) {
    writer_ = std::thread([this] { writer_loop(); });
    status_ = std::thread([this] { status_loop(); });
  }
}

void TxPath::open(TxTarget *target, TxStreamer streamer) {
  std::lock_guard lock(m_);
  if (stopping_) {
    return;
  }
  target_ = target;
  streamer_ = std::move(streamer);
  paused_ = false;
  lost_ = false;
  hard_errors_ = 0;
  open_burst_.reset();
  end_pending_ = false;
  start_threads();
  cv_.notify_all();
}

void TxPath::pause() {
  std::unique_lock lock(m_);
  paused_ = true;
  cv_.notify_all();
  cv_.wait(lock, [&] { return !in_write_ && !in_status_; });
}

void TxPath::stop() {
  {
    std::lock_guard lock(m_);
    stopping_ = true;
    paused_ = true;
    queue_.clear();
    cv_.notify_all();
  }
  for (auto *t : {&writer_, &status_}) {
    if (t->joinable() && t->get_id() != std::this_thread::get_id()) {
      t->join();
    }
  }
}

bool TxPath::usable() const { return !paused_ && target_ && !lost_; }

TxPath::Push TxPath::push(TxChunk &chunk, std::chrono::milliseconds timeout) {
  std::unique_lock lock(m_);
  const bool room = cv_.wait_for(
      lock, timeout, [&] { return stopping_ || queue_.size() < kQueueDepth; });
  if (stopping_) {
    return Push::CLOSED;
  }
  if (!room) {
    return Push::FULL;
  }
  queue_.push_back(std::move(chunk));
  cv_.notify_all();
  return Push::OK;
}

void TxPath::flush(const std::string &stream_id) {
  std::lock_guard lock(m_);
  ++flushes_[stream_id];
  const auto before = queue_.size();
  std::erase_if(queue_,
                [&](const TxChunk &c) { return c.stream_id == stream_id; });
  counters_[stream_id].discarded += before - queue_.size();
  if (open_burst_ == stream_id || writing_ == stream_id) {
    end_pending_ = true;
  }
  cv_.notify_all();
}

TxStreamer TxPath::streamer() const {
  std::lock_guard lock(m_);
  return streamer_;
}

bool TxPath::is_open() const {
  std::lock_guard lock(m_);
  return target_ && !paused_;
}

TxCounters TxPath::counters(const std::string &stream_id) const {
  std::lock_guard lock(m_);
  const auto it = counters_.find(stream_id);
  return it == counters_.end() ? TxCounters{} : it->second;
}

void TxPath::forget(const std::string &stream_id) {
  std::lock_guard lock(m_);
  counters_.erase(stream_id);
  flushes_.erase(stream_id);
}

void TxPath::publish(std::unique_lock<std::mutex> &lock, v1::Notice n) {
  auto fn = notice_;
  lock.unlock();
  if (fn) {
    fn(std::move(n));
  }
  lock.lock();
}

void TxPath::writer_loop() {
  std::unique_lock lock(m_);
  while (!stopping_) {
    if (!usable() || (!end_pending_ && queue_.empty())) {
      cv_.wait(lock, [&] {
        return stopping_ || (usable() && (end_pending_ || !queue_.empty()));
      });
      continue;
    }
    if (end_pending_) {
      end_burst(lock);
      continue;
    }
    TxChunk chunk = std::move(queue_.front());
    queue_.pop_front();
    cv_.notify_all();
    write_chunk(lock, chunk);
  }
}

void TxPath::end_burst(std::unique_lock<std::mutex> &lock) {
  end_pending_ = false;
  if (!open_burst_) {
    return;
  }
  auto *target = target_;
  const auto timeout = timeout_us_;
  const std::string zero(64, '\0');
  const std::vector<const void *> ptrs(
      std::max<size_t>(1, streamer_.channels.size()), zero.data());
  TxMeta meta;
  meta.eob = true;
  in_write_ = true;
  lock.unlock();
  try {
    target->write(ptrs.data(), 0, meta, timeout);
  } catch (const std::exception &e) {
    spdlog::warn("tx: ending a burst failed: {}", e.what());
  }
  lock.lock();
  in_write_ = false;
  open_burst_.reset();
  cv_.notify_all();
}

void TxPath::write_chunk(std::unique_lock<std::mutex> &lock,
                         const TxChunk &chunk) {
  const auto &id = chunk.stream_id;
  const auto generation = flushes_[id];
  current_ = id;
  const auto format = streamer_.format;
  const size_t channels = streamer_.channels.size();
  if (chunk.data.size() != channels) {
    ++counters_[id].discarded;
    return;
  }
  // The chunk's samples in the streamer's format.
  std::vector<std::string> converted;
  const auto *data = &chunk.data;
  if (chunk.format != format && chunk.n > 0) {
    for (const auto &d : chunk.data) {
      std::string out(chunk.n * wire::sample_size(format), '\0');
      wire::convert(chunk.format, d.data(), format, out.data(), chunk.n);
      converted.push_back(std::move(out));
    }
    data = &converted;
  }
  const auto size = wire::sample_size(format);
  const std::string zero(64, '\0');
  std::vector<const void *> ptrs(channels);
  size_t done = 0;
  bool first = true;
  writing_ = id;
  for (;;) {
    if (stopping_ || !usable() || flushes_[id] != generation) {
      ++counters_[id].discarded;
      break;
    }
    TxMeta meta;
    meta.sob = chunk.meta.sob && first;
    meta.time_ns = first ? chunk.meta.time_ns : std::nullopt;
    meta.eob = chunk.meta.eob;
    for (size_t c = 0; c < channels; ++c) {
      ptrs[c] = chunk.n > 0 ? (*data)[c].data() + done * size : zero.data();
    }
    auto *target = target_;
    const auto timeout = timeout_us_;
    in_write_ = true;
    lock.unlock();
    TxWrite w;
    try {
      w = target->write(ptrs.data(), chunk.n - done, meta, timeout);
    } catch (const std::exception &e) {
      w.error = TxWrite::Error::OTHER;
      w.message = e.what();
    }
    lock.lock();
    in_write_ = false;
    cv_.notify_all();
    w.n = std::min(w.n, chunk.n - done);
    done += w.n;
    counters_[id].items += w.n;
    if (w.n > 0 || (chunk.n == 0 && w.error == TxWrite::Error::NONE)) {
      first = false;
      hard_errors_ = 0;
      open_burst_ = id;
    }
    if (w.error == TxWrite::Error::OTHER || w.error == TxWrite::Error::LATE) {
      ++counters_[id].discarded;
      on_write_error(lock, w, id);
      break;
    }
    if (w.error == TxWrite::Error::UNDERFLOW) {
      on_write_error(lock, w, id);
    }
    if (done >= chunk.n && !first) {
      if (chunk.meta.eob) {
        open_burst_.reset();
      }
      break;
    }
  }
  writing_.reset();
  cv_.notify_all();
}

void TxPath::on_write_error(std::unique_lock<std::mutex> &lock,
                            const TxWrite &w, const std::string &stream_id) {
  TxStatus s;
  s.message = w.message;
  switch (w.error) {
  case TxWrite::Error::LATE:
    s.kind = TxStatus::Kind::LATE;
    break;
  case TxWrite::Error::UNDERFLOW:
    s.kind = TxStatus::Kind::UNDERFLOW;
    break;
  default:
    s.kind = TxStatus::Kind::OTHER;
    break;
  }
  current_ = stream_id;
  on_status(lock, s);
  if (w.error != TxWrite::Error::OTHER) {
    return;
  }
  ++hard_errors_;
  spdlog::warn("tx: write failed: {}", w.message);
  if (hard_errors_ >= kLostAfter && !lost_) {
    lost_ = true;
    auto fn = lost_fn_;
    spdlog::warn("tx: device lost after {} write errors: {}", hard_errors_,
                 w.message);
    lock.unlock();
    if (fn) {
      fn(w.message);
    }
    lock.lock();
  }
}

void TxPath::on_status(std::unique_lock<std::mutex> &lock, const TxStatus &s) {
  auto &c = counters_[current_];
  v1::Notice n;
  n.set_host_time_ns(host_now_ns());
  if (s.has_time) {
    n.set_device_time_ns(s.time_ns);
  }
  n.set_stream_id(current_);
  if (s.kind == TxStatus::Kind::ACK) {
    ++c.bursts;
    auto *ack = n.mutable_burst_ack();
    ack->set_direction(v1::TX);
    for (const auto ch : streamer_.channels) {
      ack->add_channels(ch);
    }
  } else {
    if (s.kind == TxStatus::Kind::UNDERFLOW) {
      ++c.underflows;
    } else if (s.kind == TxStatus::Kind::LATE) {
      ++c.late;
    }
    auto *be = n.mutable_burst_error();
    be->set_kind(error_kind(s.kind));
    be->set_direction(v1::TX);
    for (const auto ch : streamer_.channels) {
      be->add_channels(ch);
    }
    be->set_count(1);
    spdlog::debug("tx error {} on stream {}{}",
                  v1::BurstError::Kind_Name(be->kind()), current_,
                  s.message.empty() ? "" : ": " + s.message);
  }
  publish(lock, std::move(n));
}

void TxPath::status_loop() {
  std::unique_lock lock(m_);
  while (!stopping_) {
    if (!usable()) {
      cv_.wait(lock, [&] { return stopping_ || usable(); });
      continue;
    }
    auto *target = target_;
    const auto timeout = timeout_us_;
    in_status_ = true;
    lock.unlock();
    TxStatus s;
    try {
      s = target->status(timeout);
    } catch (const std::exception &e) {
      s.kind = TxStatus::Kind::UNSUPPORTED;
      s.message = e.what();
    }
    lock.lock();
    in_status_ = false;
    cv_.notify_all();
    if (s.kind == TxStatus::Kind::UNSUPPORTED) {
      cv_.wait_for(lock, std::chrono::microseconds(timeout),
                   [&] { return stopping_ || !usable(); });
      continue;
    }
    if (s.kind != TxStatus::Kind::NONE) {
      on_status(lock, s);
    }
  }
}

} // namespace sdrstreamd
