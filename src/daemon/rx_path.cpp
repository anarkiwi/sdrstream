#include "sdrstreamd/rx_path.hpp"

#include "sdrstream/common/time.hpp"
#include "sdrstream/wire/wire.hpp"

#include <spdlog/spdlog.h>

#include <algorithm>
#include <cmath>

namespace sdrstreamd {

namespace wire = sdrstream::wire;
using sdrstream::host_now_ns;

namespace {

constexpr int64_t kNsPerSecond = 1000000000LL;

int64_t floor_div(__int128 a, __int128 b) {
  __int128 q = a / b;
  if ((a % b != 0) && ((a < 0) != (b < 0))) {
    --q;
  }
  return static_cast<int64_t>(q);
}

const char *error_kind(RxRead::Error e) {
  switch (e) {
  case RxRead::Error::OVERFLOW:
    return "overflow";
  case RxRead::Error::LATE:
    return "late";
  case RxRead::Error::BROKEN_CHAIN:
    return "broken_chain";
  case RxRead::Error::TIMEOUT:
    return "timeout";
  default:
    return "other";
  }
}

v1::BurstError::Kind notice_kind(RxRead::Error e) {
  switch (e) {
  case RxRead::Error::OVERFLOW:
    return v1::BurstError::OVERFLOW;
  case RxRead::Error::LATE:
    return v1::BurstError::LATE;
  case RxRead::Error::BROKEN_CHAIN:
    return v1::BurstError::BROKEN_CHAIN;
  case RxRead::Error::TIMEOUT:
    return v1::BurstError::TIMEOUT;
  default:
    return v1::BurstError::OTHER;
  }
}

v1::Value double_value(double d) {
  v1::Value v;
  v.set_d(d);
  return v;
}

} // namespace

int64_t sample_index(int64_t t_ns, double rate, bool ceil) {
  const double hz = std::round(rate);
  if (hz > 0 && std::abs(rate - hz) < 1e-6) {
    const __int128 num = static_cast<__int128>(t_ns) * static_cast<int64_t>(hz);
    return ceil ? -floor_div(-num, kNsPerSecond)
                : floor_div(num + kNsPerSecond / 2, kNsPerSecond);
  }
  const long double x = static_cast<long double>(t_ns) * rate / kNsPerSecond;
  return static_cast<int64_t>(ceil ? std::ceil(x) : std::round(x));
}

std::vector<RxTag> timing_tags(uint64_t offset, int64_t time_ns,
                               const std::vector<uint32_t> &channels,
                               const std::map<uint32_t, double> &rates,
                               const std::map<uint32_t, double> &freqs) {
  std::vector<RxTag> out;
  out.push_back({offset, std::string(wire::RX_TIME), wire::time_value(time_ns),
                 std::nullopt});
  for (const auto ch : channels) {
    if (const auto it = rates.find(ch); it != rates.end()) {
      out.push_back(
          {offset, std::string(wire::RX_RATE), double_value(it->second), ch});
    }
  }
  for (const auto ch : channels) {
    if (const auto it = freqs.find(ch); it != freqs.end()) {
      out.push_back(
          {offset, std::string(wire::RX_FREQ), double_value(it->second), ch});
    }
  }
  return out;
}

v1::Value rx_error_value(const std::string &kind, int64_t time_ns) {
  v1::Value v;
  auto &items = *v.mutable_dict()->mutable_items();
  items["kind"].set_s(kind);
  items["time"] = wire::time_value(time_ns);
  return v;
}

RxPath::RxPath() : thread_([this] { loop(); }) {}

RxPath::~RxPath() { stop(); }

void RxPath::set_notice(NoticeFn fn) {
  std::lock_guard lock(m_);
  notice_ = std::move(fn);
}

void RxPath::set_lost(LostFn fn) {
  std::lock_guard lock(m_);
  lost_fn_ = std::move(fn);
}

void RxPath::set_timeouts(int64_t read_us, int64_t burst_ns) {
  std::lock_guard lock(m_);
  read_timeout_us_ = read_us;
  burst_timeout_ns_ = burst_ns;
}

void RxPath::open(RxSource *source, RxStreamer streamer) {
  std::lock_guard lock(m_);
  source_ = source;
  for (size_t i = 0; i < streamer.channels.size(); ++i) {
    const auto ch = streamer.channels[i];
    if (i < streamer.rate.size()) {
      rates_[ch] = streamer.rate[i];
    }
    if (i < streamer.freq.size()) {
      freqs_[ch] = streamer.freq[i];
    }
  }
  streamer_ = std::move(streamer);
  paused_ = false;
  armed_ = false;
  draining_ = false;
  in_burst_ = false;
  continuous_ = false;
  chain_ = false;
  outstanding_ = 0;
  need_time_ = true;
  base_.reset();
  hard_errors_ = 0;
  lost_ = false;
  cv_.notify_all();
}

void RxPath::pause() {
  std::unique_lock lock(m_);
  paused_ = true;
  cv_.notify_all();
  cv_.wait(lock, [&] { return !in_read_; });
}

void RxPath::stop() {
  {
    std::unique_lock lock(m_);
    stopping_ = true;
    paused_ = true;
    cv_.notify_all();
  }
  if (thread_.joinable() && thread_.get_id() != std::this_thread::get_id()) {
    thread_.join();
  }
}

void RxPath::on_command(v1::StreamCommand::Mode mode) {
  std::lock_guard lock(m_);
  switch (mode) {
  case v1::StreamCommand::STOP:
    draining_ = armed_;
    continuous_ = false;
    chain_ = false;
    outstanding_ = 0;
    break;
  case v1::StreamCommand::START_CONTINUOUS:
    continuous_ = true;
    break;
  case v1::StreamCommand::NUM_SAMPS_AND_DONE:
    outstanding_ += chain_ ? 0 : 1;
    chain_ = false;
    break;
  case v1::StreamCommand::NUM_SAMPS_AND_MORE:
    outstanding_ += chain_ ? 0 : 1;
    chain_ = true;
    break;
  default:
    chain_ = false;
    break;
  }
  if (mode != v1::StreamCommand::STOP) {
    armed_ = true;
    draining_ = false;
  }
  signal_idle();
  cv_.notify_all();
}

bool RxPath::idle() const {
  return paused_ || !source_ || !armed_ || draining_ ||
         (!continuous_ && outstanding_ == 0 && !in_burst_);
}

void RxPath::signal_idle() {
  if (idle() && !last_idle_) {
    auto chunk = new_chunk(0);
    chunk->time_ns = next_time_ns_;
    chunk->rate = rates_;
    chunk->freq = freqs_;
    emit(chunk);
  }
}

void RxPath::enqueue(Pending p) {
  std::lock_guard lock(m_);
  pending_.push_back(std::move(p));
  cv_.notify_all();
}

void RxPath::set_rate(uint32_t channel, double rate,
                      std::optional<int64_t> at) {
  Pending p;
  p.kind = Pending::Kind::RATE;
  p.at = at;
  p.channel = channel;
  p.value = rate;
  enqueue(std::move(p));
}

void RxPath::set_freq(uint32_t channel, double freq,
                      std::optional<int64_t> at) {
  Pending p;
  p.kind = Pending::Kind::FREQ;
  p.at = at;
  p.channel = channel;
  p.value = freq;
  enqueue(std::move(p));
}

void RxPath::add_tags(const std::vector<v1::Tag> &tags,
                      std::optional<int64_t> at) {
  if (tags.empty()) {
    return;
  }
  Pending p;
  p.kind = Pending::Kind::TAGS;
  p.at = at;
  p.tags = tags;
  enqueue(std::move(p));
}

void RxPath::mark(uint64_t marker) {
  Pending p;
  p.kind = Pending::Kind::MARKER;
  p.marker = marker;
  enqueue(std::move(p));
}

void RxPath::attach(std::shared_ptr<RxSink> sink) {
  std::lock_guard lock(m_);
  sinks_.push_back(std::move(sink));
}

void RxPath::detach(const std::string &sink_id) {
  std::lock_guard lock(m_);
  std::erase_if(sinks_, [&](const auto &s) { return s->sink_id() == sink_id; });
}

std::vector<std::string> RxPath::sink_ids() const {
  std::lock_guard lock(m_);
  std::vector<std::string> out;
  for (const auto &s : sinks_) {
    out.push_back(s->sink_id());
  }
  return out;
}

uint64_t RxPath::offset() const {
  std::lock_guard lock(m_);
  return offset_;
}

RxStreamer RxPath::streamer() const {
  std::lock_guard lock(m_);
  return streamer_;
}

bool RxPath::reading() const {
  std::lock_guard lock(m_);
  return armed_ && !paused_ && source_;
}

double RxPath::rate() const {
  if (streamer_.channels.empty()) {
    return 0;
  }
  const auto it = rates_.find(streamer_.channels.front());
  return it == rates_.end() ? 0 : it->second;
}

bool RxPath::untimed_pending() const {
  return std::any_of(pending_.begin(), pending_.end(),
                     [](const Pending &p) { return !p.at; });
}

std::shared_ptr<RxChunk> RxPath::new_chunk(size_t items) const {
  auto c = std::make_shared<RxChunk>();
  c->offset = offset_;
  c->format = streamer_.format;
  c->channels = streamer_.channels;
  c->data.resize(streamer_.channels.size());
  const auto size = wire::sample_size(streamer_.format);
  for (auto &d : c->data) {
    d.resize(items * size);
  }
  return c;
}

void RxPath::emit(const std::shared_ptr<RxChunk> &chunk) {
  std::stable_sort(
      chunk->tags.begin(), chunk->tags.end(),
      [](const RxTag &a, const RxTag &b) { return a.offset < b.offset; });
  chunk->idle = idle();
  last_idle_ = chunk->idle;
  const RxChunkPtr out = chunk;
  for (const auto &s : sinks_) {
    s->offer(out);
  }
}

std::vector<RxPath::Due> RxPath::take_due(size_t n, int64_t idx0) {
  std::vector<Due> due;
  const double r = rate();
  for (auto it = pending_.begin(); it != pending_.end();) {
    std::optional<uint64_t> at;
    if (!it->at) {
      at = offset_;
    } else if (n > 0 && r > 0) {
      const int64_t k = sample_index(*it->at, r, true) - idx0;
      if (k < static_cast<int64_t>(n)) {
        at = offset_ + static_cast<uint64_t>(std::max<int64_t>(k, 0));
      }
    }
    if (at) {
      due.push_back({*at, std::move(*it)});
      it = pending_.erase(it);
    } else {
      ++it;
    }
  }
  std::stable_sort(due.begin(), due.end(), [](const Due &a, const Due &b) {
    return a.offset < b.offset;
  });
  return due;
}

void RxPath::apply(const Due &d, bool tag, std::vector<RxTag> &tags) {
  const auto &e = d.entry;
  switch (e.kind) {
  case Pending::Kind::RATE:
    rates_[e.channel] = e.value;
    if (tag) {
      tags.push_back({d.offset, std::string(wire::RX_RATE),
                      double_value(e.value), e.channel});
    }
    break;
  case Pending::Kind::FREQ:
    freqs_[e.channel] = e.value;
    if (tag) {
      tags.push_back({d.offset, std::string(wire::RX_FREQ),
                      double_value(e.value), e.channel});
    }
    break;
  case Pending::Kind::TAGS:
    for (const auto &t : e.tags) {
      tags.push_back({d.offset, t.key(), t.value(), std::nullopt});
    }
    break;
  case Pending::Kind::MARKER: {
    v1::Value v;
    v.set_u(e.marker);
    tags.push_back({d.offset, std::string(wire::MARKER), v, std::nullopt});
    break;
  }
  }
}

void RxPath::flush_untimed() {
  if (!untimed_pending()) {
    return;
  }
  auto chunk = new_chunk(0);
  for (const auto &d : take_due(0, 0)) {
    const bool value = d.entry.kind == Pending::Kind::RATE ||
                       d.entry.kind == Pending::Kind::FREQ;
    apply(d, !(value && need_time_), chunk->tags);
  }
  chunk->time_ns = next_time_ns_;
  chunk->rate = rates_;
  chunk->freq = freqs_;
  if (!chunk->tags.empty()) {
    emit(chunk);
  }
}

void RxPath::on_data(const RxRead &r, const std::shared_ptr<RxChunk> &chunk) {
  const auto now = host_now_ns();
  const double rt = rate();
  const auto duration_ns = [&](size_t n) {
    return rt > 0 ? static_cast<int64_t>(static_cast<double>(n) * 1e9 / rt) : 0;
  };
  const int64_t t0 = r.has_time ? r.time_ns : now - duration_ns(r.n);
  const int64_t idx0 = sample_index(t0, rt, false);
  bool timing = need_time_ || !base_;
  if (!timing && r.has_time) {
    const double elapsed = static_cast<double>(t0 - base_->first) * rt / 1e9 -
                           static_cast<double>(offset_ - base_->second);
    timing = rt <= 0 || std::abs(elapsed) >= 0.5;
  }
  const auto due = take_due(r.n, idx0);
  for (const auto &d : due) {
    timing |= d.offset == offset_ && d.entry.kind == Pending::Kind::RATE;
  }
  chunk->n = r.n;
  for (auto &d : chunk->data) {
    d.resize(r.n * wire::sample_size(chunk->format));
  }
  std::vector<RxTag> tags;
  for (const auto &d : due) {
    if (d.offset == offset_) {
      const bool value = d.entry.kind == Pending::Kind::RATE ||
                         d.entry.kind == Pending::Kind::FREQ;
      apply(d, !(value && timing), tags);
    }
  }
  if (timing) {
    auto t = timing_tags(offset_, t0, streamer_.channels, rates_, freqs_);
    tags.insert(tags.begin(), t.begin(), t.end());
    base_ = {t0, offset_};
  }
  chunk->time_ns = t0;
  chunk->rate = rates_;
  chunk->freq = freqs_;
  bool rate_later = false;
  for (const auto &d : due) {
    if (d.offset != offset_) {
      rate_later |= d.entry.kind == Pending::Kind::RATE;
      apply(d, true, tags);
    }
  }
  if (r.end_burst) {
    v1::Value eob;
    eob.set_b(true);
    tags.push_back(
        {offset_ + r.n - 1, std::string(wire::RX_EOB), eob, std::nullopt});
  }
  in_burst_ = !r.end_burst;
  if (r.end_burst) {
    outstanding_ = std::max(outstanding_ - 1, 0);
  }
  need_time_ = r.end_burst || rate_later;
  next_time_ns_ = t0 + duration_ns(r.n);
  last_data_ns_ = now;
  chunk->tags = std::move(tags);
  emit(chunk);
  offset_ += r.n;
}

void RxPath::on_error(std::unique_lock<std::mutex> &lock, const RxRead &r) {
  const auto kind = error_kind(r.error);
  const int64_t t = r.has_time ? r.time_ns : next_time_ns_;
  auto chunk = new_chunk(0);
  for (const auto &d : take_due(0, 0)) {
    apply(d, true, chunk->tags);
  }
  chunk->tags.insert(chunk->tags.begin(),
                     {offset_, std::string(wire::RX_ERROR),
                      rx_error_value(kind, t), std::nullopt});
  chunk->time_ns = t;
  chunk->rate = rates_;
  chunk->freq = freqs_;
  if (r.error == RxRead::Error::LATE || r.error == RxRead::Error::TIMEOUT ||
      r.error == RxRead::Error::BROKEN_CHAIN) {
    outstanding_ = std::max(outstanding_ - 1, 0);
  }
  if (r.error == RxRead::Error::BROKEN_CHAIN) {
    chain_ = false;
  }
  need_time_ = true;
  in_burst_ = false;
  emit(chunk);
  v1::Notice n;
  n.set_host_time_ns(host_now_ns());
  if (r.has_time) {
    n.set_device_time_ns(r.time_ns);
  }
  auto *be = n.mutable_burst_error();
  be->set_kind(notice_kind(r.error));
  be->set_direction(v1::RX);
  for (const auto ch : streamer_.channels) {
    be->add_channels(ch);
  }
  be->set_count(1);
  auto notice = notice_;
  spdlog::debug("rx error {} at offset {}{}", kind, offset_,
                r.message.empty() ? "" : ": " + r.message);
  lock.unlock();
  if (notice) {
    notice(std::move(n));
  }
  lock.lock();
}

void RxPath::on_idle() {
  if (draining_) {
    armed_ = false;
    draining_ = false;
    in_burst_ = false;
    need_time_ = true;
  }
  flush_untimed();
}

void RxPath::loop() {
  std::unique_lock lock(m_);
  while (!stopping_) {
    if (paused_ || !source_ || !armed_ || lost_) {
      flush_untimed();
      cv_.wait(lock, [&] {
        return stopping_ || (!paused_ && source_ && armed_ && !lost_) ||
               untimed_pending();
      });
      continue;
    }
    auto *source = source_;
    auto chunk = new_chunk(streamer_.mtu);
    std::vector<void *> buffs;
    for (auto &d : chunk->data) {
      buffs.push_back(d.data());
    }
    const auto max = streamer_.mtu;
    const auto timeout = read_timeout_us_;
    in_read_ = true;
    lock.unlock();
    RxRead r;
    try {
      r = source->read(buffs.data(), max, timeout);
    } catch (const std::exception &e) {
      r.error = RxRead::Error::OTHER;
      r.message = e.what();
    }
    lock.lock();
    in_read_ = false;
    cv_.notify_all();
    if (r.error == RxRead::Error::NONE && r.n > 0) {
      on_data(r, chunk);
    } else if (r.error == RxRead::Error::NONE ||
               r.error == RxRead::Error::TIMEOUT) {
      if (in_burst_ && !draining_ &&
          host_now_ns() - last_data_ns_ > burst_timeout_ns_) {
        r.error = RxRead::Error::TIMEOUT;
        r.has_time = false;
        on_error(lock, r);
      } else {
        on_idle();
      }
    } else {
      on_error(lock, r);
    }
    hard_errors_ = r.error == RxRead::Error::OTHER ? hard_errors_ + 1
                   : r.n > 0                       ? 0
                                                   : hard_errors_;
    if (hard_errors_ >= kLostAfter && !lost_) {
      lost_ = true;
      auto fn = lost_fn_;
      spdlog::warn("rx: device lost after {} read errors: {}", hard_errors_,
                   r.message);
      lock.unlock();
      if (fn) {
        fn(r.message);
      }
      lock.lock();
    }
  }
}

} // namespace sdrstreamd
