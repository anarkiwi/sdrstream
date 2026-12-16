#include "sdrstreamd/scheduler.hpp"

#include "sdrstream/common/time.hpp"

#include <spdlog/spdlog.h>

#include <algorithm>
#include <chrono>

namespace sdrstreamd {

namespace {
// Upper bound on one timer wait, so a step of the realtime clock is
// noticed promptly.
constexpr auto kMaxWait = std::chrono::milliseconds(200);
} // namespace

Scheduler::Scheduler() : thread_([this] { loop(); }) {}

Scheduler::~Scheduler() { stop(); }

uint64_t Scheduler::add(Entry entry) {
  std::unique_lock lock(m_);
  if (stopping_) {
    lock.unlock();
    if (entry.cancel) {
      entry.cancel("server shutting down");
    }
    return 0;
  }
  const auto token = next_token_++;
  queue_.emplace(entry.deadline_ns, token);
  slots_.emplace(token, Slot{std::move(entry), false});
  cv_.notify_all();
  return token;
}

void Scheduler::complete(uint64_t token) {
  {
    std::lock_guard lock(m_);
    slots_.erase(token);
  }
  changed();
}

void Scheduler::changed() {
  std::function<void()> fn;
  {
    std::lock_guard lock(m_);
    fn = on_change_;
    changed_cv_.notify_all();
  }
  if (fn) {
    fn();
  }
}

std::size_t Scheduler::cancel_if(const Match &match,
                                 const std::string &reason) {
  std::vector<Entry> cancelled;
  {
    std::lock_guard lock(m_);
    for (auto it = slots_.begin(); it != slots_.end();) {
      if (!it->second.fired && match(it->second.entry)) {
        queue_.erase({it->second.entry.deadline_ns, it->first});
        cancelled.push_back(std::move(it->second.entry));
        it = slots_.erase(it);
      } else {
        ++it;
      }
    }
  }
  for (auto &e : cancelled) {
    if (e.cancel) {
      e.cancel(reason);
    }
  }
  if (!cancelled.empty()) {
    changed();
  }
  return cancelled.size();
}

bool Scheduler::any(const Match &match) const {
  std::lock_guard lock(m_);
  return std::any_of(slots_.begin(), slots_.end(),
                     [&](const auto &s) { return match(s.second.entry); });
}

void Scheduler::wait_none(const Match &match) {
  std::unique_lock lock(m_);
  changed_cv_.wait(lock, [&] {
    return std::none_of(slots_.begin(), slots_.end(),
                        [&](const auto &s) { return match(s.second.entry); });
  });
}

std::vector<v1::PendingCommand> Scheduler::list() const {
  std::lock_guard lock(m_);
  std::vector<v1::PendingCommand> out;
  for (const auto &[deadline, token] : queue_) {
    const auto &e = slots_.at(token).entry;
    v1::PendingCommand p;
    p.set_request_id(e.request_id);
    p.set_session(e.session);
    *p.mutable_at() = e.at;
    p.set_summary(e.summary);
    out.push_back(std::move(p));
  }
  return out;
}

std::size_t Scheduler::pending() const {
  std::lock_guard lock(m_);
  return queue_.size();
}

void Scheduler::set_on_change(std::function<void()> fn) {
  std::lock_guard lock(m_);
  on_change_ = std::move(fn);
}

void Scheduler::stop() {
  {
    std::lock_guard lock(m_);
    if (stopping_) {
      return;
    }
    stopping_ = true;
    cv_.notify_all();
  }
  thread_.join();
  cancel_if([](const Entry &) { return true; }, "server shutting down");
}

void Scheduler::loop() {
  std::unique_lock lock(m_);
  while (!stopping_) {
    if (queue_.empty()) {
      cv_.wait(lock);
      continue;
    }
    const auto [deadline, token] = *queue_.begin();
    const auto now = sdrstream::host_now_ns();
    if (deadline > now) {
      const auto wait = std::min<std::chrono::nanoseconds>(
          std::chrono::nanoseconds(deadline - now), kMaxWait);
      cv_.wait_for(lock, wait);
      continue;
    }
    queue_.erase(queue_.begin());
    auto &slot = slots_.at(token);
    slot.fired = true;
    auto fire = slot.entry.fire;
    lock.unlock();
    try {
      fire(token);
    } catch (const std::exception &e) {
      spdlog::error("scheduled command failed to fire: {}", e.what());
      complete(token);
    }
    lock.lock();
  }
}

} // namespace sdrstreamd
