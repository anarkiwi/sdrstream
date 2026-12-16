#include "sdrstreamd/event_bus.hpp"

#include "sdrstream/common/time.hpp"

#include <vector>

namespace sdrstreamd {

uint64_t EventBus::subscribe(Filter filter, Sink sink) {
  std::lock_guard lock(m_);
  const auto id = next_id_++;
  subs_[id] = std::make_shared<Subscriber>(
      Subscriber{std::move(filter), std::move(sink)});
  return id;
}

void EventBus::unsubscribe(uint64_t id) {
  std::lock_guard lock(m_);
  subs_.erase(id);
}

void EventBus::publish(v1::Notice notice, const std::string &origin) {
  if (notice.host_time_ns() == 0) {
    notice.set_host_time_ns(sdrstream::host_now_ns());
  }
  std::vector<std::shared_ptr<Subscriber>> subs;
  {
    std::lock_guard lock(m_);
    for (const auto &[id, s] : subs_) {
      subs.push_back(s);
    }
  }
  for (const auto &s : subs) {
    if (!s->filter || s->filter(notice, origin)) {
      s->sink(notice);
    }
  }
}

} // namespace sdrstreamd
