#pragma once

#include "sdrstream/v1/sdrstream.pb.h"

#include <cstdint>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>

namespace sdrstreamd {

namespace v1 = sdrstream::v1;

// Fans notices out to sessions and watchers. A notice may have an origin
// session (the one whose request caused it).
class EventBus {
public:
  using Filter =
      std::function<bool(const v1::Notice &, const std::string &origin)>;
  using Sink = std::function<void(const v1::Notice &)>;

  uint64_t subscribe(Filter filter, Sink sink);
  void unsubscribe(uint64_t id);
  void publish(v1::Notice notice, const std::string &origin = {});

private:
  struct Subscriber {
    Filter filter;
    Sink sink;
  };
  std::mutex m_;
  uint64_t next_id_ = 1;
  std::map<uint64_t, std::shared_ptr<Subscriber>> subs_;
};

} // namespace sdrstreamd
