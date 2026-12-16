#pragma once

#include "sdrstream/v1/sdrstream.pb.h"

#include <condition_variable>
#include <cstdint>
#include <functional>
#include <map>
#include <mutex>
#include <set>
#include <string>
#include <thread>
#include <vector>

namespace sdrstreamd {

namespace v1 = sdrstream::v1;

// Runs commands at host realtime deadlines. An entry is outstanding from
// add() until complete() (after it fired) or until it is cancelled; fire
// must arrange for complete(token) to be called once the command has run.
class Scheduler {
public:
  struct Entry {
    uint64_t request_id = 0;
    // Enclosing sequence request ids, innermost last.
    std::vector<uint64_t> groups;
    std::string session;
    std::string radio_id;
    // The global acceptance order of the request.
    uint64_t seq = 0;
    v1::Timing at;
    std::string summary;
    int64_t deadline_ns = 0;
    std::function<void(uint64_t token)> fire;
    std::function<void(const std::string &reason)> cancel;
  };
  using Match = std::function<bool(const Entry &)>;

  Scheduler();
  ~Scheduler();
  Scheduler(const Scheduler &) = delete;
  Scheduler &operator=(const Scheduler &) = delete;

  uint64_t add(Entry entry);
  void complete(uint64_t token);
  // Cancel entries matching that have not fired; returns how many.
  std::size_t cancel_if(const Match &match, const std::string &reason);
  bool any(const Match &match) const;
  // Block until no outstanding entry matches.
  void wait_none(const Match &match);
  std::vector<v1::PendingCommand> list() const;
  std::size_t pending() const;
  // Called (without locks held) after an entry completes or is cancelled.
  void set_on_change(std::function<void()> fn);
  // Cancel everything pending and stop the timer thread.
  void stop();

private:
  struct Slot {
    Entry entry;
    bool fired = false;
  };
  void loop();
  void changed();

  mutable std::mutex m_;
  std::condition_variable cv_;
  std::condition_variable changed_cv_;
  std::map<uint64_t, Slot> slots_;
  std::set<std::pair<int64_t, uint64_t>> queue_;
  uint64_t next_token_ = 1;
  bool stopping_ = false;
  std::function<void()> on_change_;
  std::thread thread_;
};

} // namespace sdrstreamd
