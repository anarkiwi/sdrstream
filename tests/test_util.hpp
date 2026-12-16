#pragma once

#include "sdrstream/common/yaml_proto.hpp"
#include "sdrstream/v1/sdrstream.pb.h"

#include <chrono>
#include <condition_variable>
#include <functional>
#include <mutex>
#include <optional>
#include <ostream>
#include <stdexcept>
#include <string>
#include <vector>

namespace sdrstream::test {

namespace v1 = sdrstream::v1;

constexpr auto kWait = std::chrono::seconds(10);

// A Request from YAML text.
inline v1::Request R(const std::string &yaml) {
  v1::Request r;
  yaml_text_to_message(yaml, r);
  return r;
}

// Events received by a session or watcher, in arrival order.
class Collector {
public:
  std::function<void(const v1::Event &)> sink() {
    return [this](const v1::Event &ev) { add(ev); };
  }
  std::function<void(const v1::Notice &)> notice_sink() {
    return [this](const v1::Notice &n) {
      v1::Event ev;
      *ev.mutable_notice() = n;
      add(ev);
    };
  }

  void add(const v1::Event &ev) {
    std::lock_guard lock(m_);
    events_.push_back(ev);
    cv_.notify_all();
  }

  v1::Reply reply(uint64_t id, std::chrono::milliseconds timeout = kWait) {
    std::unique_lock lock(m_);
    std::optional<v1::Reply> found;
    cv_.wait_for(lock, timeout, [&] {
      for (const auto &ev : events_) {
        if (ev.has_reply() && ev.reply().request_id() == id) {
          found = ev.reply();
          return true;
        }
      }
      return false;
    });
    if (!found) {
      throw std::runtime_error("no reply to request " + std::to_string(id));
    }
    return *found;
  }

  bool has_reply(uint64_t id) {
    std::lock_guard lock(m_);
    for (const auto &ev : events_) {
      if (ev.has_reply() && ev.reply().request_id() == id) {
        return true;
      }
    }
    return false;
  }

  std::optional<v1::Notice>
  notice(const std::function<bool(const v1::Notice &)> &pred,
         std::chrono::milliseconds timeout = kWait) {
    std::unique_lock lock(m_);
    std::optional<v1::Notice> found;
    cv_.wait_for(lock, timeout, [&] {
      for (const auto &ev : events_) {
        if (ev.has_notice() && pred(ev.notice())) {
          found = ev.notice();
          return true;
        }
      }
      return false;
    });
    return found;
  }

  std::size_t count_notices(const std::function<bool(const v1::Notice &)> &p) {
    std::lock_guard lock(m_);
    std::size_t n = 0;
    for (const auto &ev : events_) {
      n += ev.has_notice() && p(ev.notice());
    }
    return n;
  }

  // Request ids of replies, in the order they arrived.
  std::vector<uint64_t> reply_order() {
    std::lock_guard lock(m_);
    std::vector<uint64_t> out;
    for (const auto &ev : events_) {
      if (ev.has_reply()) {
        out.push_back(ev.reply().request_id());
      }
    }
    return out;
  }

private:
  std::mutex m_;
  std::condition_variable cv_;
  std::vector<v1::Event> events_;
};

// An ostream whose text other threads can wait on.
class SyncStream : public std::ostream {
public:
  SyncStream() : std::ostream(&buf_) {}
  bool wait_for_text(const std::string &text,
                     std::chrono::milliseconds timeout = kWait) {
    return buf_.wait_for_text(text, timeout);
  }
  std::string str() { return buf_.str(); }

private:
  class Buf : public std::streambuf {
  public:
    bool wait_for_text(const std::string &text,
                       std::chrono::milliseconds timeout) {
      std::unique_lock lock(m_);
      return cv_.wait_for(lock, timeout,
                          [&] { return s_.find(text) != std::string::npos; });
    }
    std::string str() {
      std::lock_guard lock(m_);
      return s_;
    }

  protected:
    int_type overflow(int_type c) override {
      if (c != traits_type::eof()) {
        char ch = static_cast<char>(c);
        xsputn(&ch, 1);
      }
      return c;
    }
    std::streamsize xsputn(const char *p, std::streamsize n) override {
      std::lock_guard lock(m_);
      s_.append(p, static_cast<std::size_t>(n));
      cv_.notify_all();
      return n;
    }

  private:
    std::mutex m_;
    std::condition_variable cv_;
    std::string s_;
  };
  Buf buf_;
};

// Position of id in order, or -1.
inline int position(const std::vector<uint64_t> &order, uint64_t id) {
  for (std::size_t i = 0; i < order.size(); ++i) {
    if (order[i] == id) {
      return static_cast<int>(i);
    }
  }
  return -1;
}

} // namespace sdrstream::test
