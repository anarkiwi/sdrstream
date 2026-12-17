#pragma once

#include "sdrstream/wire/wire.hpp"

#include <zmq.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <complex>
#include <condition_variable>
#include <functional>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

namespace sdrstream::test {

namespace v1 = sdrstream::v1;

// One decoded zeromq message of a data stream.
struct RxMessage {
  uint64_t offset = 0;
  size_t n = 0;
  std::string items;
  std::vector<wire::Tag> tags;
};

// Connects a SUB or PULL socket to a data stream endpoint and decodes what
// arrives on a thread of its own.
class RxCollector {
public:
  RxCollector(std::string endpoint, size_t item_size, bool tags = true,
              int type = ZMQ_PULL, const v1::Compression &compression = {})
      : item_size_(item_size), tags_(tags), codec_(compression),
        socket_(ctx_, type) {
    const auto wildcard = endpoint.find("0.0.0.0");
    if (wildcard != std::string::npos) {
      endpoint.replace(wildcard, 7, "127.0.0.1");
    }
    socket_.set(zmq::sockopt::rcvtimeo, 20);
    if (type == ZMQ_SUB) {
      socket_.set(zmq::sockopt::subscribe, "");
    }
    socket_.connect(endpoint);
    thread_ = std::thread([this] { loop(); });
  }
  ~RxCollector() {
    stop_ = true;
    thread_.join();
  }
  RxCollector(const RxCollector &) = delete;
  RxCollector &operator=(const RxCollector &) = delete;

  // Wait until pred holds over the messages so far.
  bool wait(const std::function<bool(const std::vector<RxMessage> &)> &pred,
            std::chrono::milliseconds timeout = std::chrono::seconds(10)) {
    std::unique_lock lock(m_);
    return cv_.wait_for(lock, timeout, [&] { return pred(msgs_); });
  }
  bool
  wait_items(size_t n,
             std::chrono::milliseconds timeout = std::chrono::seconds(10)) {
    std::unique_lock lock(m_);
    return cv_.wait_for(lock, timeout, [&] { return items_ >= n; });
  }
  // Wait for count tags with this key.
  bool wait_tag(const std::string &key, size_t count = 1,
                std::chrono::milliseconds timeout = std::chrono::seconds(10)) {
    return wait(
        [&](const auto &msgs) {
          size_t n = 0;
          for (const auto &m : msgs) {
            for (const auto &t : m.tags) {
              n += t.key == key;
            }
          }
          return n >= count;
        },
        timeout);
  }
  // The first message carrying a tag with this key.
  std::optional<RxMessage> message_with(const std::string &key) {
    std::lock_guard lock(m_);
    for (const auto &m : msgs_) {
      for (const auto &t : m.tags) {
        if (t.key == key) {
          return m;
        }
      }
    }
    return std::nullopt;
  }
  // Tags of messages with items that lie outside those items; GNU Radio
  // drops them.
  size_t tags_outside_items() {
    std::lock_guard lock(m_);
    size_t bad = 0;
    for (const auto &m : msgs_) {
      for (const auto &t : m.tags) {
        bad += m.n > 0 && (t.offset < m.offset || t.offset >= m.offset + m.n);
      }
    }
    return bad;
  }
  std::vector<RxMessage> messages() {
    std::lock_guard lock(m_);
    return msgs_;
  }
  size_t items() {
    std::lock_guard lock(m_);
    return items_;
  }
  // Bytes received on the socket, before decompression.
  size_t wire_bytes() {
    std::lock_guard lock(m_);
    return wire_bytes_;
  }
  std::vector<wire::Tag> tags(const std::string &key = {}) {
    std::lock_guard lock(m_);
    std::vector<wire::Tag> out;
    for (const auto &m : msgs_) {
      for (const auto &t : m.tags) {
        if (key.empty() || t.key == key) {
          out.push_back(t);
        }
      }
    }
    return out;
  }
  // Items from offset first up to n items, if they arrived contiguously.
  std::optional<std::string> contiguous(uint64_t first, size_t n) {
    std::lock_guard lock(m_);
    std::string out;
    uint64_t next = first;
    for (const auto &m : msgs_) {
      if (m.n == 0 || m.offset + m.n <= next) {
        continue;
      }
      if (m.offset > next) {
        return std::nullopt;
      }
      const auto skip = static_cast<size_t>(next - m.offset);
      out.append(m.items, skip * item_size_, std::string::npos);
      next = m.offset + m.n;
      if (out.size() >= n * item_size_) {
        out.resize(n * item_size_);
        return out;
      }
    }
    return std::nullopt;
  }

private:
  void loop() {
    while (!stop_) {
      zmq::message_t msg;
      if (!socket_.recv(msg, zmq::recv_flags::none)) {
        continue;
      }
      const auto decoded = wire::decode_message(
          codec_.decompress(std::string_view(
              static_cast<const char *>(msg.data()), msg.size())),
          tags_);
      RxMessage m;
      m.offset = decoded.offset;
      m.items = std::string(decoded.items);
      m.n = m.items.size() / item_size_;
      m.tags = decoded.tags;
      std::lock_guard lock(m_);
      if (!tags_) {
        m.offset = items_;
      }
      items_ += m.n;
      wire_bytes_ += msg.size();
      msgs_.push_back(std::move(m));
      cv_.notify_all();
    }
  }

  size_t item_size_;
  bool tags_;
  wire::Codec codec_;
  zmq::context_t ctx_;
  zmq::socket_t socket_;
  std::atomic<bool> stop_{false};
  std::mutex m_;
  std::condition_variable cv_;
  std::vector<RxMessage> msgs_;
  size_t items_ = 0;
  size_t wire_bytes_ = 0;
  std::thread thread_;
};

// Sample i of a buffer of wire format samples as complex double.
inline std::complex<double> wire_sample(v1::SampleFormat format,
                                        const std::string &buf, size_t i,
                                        size_t stride = 1, size_t lane = 0) {
  const auto size = wire::sample_size(format);
  float out[2];
  wire::convert(format, buf.data() + (i * stride + lane) * size, v1::CF32, out,
                1);
  return {out[0], out[1]};
}

// Quantisation tolerance of a wire format against CS16 host samples.
inline double tolerance(v1::SampleFormat format) {
  switch (format) {
  case v1::CS8:
  case v1::CU8:
    return 1.5 / 127.0;
  default:
    return 1.5 / 32767.0;
  }
}

} // namespace sdrstream::test
