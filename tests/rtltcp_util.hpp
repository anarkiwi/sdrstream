#pragma once

#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>

namespace sdrstream::test {

// The port of a "tcp://host:port" endpoint.
inline uint16_t endpoint_port(const std::string &endpoint) {
  return static_cast<uint16_t>(
      std::stoi(endpoint.substr(endpoint.rfind(':') + 1)));
}

// A plain rtl_tcp client on 127.0.0.1: a thread collects what the server
// sends until it closes the connection.
class RtlTcpTestClient {
public:
  // rcvbuf > 0 shrinks the socket's receive buffer; paused clients read
  // nothing until resume().
  explicit RtlTcpTestClient(uint16_t port, int rcvbuf = 0, bool paused = false)
      : paused_(paused) {
    fd_ = ::socket(AF_INET, SOCK_STREAM, 0);
    if (rcvbuf > 0) {
      setsockopt(fd_, SOL_SOCKET, SO_RCVBUF, &rcvbuf, sizeof(rcvbuf));
    }
    sockaddr_in a{};
    a.sin_family = AF_INET;
    a.sin_port = htons(port);
    a.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    if (::connect(fd_, reinterpret_cast<sockaddr *>(&a), sizeof(a)) != 0) {
      ::close(fd_);
      throw std::runtime_error("connect failed");
    }
    sockaddr_in local{};
    socklen_t len = sizeof(local);
    getsockname(fd_, reinterpret_cast<sockaddr *>(&local), &len);
    peer_ = "127.0.0.1:" + std::to_string(ntohs(local.sin_port));
    thread_ = std::thread([this] { loop(); });
  }
  ~RtlTcpTestClient() {
    stop_ = true;
    resume();
    thread_.join();
    ::close(fd_);
  }
  RtlTcpTestClient(const RtlTcpTestClient &) = delete;
  RtlTcpTestClient &operator=(const RtlTcpTestClient &) = delete;

  // As the server sees this client.
  const std::string &peer() const { return peer_; }

  void command(uint8_t code, uint32_t param) {
    const char b[5] = {static_cast<char>(code),
                       static_cast<char>((param >> 24) & 0xff),
                       static_cast<char>((param >> 16) & 0xff),
                       static_cast<char>((param >> 8) & 0xff),
                       static_cast<char>(param & 0xff)};
    if (::send(fd_, b, sizeof(b), MSG_NOSIGNAL) != sizeof(b)) {
      throw std::runtime_error("send failed");
    }
  }
  void resume() {
    std::lock_guard lock(m_);
    paused_ = false;
    cv_.notify_all();
  }
  bool
  wait_bytes(size_t n,
             std::chrono::milliseconds timeout = std::chrono::seconds(10)) {
    std::unique_lock lock(m_);
    return cv_.wait_for(lock, timeout, [&] { return data_.size() >= n; });
  }
  bool
  wait_closed(std::chrono::milliseconds timeout = std::chrono::seconds(10)) {
    std::unique_lock lock(m_);
    return cv_.wait_for(lock, timeout, [&] { return closed_; });
  }
  std::string data() {
    std::lock_guard lock(m_);
    return data_;
  }

private:
  void loop() {
    char buf[65536];
    while (!stop_) {
      {
        std::unique_lock lock(m_);
        cv_.wait(lock, [&] { return !paused_; });
      }
      pollfd p{fd_, POLLIN, 0};
      if (::poll(&p, 1, 20) <= 0) {
        continue;
      }
      const auto n = ::recv(fd_, buf, sizeof(buf), 0);
      std::lock_guard lock(m_);
      if (n <= 0) {
        closed_ = true;
        cv_.notify_all();
        return;
      }
      data_.append(buf, static_cast<size_t>(n));
      cv_.notify_all();
    }
  }

  int fd_ = -1;
  std::string peer_;
  std::atomic<bool> stop_{false};
  std::mutex m_;
  std::condition_variable cv_;
  bool paused_ = false;
  bool closed_ = false;
  std::string data_;
  std::thread thread_;
};

} // namespace sdrstream::test
