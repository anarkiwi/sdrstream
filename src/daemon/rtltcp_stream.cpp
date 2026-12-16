#include "sdrstreamd/rtltcp_stream.hpp"

#include "sdrstream/common/time.hpp"
#include "sdrstream/wire/wire.hpp"
#include "sdrstreamd/device.hpp"

#include <spdlog/spdlog.h>

#include <netdb.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/eventfd.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cstring>

namespace sdrstreamd {

namespace wire = sdrstream::wire;
using sdrstream::host_now_ns;

namespace {

constexpr int64_t kRateWindowNs = 1000000000LL;
constexpr int kSendBufferBytes = 256 << 10;
constexpr int kBacklog = 16;
constexpr size_t kReadBytes = 4096;

std::string sockaddr_text(const sockaddr *sa, socklen_t len) {
  char host[NI_MAXHOST];
  char port[NI_MAXSERV];
  if (getnameinfo(sa, len, host, sizeof(host), port, sizeof(port),
                  NI_NUMERICHOST | NI_NUMERICSERV) != 0) {
    return "?";
  }
  const std::string h(host);
  return (h.find(':') != std::string::npos ? "[" + h + "]" : h) + ":" + port;
}

// rtl_tcp's conventional port, for an empty listen address.
constexpr const char *kDefaultPort = "1234";

std::pair<std::string, std::string> split_listen(const std::string &listen) {
  if (listen.empty()) {
    return {"0.0.0.0", kDefaultPort};
  }
  const auto colon = listen.rfind(':');
  std::string host =
      colon == std::string::npos ? listen : listen.substr(0, colon);
  std::string port =
      colon == std::string::npos ? "0" : listen.substr(colon + 1);
  if (host.size() >= 2 && host.front() == '[' && host.back() == ']') {
    host = host.substr(1, host.size() - 2);
  }
  if (host.empty() || host == "*") {
    host = "0.0.0.0";
  }
  if (port.empty()) {
    port = "0";
  }
  return {host, port};
}

} // namespace

struct RtlTcpStream::Client {
  int fd = -1;
  std::string peer;
  std::deque<std::shared_ptr<const std::string>> out;
  size_t out_pos = 0;
  size_t out_bytes = 0;
  char cmd[rtltcp::kCommandSize] = {};
  size_t cmd_n = 0;
};

RtlTcpStream::RtlTcpStream(std::string id, const std::string &listen,
                           uint32_t channel, uint32_t tuner_type, Hooks hooks)
    : id_(std::move(id)), channels_{channel},
      header_(rtltcp::header(tuner_type,
                             static_cast<uint32_t>(rtltcp::kGainTable.size()))),
      hooks_(std::move(hooks)) {
  const auto [host, port] = split_listen(listen);
  addrinfo hints{};
  hints.ai_family = AF_UNSPEC;
  hints.ai_socktype = SOCK_STREAM;
  hints.ai_flags = AI_PASSIVE | AI_NUMERICSERV;
  addrinfo *res = nullptr;
  const int rc = getaddrinfo(host.c_str(), port.c_str(), &hints, &res);
  if (rc != 0 || !res) {
    throw CommandError(v1::Error::INVALID_ARGUMENT,
                       "stream " + id_ + ": cannot resolve listen address '" +
                           listen + "': " + gai_strerror(rc));
  }
  const auto *bytes = reinterpret_cast<const unsigned char *>(res->ai_addr);
  addr_.assign(bytes, bytes + res->ai_addrlen);
  freeaddrinfo(res);
  listen_fd_ = bind_socket();
  sockaddr_storage bound{};
  socklen_t len = sizeof(bound);
  getsockname(listen_fd_, reinterpret_cast<sockaddr *>(&bound), &len);
  const auto *b = reinterpret_cast<const unsigned char *>(&bound);
  addr_.assign(b, b + len);
  endpoints_.push_back(
      "tcp://" + sockaddr_text(reinterpret_cast<sockaddr *>(&bound), len));
  wake_fd_ = eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC);
  window_start_ns_ = host_now_ns();
  thread_ = std::thread([this] { loop(); });
}

RtlTcpStream::~RtlTcpStream() {
  control(Control::EXIT);
  thread_.join();
  if (listen_fd_ >= 0) {
    ::close(listen_fd_);
  }
  ::close(wake_fd_);
}

int RtlTcpStream::bind_socket() {
  const auto *sa = reinterpret_cast<const sockaddr *>(addr_.data());
  const int fd =
      ::socket(sa->sa_family, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
  if (fd < 0) {
    throw CommandError(v1::Error::INVALID_ARGUMENT,
                       "stream " + id_ + ": socket: " + std::strerror(errno));
  }
  const int one = 1;
  setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
  if (::bind(fd, sa, static_cast<socklen_t>(addr_.size())) != 0) {
    const std::string err = std::strerror(errno);
    ::close(fd);
    throw CommandError(
        v1::Error::INVALID_ARGUMENT,
        "stream " + id_ + ": bind " +
            sockaddr_text(sa, static_cast<socklen_t>(addr_.size())) + ": " +
            err);
  }
  return fd;
}

void RtlTcpStream::wake() {
  const uint64_t one = 1;
  [[maybe_unused]] const auto n = ::write(wake_fd_, &one, sizeof(one));
}

void RtlTcpStream::control(Control c) {
  std::unique_lock lock(m_);
  control_ = c;
  control_error_.clear();
  wake();
  cv_.wait(lock, [&] { return control_ == Control::NONE; });
  if (!control_error_.empty()) {
    throw CommandError(v1::Error::FAILED_PRECONDITION, control_error_);
  }
}

void RtlTcpStream::start() {
  {
    std::lock_guard lock(m_);
    if (started_) {
      return;
    }
  }
  control(Control::START);
  std::lock_guard lock(m_);
  started_ = true;
}

void RtlTcpStream::stop() {
  {
    std::lock_guard lock(m_);
    if (!started_) {
      return;
    }
    started_ = false;
    queue_.clear();
  }
  control(Control::STOP);
}

bool RtlTcpStream::started() const {
  std::lock_guard lock(m_);
  return started_;
}

void RtlTcpStream::offer(const RxChunkPtr &chunk) {
  if (chunk->n == 0 || client_count_ == 0) {
    return;
  }
  {
    std::lock_guard lock(m_);
    if (!started_) {
      return;
    }
    if (queue_.size() >= kQueueDepth) {
      ++dropped_;
      return;
    }
    queue_.push_back(chunk);
  }
  wake();
}

bool RtlTcpStream::handle_control() {
  Control c;
  {
    std::lock_guard lock(m_);
    c = control_;
  }
  if (c == Control::NONE) {
    return true;
  }
  std::string error;
  switch (c) {
  case Control::START:
    try {
      if (listen_fd_ < 0) {
        listen_fd_ = bind_socket();
      }
      if (::listen(listen_fd_, kBacklog) != 0) {
        error = "stream " + id_ + ": listen: " + std::strerror(errno);
      } else {
        listening_ = true;
        spdlog::info("stream {}: rtl_tcp listening on {}", id_,
                     endpoints_.front());
      }
    } catch (const std::exception &e) {
      error = e.what();
    }
    break;
  case Control::STOP:
  case Control::EXIT:
    drop_all();
    if (listening_) {
      ::close(listen_fd_);
      listen_fd_ = -1;
      listening_ = false;
      if (c == Control::STOP) {
        try {
          listen_fd_ = bind_socket();
        } catch (const std::exception &e) {
          spdlog::warn("{}", e.what());
        }
      }
    }
    break;
  default:
    break;
  }
  std::lock_guard lock(m_);
  control_error_ = error;
  control_ = Control::NONE;
  cv_.notify_all();
  return c != Control::EXIT;
}

void RtlTcpStream::accept_clients() {
  for (;;) {
    sockaddr_storage peer{};
    socklen_t len = sizeof(peer);
    const int fd = ::accept4(listen_fd_, reinterpret_cast<sockaddr *>(&peer),
                             &len, SOCK_NONBLOCK | SOCK_CLOEXEC);
    if (fd < 0) {
      return;
    }
    setsockopt(fd, SOL_SOCKET, SO_SNDBUF, &kSendBufferBytes,
               sizeof(kSendBufferBytes));
    auto c = std::make_unique<Client>();
    c->fd = fd;
    c->peer = sockaddr_text(reinterpret_cast<sockaddr *>(&peer), len);
    c->out.push_back(std::make_shared<const std::string>(header_));
    c->out_bytes = header_.size();
    const auto peer_text = c->peer;
    clients_.push_back(std::move(c));
    const auto n = ++client_count_;
    spdlog::info("stream {}: rtl_tcp client {} connected ({} connected)", id_,
                 peer_text, n);
    if (hooks_.client) {
      hooks_.client(peer_text, true);
    }
  }
}

void RtlTcpStream::distribute() {
  std::deque<RxChunkPtr> chunks;
  {
    std::lock_guard lock(m_);
    std::swap(chunks, queue_);
  }
  if (clients_.empty()) {
    return;
  }
  const auto ch = channels_.front();
  for (const auto &chunk : chunks) {
    const auto &c = *chunk;
    const auto it = std::find(c.channels.begin(), c.channels.end(), ch);
    if (it == c.channels.end()) {
      continue;
    }
    const auto &src = c.data[static_cast<size_t>(it - c.channels.begin())];
    if (src.size() < c.n * wire::sample_size(c.format)) {
      continue;
    }
    auto buf = std::make_shared<std::string>(c.n * item_size(), '\0');
    wire::convert(c.format, src.data(), v1::CU8, buf->data(), c.n);
    std::shared_ptr<const std::string> data = std::move(buf);
    for (auto &client : clients_) {
      if (client->out_bytes + data->size() > kClientBufferBytes) {
        ++dropped_;
        continue;
      }
      client->out.push_back(data);
      client->out_bytes += data->size();
    }
    items_ += c.n;
  }
  std::lock_guard lock(rate_m_);
  const auto now = host_now_ns();
  if (now - window_start_ns_ >= kRateWindowNs) {
    const auto total = items_.load();
    rate_ = static_cast<double>(total - window_items_) * 1e9 /
            static_cast<double>(now - window_start_ns_);
    window_start_ns_ = now;
    window_items_ = total;
  }
}

bool RtlTcpStream::read_commands(Client &c) {
  char buf[kReadBytes];
  for (;;) {
    const auto n = ::recv(c.fd, buf, sizeof(buf), MSG_DONTWAIT);
    if (n == 0) {
      return false;
    }
    if (n < 0) {
      return errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR;
    }
    for (ssize_t i = 0; i < n; ++i) {
      c.cmd[c.cmd_n++] = buf[i];
      if (c.cmd_n == rtltcp::kCommandSize) {
        c.cmd_n = 0;
        ++commands_;
        if (hooks_.command) {
          hooks_.command(c.peer, rtltcp::parse(c.cmd));
        }
      }
    }
  }
}

bool RtlTcpStream::write_out(Client &c) {
  while (!c.out.empty()) {
    const auto &front = *c.out.front();
    const auto n =
        ::send(c.fd, front.data() + c.out_pos, front.size() - c.out_pos,
               MSG_NOSIGNAL | MSG_DONTWAIT);
    if (n < 0) {
      if (errno == EINTR) {
        continue;
      }
      return errno == EAGAIN || errno == EWOULDBLOCK;
    }
    bytes_ += static_cast<uint64_t>(n);
    c.out_pos += static_cast<size_t>(n);
    if (c.out_pos == front.size()) {
      c.out_bytes -= front.size();
      c.out_pos = 0;
      c.out.pop_front();
    }
  }
  return true;
}

void RtlTcpStream::drop(size_t index) {
  auto c = std::move(clients_[index]);
  clients_.erase(clients_.begin() + static_cast<std::ptrdiff_t>(index));
  ::close(c->fd);
  const auto n = --client_count_;
  spdlog::info("stream {}: rtl_tcp client {} disconnected ({} connected)", id_,
               c->peer, n);
  if (hooks_.client) {
    hooks_.client(c->peer, false);
  }
}

void RtlTcpStream::drop_all() {
  while (!clients_.empty()) {
    drop(clients_.size() - 1);
  }
}

void RtlTcpStream::loop() {
  std::vector<pollfd> fds;
  for (;;) {
    fds.clear();
    fds.push_back({wake_fd_, POLLIN, 0});
    const bool listening = listening_;
    if (listening) {
      fds.push_back({listen_fd_, POLLIN, 0});
    }
    const size_t first = fds.size();
    for (const auto &c : clients_) {
      const short events = POLLIN | (c->out.empty() ? 0 : POLLOUT);
      fds.push_back({c->fd, events, 0});
    }
    const size_t polled = clients_.size();
    if (::poll(fds.data(), fds.size(), -1) < 0) {
      continue;
    }
    for (size_t i = polled; i-- > 0;) {
      const auto ev = fds[first + i].revents;
      auto &c = *clients_[i];
      bool ok = (ev & POLLERR) == 0;
      if (ok && (ev & (POLLIN | POLLHUP))) {
        ok = read_commands(c);
      }
      if (ok && (ev & POLLOUT)) {
        ok = write_out(c);
      }
      if (!ok) {
        drop(i);
      }
    }
    if (listening && (fds[1].revents & POLLIN)) {
      accept_clients();
    }
    if (fds[0].revents & POLLIN) {
      uint64_t count = 0;
      [[maybe_unused]] const auto n = ::read(wake_fd_, &count, sizeof(count));
      if (!handle_control()) {
        return;
      }
      distribute();
      for (size_t i = clients_.size(); i-- > 0;) {
        if (!write_out(*clients_[i])) {
          drop(i);
        }
      }
    }
  }
}

v1::StreamStats RtlTcpStream::stats() const {
  v1::StreamStats s;
  s.set_stream_id(id_);
  s.set_items(items_);
  s.set_bytes(bytes_);
  s.set_dropped_messages(dropped_);
  s.set_clients(client_count_);
  std::lock_guard lock(rate_m_);
  const bool idle = host_now_ns() - window_start_ns_ > 2 * kRateWindowNs;
  s.set_items_per_second(idle ? 0.0 : rate_);
  return s;
}

} // namespace sdrstreamd
