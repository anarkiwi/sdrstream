#pragma once

#include "sdrstream/v1/sdrstream.pb.h"

#include <chrono>
#include <functional>
#include <future>
#include <memory>
#include <stdexcept>
#include <string>

namespace sdrstream {

// A failed RPC (server unreachable, stream broken, deadline).
class RpcError : public std::runtime_error {
public:
  RpcError(int code, const std::string &message)
      : std::runtime_error(message), code_(code) {}
  // The grpc::StatusCode.
  int code() const { return code_; }

private:
  int code_;
};

using NoticeCallback = std::function<void(const v1::Notice &)>;
using EventCallback = std::function<void(const v1::Event &)>;

// One control channel to the server. Requests on one session are sent in
// the order send() is called; their replies resolve the returned futures.
// Thread-safe.
class Session {
public:
  virtual ~Session() = default;
  // Assigns an id if req.id is 0. The future always gets a Reply: if the
  // session ends first, one with a CANCELLED error whose message carries
  // the stream's gRPC status ("session ended: UNAVAILABLE: ..."). Throws
  // std::invalid_argument if the id is already awaiting a reply.
  virtual std::future<v1::Reply> send(v1::Request req) = 0;
  // send() and wait. Throws RpcError(DEADLINE_EXCEEDED) on timeout.
  virtual v1::Reply call(v1::Request req,
                         std::chrono::milliseconds timeout) = 0;
  // Replace the callback for notices.
  virtual void on_notice(NoticeCallback cb) = 0;
  // Stop sending and wait up to timeout for outstanding replies, then end
  // the stream (cancelling it if the server has not finished).
  virtual void
  close(std::chrono::milliseconds timeout = std::chrono::seconds(5)) = 0;
  // True once the stream has ended.
  virtual bool closed() const = 0;
  // Why the stream ended ("closed" or "CODE: message"); empty before.
  virtual std::string end_reason() const = 0;
};

// Notices from WatchEvents until stopped.
class Watch {
public:
  virtual ~Watch() = default;
  // True once the stream ended (the server went away or stop()).
  virtual bool wait_for(std::chrono::milliseconds timeout) = 0;
  virtual void stop() = 0;
};

// A connection to sdrstreamd. target is "host:port", "unix:/path" or
// "unix:///path".
class Client {
public:
  explicit Client(const std::string &target);
  ~Client();
  Client(const Client &) = delete;
  Client &operator=(const Client &) = delete;

  const std::string &target() const;
  std::unique_ptr<Session> session(NoticeCallback on_notice = {});
  v1::EnumerateReply
  enumerate(const v1::EnumerateRequest &req = {},
            std::chrono::milliseconds timeout = std::chrono::seconds(30));
  v1::Status
  status(std::chrono::milliseconds timeout = std::chrono::seconds(10));
  std::unique_ptr<Watch> watch(const v1::WatchRequest &req,
                               EventCallback on_event);

private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

} // namespace sdrstream
