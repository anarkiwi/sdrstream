#include "sdrstream/client.hpp"

#include "sdrstream/v1/sdrstream.grpc.pb.h"

#include <grpcpp/grpcpp.h>

#include <condition_variable>
#include <iterator>
#include <map>
#include <mutex>
#include <thread>

namespace sdrstream {

namespace {

v1::Reply ended_reply(uint64_t id, const std::string &why) {
  v1::Reply r;
  r.set_request_id(id);
  r.mutable_error()->set_code(v1::Error::CANCELLED);
  r.mutable_error()->set_message("session ended: " + why);
  return r;
}

const char *code_name(grpc::StatusCode code) {
  static constexpr const char *kNames[] = {"OK",
                                           "CANCELLED",
                                           "UNKNOWN",
                                           "INVALID_ARGUMENT",
                                           "DEADLINE_EXCEEDED",
                                           "NOT_FOUND",
                                           "ALREADY_EXISTS",
                                           "PERMISSION_DENIED",
                                           "RESOURCE_EXHAUSTED",
                                           "FAILED_PRECONDITION",
                                           "ABORTED",
                                           "OUT_OF_RANGE",
                                           "UNIMPLEMENTED",
                                           "INTERNAL",
                                           "UNAVAILABLE",
                                           "DATA_LOSS",
                                           "UNAUTHENTICATED"};
  const auto i = static_cast<std::size_t>(code);
  return i < std::size(kNames) ? kNames[i] : "UNKNOWN";
}

// Why a session stream ended, as "CODE: message".
std::string status_text(const grpc::Status &status) {
  if (status.ok()) {
    return "closed";
  }
  return std::string(code_name(status.error_code())) + ": " +
         status.error_message();
}

std::chrono::system_clock::time_point deadline(std::chrono::milliseconds t) {
  return std::chrono::system_clock::now() + t;
}

class SessionImpl final : public Session {
public:
  SessionImpl(v1::SdrStream::Stub &stub, NoticeCallback cb)
      : on_notice_(std::move(cb)) {
    stream_ = stub.Session(&ctx_);
    reader_ = std::thread([this] { read_loop(); });
  }

  ~SessionImpl() override {
    ctx_.TryCancel();
    if (reader_.joinable()) {
      reader_.join();
    }
  }

  std::future<v1::Reply> send(v1::Request req) override {
    std::future<v1::Reply> fut;
    {
      std::lock_guard lock(m_);
      if (req.id() == 0) {
        while (pending_.count(next_id_)) {
          ++next_id_;
        }
        req.set_id(next_id_++);
      } else if (pending_.count(req.id())) {
        throw std::invalid_argument("request id " + std::to_string(req.id()) +
                                    " is already awaiting a reply");
      }
      if (ended_) {
        std::promise<v1::Reply> p;
        p.set_value(ended_reply(req.id(), end_reason_));
        return p.get_future();
      }
      fut = pending_[req.id()].get_future();
    }
    bool closed_for_writing = false;
    {
      std::lock_guard lock(write_m_);
      closed_for_writing = writes_done_ || finished_;
      // A failed write means the stream is broken: the read loop then ends
      // and resolves the request with the stream's status.
      if (!closed_for_writing) {
        stream_->Write(req);
      }
    }
    if (closed_for_writing) {
      resolve(ended_reply(req.id(), "stream closed for writing"));
    }
    return fut;
  }

  v1::Reply call(v1::Request req, std::chrono::milliseconds timeout) override {
    auto fut = send(std::move(req));
    if (fut.wait_for(timeout) != std::future_status::ready) {
      throw RpcError(static_cast<int>(grpc::StatusCode::DEADLINE_EXCEEDED),
                     "no reply within the timeout");
    }
    return fut.get();
  }

  void on_notice(NoticeCallback cb) override {
    std::lock_guard lock(m_);
    on_notice_ = std::move(cb);
  }

  void close(std::chrono::milliseconds timeout) override {
    {
      std::lock_guard lock(write_m_);
      if (!writes_done_ && !finished_) {
        stream_->WritesDone();
      }
      writes_done_ = true;
    }
    {
      std::unique_lock lock(m_);
      if (!cv_.wait_for(lock, timeout, [&] { return ended_; })) {
        ctx_.TryCancel();
      }
    }
    if (reader_.joinable()) {
      reader_.join();
    }
  }

  bool closed() const override {
    std::lock_guard lock(m_);
    return ended_;
  }

  std::string end_reason() const override {
    std::lock_guard lock(m_);
    return end_reason_;
  }

private:
  void resolve(v1::Reply reply) {
    std::promise<v1::Reply> p;
    {
      std::lock_guard lock(m_);
      auto it = pending_.find(reply.request_id());
      if (it == pending_.end()) {
        return;
      }
      p = std::move(it->second);
      pending_.erase(it);
    }
    p.set_value(std::move(reply));
  }

  void read_loop() {
    v1::Event ev;
    while (stream_->Read(&ev)) {
      if (ev.has_reply()) {
        resolve(std::move(*ev.mutable_reply()));
      } else if (ev.has_notice()) {
        NoticeCallback cb;
        {
          std::lock_guard lock(m_);
          cb = on_notice_;
        }
        if (cb) {
          cb(ev.notice());
        }
      }
      ev.Clear();
    }
    grpc::Status status;
    {
      std::lock_guard lock(write_m_);
      status = stream_->Finish();
      finished_ = true;
    }
    std::map<uint64_t, std::promise<v1::Reply>> orphans;
    {
      std::lock_guard lock(m_);
      ended_ = true;
      end_reason_ = status_text(status);
      std::swap(orphans, pending_);
      cv_.notify_all();
    }
    for (auto &[id, p] : orphans) {
      p.set_value(ended_reply(id, status_text(status)));
    }
  }

  grpc::ClientContext ctx_;
  std::unique_ptr<grpc::ClientReaderWriter<v1::Request, v1::Event>> stream_;
  std::mutex write_m_;
  bool writes_done_ = false;
  bool finished_ = false;

  mutable std::mutex m_;
  std::condition_variable cv_;
  std::map<uint64_t, std::promise<v1::Reply>> pending_;
  uint64_t next_id_ = 1;
  bool ended_ = false;
  std::string end_reason_;
  NoticeCallback on_notice_;
  std::thread reader_;
};

class WatchImpl final : public Watch {
public:
  WatchImpl(v1::SdrStream::Stub &stub, const v1::WatchRequest &req,
            EventCallback cb)
      : cb_(std::move(cb)) {
    reader_ = stub.WatchEvents(&ctx_, req);
    thread_ = std::thread([this] {
      v1::Event ev;
      while (reader_->Read(&ev)) {
        if (cb_) {
          cb_(ev);
        }
      }
      reader_->Finish();
      std::lock_guard lock(m_);
      ended_ = true;
      cv_.notify_all();
    });
  }
  ~WatchImpl() override { stop(); }

  bool wait_for(std::chrono::milliseconds timeout) override {
    std::unique_lock lock(m_);
    return cv_.wait_for(lock, timeout, [&] { return ended_; });
  }

  void stop() override {
    ctx_.TryCancel();
    if (thread_.joinable()) {
      thread_.join();
    }
  }

private:
  grpc::ClientContext ctx_;
  EventCallback cb_;
  std::unique_ptr<grpc::ClientReader<v1::Event>> reader_;
  std::mutex m_;
  std::condition_variable cv_;
  bool ended_ = false;
  std::thread thread_;
};

} // namespace

struct Client::Impl {
  std::string target;
  std::shared_ptr<grpc::Channel> channel;
  std::unique_ptr<v1::SdrStream::Stub> stub;
};

Client::Client(const std::string &target) : impl_(std::make_unique<Impl>()) {
  impl_->target = target;
  impl_->channel =
      grpc::CreateChannel(target, grpc::InsecureChannelCredentials());
  impl_->stub = v1::SdrStream::NewStub(impl_->channel);
}

Client::~Client() = default;

const std::string &Client::target() const { return impl_->target; }

std::unique_ptr<Session> Client::session(NoticeCallback on_notice) {
  return std::make_unique<SessionImpl>(*impl_->stub, std::move(on_notice));
}

v1::EnumerateReply Client::enumerate(const v1::EnumerateRequest &req,
                                     std::chrono::milliseconds timeout) {
  grpc::ClientContext ctx;
  ctx.set_deadline(deadline(timeout));
  v1::EnumerateReply reply;
  const auto status = impl_->stub->Enumerate(&ctx, req, &reply);
  if (!status.ok()) {
    throw RpcError(status.error_code(), status_text(status));
  }
  return reply;
}

v1::Status Client::status(std::chrono::milliseconds timeout) {
  grpc::ClientContext ctx;
  ctx.set_deadline(deadline(timeout));
  v1::Status reply;
  const auto status = impl_->stub->GetStatus(&ctx, v1::StatusRequest{}, &reply);
  if (!status.ok()) {
    throw RpcError(status.error_code(), status_text(status));
  }
  return reply;
}

std::unique_ptr<Watch> Client::watch(const v1::WatchRequest &req,
                                     EventCallback on_event) {
  return std::make_unique<WatchImpl>(*impl_->stub, req, std::move(on_event));
}

} // namespace sdrstream
