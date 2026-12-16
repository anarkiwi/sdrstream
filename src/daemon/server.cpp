#include "sdrstreamd/server.hpp"

#include "sdrstream/v1/sdrstream.grpc.pb.h"
#include "sdrstreamd/enumerate.hpp"

#include <grpcpp/grpcpp.h>
#include <spdlog/spdlog.h>

#include <condition_variable>
#include <deque>
#include <filesystem>
#include <mutex>
#include <set>
#include <stdexcept>
#include <sys/stat.h>
#include <thread>

namespace sdrstreamd {

namespace fs = std::filesystem;

namespace {

constexpr auto kPoll = std::chrono::milliseconds(50);

// Events for one stream, written by one thread: gRPC allows one writer at a
// time, and a slow client must not stall the radio threads.
class EventQueue {
public:
  void push(const v1::Event &ev) {
    std::lock_guard lock(m_);
    if (!closed_) {
      q_.push_back(ev);
      cv_.notify_all();
    }
  }
  // False when closed and drained.
  bool pop(v1::Event &ev, std::chrono::milliseconds timeout, bool &timed_out) {
    std::unique_lock lock(m_);
    timed_out =
        !cv_.wait_for(lock, timeout, [&] { return closed_ || !q_.empty(); });
    if (q_.empty()) {
      return !closed_;
    }
    ev = std::move(q_.front());
    q_.pop_front();
    return true;
  }
  void close() {
    std::lock_guard lock(m_);
    closed_ = true;
    cv_.notify_all();
  }

private:
  std::mutex m_;
  std::condition_variable cv_;
  std::deque<v1::Event> q_;
  bool closed_ = false;
};

} // namespace

class Server::Service final : public v1::SdrStream::Service {
public:
  explicit Service(Core &core) : core_(core) {}

  grpc::Status
  Session(grpc::ServerContext *ctx,
          grpc::ServerReaderWriter<v1::Event, v1::Request> *stream) override {
    if (!track(ctx)) {
      return {grpc::StatusCode::UNAVAILABLE, "server shutting down"};
    }
    EventQueue events;
    auto session = core_.open_session(
        ctx->peer(), [&events](const v1::Event &ev) { events.push(ev); });
    std::thread writer([&] {
      v1::Event ev;
      bool timed_out = false;
      bool broken = false;
      while (events.pop(ev, std::chrono::hours(1), timed_out)) {
        if (!timed_out && !broken && !stream->Write(ev)) {
          broken = true;
        }
      }
    });
    v1::Request req;
    while (stream->Read(&req)) {
      core_.submit(session, std::move(req));
      req.Clear();
    }
    while (!ctx->IsCancelled() && !core_.stopping() &&
           !core_.wait_idle(session, kPoll)) {
    }
    core_.end_session(session);
    events.close();
    writer.join();
    untrack(ctx);
    return grpc::Status::OK;
  }

  grpc::Status Enumerate(grpc::ServerContext *, const v1::EnumerateRequest *req,
                         v1::EnumerateReply *reply) override {
    try {
      *reply = enumerate_devices(*req);
    } catch (const std::exception &e) {
      return {grpc::StatusCode::INTERNAL, e.what()};
    }
    return grpc::Status::OK;
  }

  grpc::Status GetStatus(grpc::ServerContext *, const v1::StatusRequest *,
                         v1::Status *reply) override {
    *reply = core_.status();
    return grpc::Status::OK;
  }

  grpc::Status WatchEvents(grpc::ServerContext *ctx,
                           const v1::WatchRequest *req,
                           grpc::ServerWriter<v1::Event> *writer) override {
    if (!track(ctx)) {
      return {grpc::StatusCode::UNAVAILABLE, "server shutting down"};
    }
    EventQueue events;
    const auto id = core_.watch(*req, [&events](const v1::Notice &n) {
      v1::Event ev;
      *ev.mutable_notice() = n;
      events.push(ev);
    });
    v1::Event ev;
    bool timed_out = false;
    while (!ctx->IsCancelled() && !core_.stopping() &&
           events.pop(ev, kPoll, timed_out)) {
      if (!timed_out && !writer->Write(ev)) {
        break;
      }
    }
    core_.unwatch(id);
    untrack(ctx);
    return grpc::Status::OK;
  }

  // Cancel every open stream so their handlers return.
  void cancel_all() {
    std::lock_guard lock(m_);
    stopping_ = true;
    for (auto *ctx : active_) {
      ctx->TryCancel();
    }
  }

private:
  bool track(grpc::ServerContext *ctx) {
    std::lock_guard lock(m_);
    if (stopping_) {
      return false;
    }
    active_.insert(ctx);
    return true;
  }
  void untrack(grpc::ServerContext *ctx) {
    std::lock_guard lock(m_);
    active_.erase(ctx);
  }

  Core &core_;
  std::mutex m_;
  std::set<grpc::ServerContext *> active_;
  bool stopping_ = false;
};

void prepare_unix_socket(const std::string &path, mode_t mode,
                         std::optional<gid_t> group) {
  const fs::path p(path);
  std::vector<fs::path> created;
  for (auto d = p.parent_path(); !d.empty() && !fs::exists(d);
       d = d.parent_path()) {
    created.push_back(d);
    if (d == d.parent_path()) {
      break;
    }
  }
  if (p.has_parent_path()) {
    fs::create_directories(p.parent_path());
  }
  for (const auto &d : created) {
    set_unix_socket_access(d.string(), unix_dir_mode(mode), group);
  }
  struct stat st{};
  if (lstat(path.c_str(), &st) == 0) {
    if (!S_ISSOCK(st.st_mode)) {
      throw std::runtime_error(path + " exists and is not a socket");
    }
    fs::remove(p);
    spdlog::info("removed stale socket {}", path);
  }
}

Server::Server(ServerOptions options) : options_(std::move(options)) {
  options_.core.ipc_access =
      SocketAccess{options_.unix_mode, options_.unix_group};
  core_ = std::make_unique<Core>(std::move(options_.core));
  service_ = std::make_unique<Service>(*core_);
}

Server::~Server() { shutdown(); }

void Server::start() {
  if (options_.listen.empty() && options_.unix_sockets.empty()) {
    throw std::runtime_error("nothing to listen on");
  }
  grpc::ServerBuilder builder;
  std::vector<std::unique_ptr<int>> ports;
  for (const auto &addr : options_.listen) {
    ports.push_back(std::make_unique<int>(0));
    builder.AddListeningPort(addr, grpc::InsecureServerCredentials(),
                             ports.back().get());
  }
  for (const auto &path : options_.unix_sockets) {
    prepare_unix_socket(path, options_.unix_mode, options_.unix_group);
    builder.AddListeningPort("unix:" + path, grpc::InsecureServerCredentials());
  }
  builder.RegisterService(service_.get());
  server_ = builder.BuildAndStart();
  if (!server_) {
    throw std::runtime_error("failed to start the gRPC server");
  }
  for (std::size_t i = 0; i < options_.listen.size(); ++i) {
    const auto &addr = options_.listen[i];
    if (*ports[i] == 0) {
      server_->Shutdown();
      server_.reset();
      throw std::runtime_error("cannot listen on " + addr);
    }
    addresses_.push_back(addr.substr(0, addr.rfind(':') + 1) +
                         std::to_string(*ports[i]));
  }
  for (const auto &path : options_.unix_sockets) {
    try {
      set_unix_socket_access(path, options_.unix_mode, options_.unix_group);
    } catch (const std::exception &) {
      server_->Shutdown();
      server_.reset();
      throw;
    }
    addresses_.push_back("unix:" + path);
  }
  core_->set_listen(addresses_);
  for (const auto &a : addresses_) {
    spdlog::info("listening on {}", a);
  }
}

void Server::shutdown() {
  if (stopped_) {
    return;
  }
  stopped_ = true;
  service_->cancel_all();
  if (server_) {
    server_->Shutdown(std::chrono::system_clock::now() +
                      std::chrono::seconds(2));
    server_->Wait();
  }
  core_->shutdown();
  for (const auto &path : options_.unix_sockets) {
    std::error_code ec;
    fs::remove(path, ec);
  }
}

} // namespace sdrstreamd
