#pragma once

#include "sdrstreamd/device.hpp"
#include "sdrstreamd/event_bus.hpp"
#include "sdrstreamd/radio_manager.hpp"
#include "sdrstreamd/scheduler.hpp"
#include "sdrstreamd/socket_access.hpp"

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

namespace sdrstreamd {

namespace rtltcp {
struct Command;
}

struct CoreOptions {
  BackendRegistry backends = default_backends();
  v1::VendorStatus vendor;
  // How often to log a status line; zero disables it.
  std::chrono::milliseconds status_interval{5000};
  // Applied to the ipc:// endpoints data streams bind.
  std::optional<SocketAccess> ipc_access;
};

class DataStream;
class RtlTcpStream;
struct SessionState;
struct SeqFrame;
struct Restore;
using SessionPtr = std::shared_ptr<SessionState>;
using EventSink = std::function<void(const v1::Event &)>;
using NoticeSink = std::function<void(const v1::Notice &)>;

// The server without its transport: sessions submit Requests and receive
// Events through a sink. Commands for one radio run in order on that
// radio's executor; sessions dispatch in order on their own thread, which a
// SESSION/ALL barrier or a Sequence holds until it completes. Cancel and
// ListPending are answered as soon as they arrive.
class Core {
public:
  explicit Core(CoreOptions options);
  ~Core();
  Core(const Core &) = delete;
  Core &operator=(const Core &) = delete;

  // The sink is called from any thread, one event at a time, until
  // end_session returns.
  SessionPtr open_session(const std::string &peer, EventSink sink);
  void submit(const SessionPtr &session, v1::Request request);
  // True once every submitted request of the session has been answered.
  bool wait_idle(const SessionPtr &session, std::chrono::milliseconds timeout);
  // Cancel what is outstanding, restore SESSION_END driver values, release
  // SESSION resources and close the sink.
  void end_session(const SessionPtr &session);
  static const std::string &session_id(const SessionPtr &session);

  uint64_t watch(const v1::WatchRequest &request, NoticeSink sink);
  void unwatch(uint64_t id);

  v1::Status status() const;
  const v1::VendorStatus &vendor() const { return options_.vendor; }
  void set_listen(std::vector<std::string> listen);
  bool stopping() const { return stopping_; }
  // End remaining sessions, close every radio, stop the scheduler.
  void shutdown();

private:
  struct Ctx;
  struct RadioResult;
  using Done = std::function<void(v1::Reply)>;

  void dispatcher_loop(const SessionPtr &session);
  void dispatch(const Ctx &ctx, const v1::Request &req, Done done);
  v1::Reply dispatch_sync(const Ctx &ctx, const v1::Request &req);
  void dispatch_open(const Ctx &ctx, const v1::Request &req, Done done);
  void dispatch_radio(const Ctx &ctx, const v1::Request &req, uint64_t seq,
                      Done done);
  void run_turn(const Ctx &ctx, const v1::Request &req, uint64_t seq,
                const std::shared_ptr<Radio> &radio, const Done &done);
  void schedule(const Ctx &ctx, const v1::Request &req, uint64_t seq,
                const std::shared_ptr<Radio> &radio, int64_t deadline_ns,
                const Done &done);
  v1::Reply execute(const Ctx &ctx, const v1::Request &req,
                    const std::shared_ptr<Radio> &radio,
                    v1::Execution::Mode mode, const At &at);
  v1::DriverAccessReply driver_access(const Ctx &ctx,
                                      const std::shared_ptr<Radio> &radio,
                                      const v1::DriverAccess &cmd,
                                      const At &at);
  void close_radio(const std::shared_ptr<Radio> &radio);
  // The device went away: publish RadioLost and close the radio.
  void radio_lost(const std::shared_ptr<Radio> &radio,
                  const std::string &reason);
  std::string radio_for(const v1::Request &req) const;
  v1::SetChannelsReply reopen(const std::shared_ptr<Radio> &radio,
                              const v1::SetChannels &cmd);
  v1::StreamCreateReply stream_create(const Ctx &ctx,
                                      const std::shared_ptr<Radio> &radio,
                                      const v1::StreamCreate &cmd);
  void stream_start(const std::shared_ptr<Radio> &radio, const std::string &id);
  void stream_stop(const std::shared_ptr<Radio> &radio, const std::string &id);
  void stream_delete(const std::shared_ptr<Radio> &radio,
                     const std::string &id);
  std::shared_ptr<RtlTcpStream> make_rtltcp(const std::shared_ptr<Radio> &radio,
                                            const v1::StreamCreate &cmd,
                                            uint32_t channel);
  v1::StreamCreateReply stream_create_tx(const Ctx &ctx,
                                         const std::shared_ptr<Radio> &radio,
                                         const v1::StreamCreate &cmd);
  // A transmit stream's channels: as asked, else the open transmit
  // streamer's, else the configured TX channels, else channel 0.
  std::vector<uint32_t> tx_channels_for(const std::shared_ptr<Radio> &radio,
                                        const v1::StreamCreate &cmd);
  // Reopen the radio's transmit streamer on chans unless it is already.
  void ensure_tx_streamer(const std::shared_ptr<Radio> &radio,
                          const std::vector<uint32_t> &chans);
  // Apply (or ignore) an rtl_tcp client's command on the radio's executor.
  void rtltcp_command(const std::weak_ptr<Radio> &radio,
                      const std::string &stream_id, uint32_t channel,
                      bool allow_control, const std::string &peer,
                      const rtltcp::Command &cmd);
  void rtltcp_notice(const std::string &radio_id, const std::string &stream_id,
                     const std::string &peer, bool connected,
                     const std::string &command);
  std::size_t started_streams(const std::string &radio_id) const;
  void stream_notice(const std::string &radio_id, const std::string &stream_id,
                     v1::StreamStateChange::State state);
  // Run fn on the radio's executor and wait; false if the radio is gone.
  bool run_on(const std::shared_ptr<Radio> &radio, std::function<void()> fn);
  void barrier(const Ctx &ctx, const v1::Request &req, uint64_t seq, Done done);
  RadioResult barrier_on_radio(const std::shared_ptr<Radio> &radio,
                               v1::Barrier::Level level, uint64_t marker);
  void sequence(const Ctx &ctx, const v1::Request &req, Done done);
  v1::Reply cancel(const SessionPtr &session, const v1::Request &req);
  v1::Reply list_pending(const v1::Request &req) const;
  std::vector<v1::PendingCommand> pending() const;
  void run_restores(std::vector<Restore> restores);
  void status_loop();

  CoreOptions options_;
  std::atomic<bool> stopping_{false};
  std::atomic<uint64_t> next_seq_{1};
  std::atomic<uint64_t> next_marker_{1};
  std::atomic<uint64_t> next_session_{1};

  EventBus bus_;
  RadioManager radios_;
  Scheduler scheduler_;
  std::mutex all_barrier_m_;

  mutable std::mutex m_;
  std::vector<std::string> listen_;
  std::map<std::string, std::weak_ptr<SessionState>> sessions_;
  struct StreamEntry {
    std::shared_ptr<DataStream> stream;
    bool rtltcp = false;
    std::string radio_id;
    std::string session;
    v1::Lifetime lifetime = v1::SESSION;
    v1::Direction direction = v1::RX;
    v1::StreamStateChange::State state = v1::StreamStateChange::CREATED;
  };
  std::map<std::string, StreamEntry> streams_;
  // Streams whose StreamCreate is queued: radio id and how many creates, so
  // commands for them that follow go to the same radio.
  std::map<std::string, std::pair<std::string, int>> creating_;

  std::mutex status_m_;
  std::condition_variable status_cv_;
  std::thread status_thread_;
};

} // namespace sdrstreamd
