#pragma once

#include "sdrstreamd/data_stream.hpp"
#include "sdrstreamd/rtltcp.hpp"
#include "sdrstreamd/rx_path.hpp"

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace sdrstreamd {

// A receive data stream served as rtl_tcp: a TCP server sending one
// channel as CU8 to every connected client, after the 12-byte header, and
// reading 5-byte commands from them.
//
// The reader hands chunks over without blocking into a bounded queue; one
// I/O thread accepts clients, converts each chunk once and appends it to
// every client's bounded send buffer, writes without blocking and reads
// commands. A chunk that does not fit the queue, or a client's buffer, is
// dropped and counted, so a slow client loses data without holding up the
// radio or other clients. Commands go to the hooks as they arrive.
//
// The socket is bound on creation, so its port is known, and listens only
// while the stream is started; stopping it disconnects every client.
class RtlTcpStream : public DataStream, public RxSink {
public:
  struct Hooks {
    // A client connected or disconnected.
    std::function<void(const std::string &peer, bool connected)> client;
    std::function<void(const std::string &peer, const rtltcp::Command &cmd)>
        command;
  };

  static constexpr size_t kQueueDepth = 64;
  static constexpr size_t kClientBufferBytes = 2 << 20;

  // Binds listen ("host:port"; empty is any address, port 0 ephemeral).
  // Throws CommandError.
  RtlTcpStream(std::string id, const std::string &listen, uint32_t channel,
               uint32_t tuner_type, Hooks hooks);
  ~RtlTcpStream() override;
  RtlTcpStream(const RtlTcpStream &) = delete;
  RtlTcpStream &operator=(const RtlTcpStream &) = delete;

  const std::string &sink_id() const override { return id_; }
  void offer(const RxChunkPtr &chunk) override;

  // Start or stop listening; they return once the I/O thread has done so.
  void start() override;
  void stop() override;
  bool started() const override;

  const std::vector<std::string> &endpoints() const override {
    return endpoints_;
  }
  const std::vector<uint32_t> &channels() const override { return channels_; }
  uint32_t item_size() const override { return 2; }
  v1::StreamStats stats() const override;
  uint64_t commands() const { return commands_; }

private:
  struct Client;
  enum class Control { NONE, START, STOP, EXIT };

  void loop();
  void control(Control c);
  void wake();
  bool handle_control();
  void accept_clients();
  void distribute();
  bool read_commands(Client &c);
  bool write_out(Client &c);
  void drop(size_t index);
  void drop_all();
  int bind_socket();

  const std::string id_;
  const std::vector<uint32_t> channels_;
  const std::string header_;
  Hooks hooks_;
  std::vector<std::string> endpoints_;
  std::vector<unsigned char> addr_;
  int listen_fd_ = -1;
  bool listening_ = false;
  int wake_fd_ = -1;
  std::vector<std::unique_ptr<Client>> clients_;

  mutable std::mutex m_;
  std::condition_variable cv_;
  std::deque<RxChunkPtr> queue_;
  Control control_ = Control::NONE;
  std::string control_error_;
  bool started_ = false;

  std::atomic<uint32_t> client_count_{0};
  std::atomic<uint64_t> items_{0};
  std::atomic<uint64_t> bytes_{0};
  std::atomic<uint64_t> dropped_{0};
  std::atomic<uint64_t> commands_{0};
  mutable std::mutex rate_m_;
  int64_t window_start_ns_ = 0;
  uint64_t window_items_ = 0;
  double rate_ = 0;
  std::thread thread_;
};

} // namespace sdrstreamd
