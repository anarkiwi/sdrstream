#pragma once

#include "sdrstreamd/core.hpp"
#include "sdrstreamd/socket_access.hpp"

#include <memory>
#include <optional>
#include <string>
#include <sys/types.h>
#include <vector>

namespace grpc {
class Server;
}

namespace sdrstreamd {

struct ServerOptions {
  // host:port; port 0 picks a free port.
  std::vector<std::string> listen;
  // Unix socket paths.
  std::vector<std::string> unix_sockets;
  // Mode and group applied to each Unix socket once bound.
  mode_t unix_mode = 0660;
  std::optional<gid_t> unix_group;
  CoreOptions core;
};

// sdrstreamd's gRPC service over TCP and Unix sockets.
class Server {
public:
  explicit Server(ServerOptions options);
  ~Server();
  Server(const Server &) = delete;
  Server &operator=(const Server &) = delete;

  // Throws std::runtime_error if any address cannot be bound.
  void start();
  // As bound: "host:port" with resolved ports, "unix:/path".
  const std::vector<std::string> &addresses() const { return addresses_; }
  void shutdown();
  Core &core() { return *core_; }

private:
  class Service;
  ServerOptions options_;
  std::unique_ptr<Core> core_;
  std::unique_ptr<Service> service_;
  std::unique_ptr<grpc::Server> server_;
  std::vector<std::string> addresses_;
  bool stopped_ = false;
};

// Prepare a Unix socket path: create its directory and remove a stale
// socket. Directories it creates get unix_dir_mode(mode) and the group.
// Throws if the path exists and is not a socket.
void prepare_unix_socket(const std::string &path, mode_t mode = 0660,
                         std::optional<gid_t> group = std::nullopt);

} // namespace sdrstreamd
