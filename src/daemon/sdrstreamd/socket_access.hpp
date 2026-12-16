#pragma once

#include <optional>
#include <string>
#include <sys/types.h>

namespace sdrstreamd {

// Who may connect to the Unix sockets the server makes: its gRPC sockets
// and ipc:// data endpoints.
struct SocketAccess {
  mode_t mode = 0660;
  std::optional<gid_t> group;
};

// Apply the mode and group to a path. Throws std::runtime_error.
void set_unix_socket_access(const std::string &path, mode_t mode,
                            std::optional<gid_t> group);

// The path of an ipc:// endpoint, or empty for any other.
std::string ipc_path(const std::string &endpoint);

// A directory mode that lets whoever the socket mode admits reach it:
// rwx for the owner, r-x for the group and others if the mode gives
// them any access.
mode_t unix_dir_mode(mode_t socket_mode);

// An octal permission mode such as 0660 or 666. Throws
// std::invalid_argument.
mode_t parse_unix_mode(const std::string &text);

// A group name or numeric gid. Throws std::invalid_argument if unknown.
gid_t parse_unix_group(const std::string &text);

} // namespace sdrstreamd
