#include "sdrstreamd/socket_access.hpp"

#include <algorithm>
#include <cctype>
#include <cerrno>
#include <cstring>
#include <grp.h>
#include <stdexcept>
#include <string_view>
#include <sys/stat.h>
#include <unistd.h>

namespace sdrstreamd {

namespace {

bool all_digits(const std::string &s) {
  return !s.empty() && std::all_of(s.begin(), s.end(), [](unsigned char c) {
    return std::isdigit(c);
  });
}

} // namespace

void set_unix_socket_access(const std::string &p, mode_t mode,
                            std::optional<gid_t> group) {
  if (group && chown(p.c_str(), static_cast<uid_t>(-1), *group) != 0) {
    throw std::runtime_error("cannot set the group of " + p + ": " +
                             std::strerror(errno));
  }
  if (chmod(p.c_str(), mode) != 0) {
    throw std::runtime_error("cannot set the mode of " + p + ": " +
                             std::strerror(errno));
  }
}

mode_t unix_dir_mode(mode_t socket_mode) {
  mode_t m = S_IRWXU;
  if ((socket_mode & S_IRWXG) != 0) {
    m |= S_IRGRP | S_IXGRP;
  }
  if ((socket_mode & S_IRWXO) != 0) {
    m |= S_IROTH | S_IXOTH;
  }
  return m;
}

mode_t parse_unix_mode(const std::string &text) {
  const bool octal = !text.empty() && all_digits(text) &&
                     text.find_first_of("89") == std::string::npos;
  const auto v = octal ? std::stoul(text, nullptr, 8) : 0UL;
  if (!octal || v > 07777) {
    throw std::invalid_argument("not an octal mode: '" + text + "'");
  }
  return static_cast<mode_t>(v);
}

gid_t parse_unix_group(const std::string &text) {
  if (all_digits(text)) {
    return static_cast<gid_t>(std::stoul(text));
  }
  if (const auto *gr = text.empty() ? nullptr : getgrnam(text.c_str())) {
    return gr->gr_gid;
  }
  throw std::invalid_argument("unknown group '" + text + "'");
}

std::string ipc_path(const std::string &endpoint) {
  constexpr std::string_view kIpc = "ipc://";
  return endpoint.rfind(kIpc, 0) == 0 ? endpoint.substr(kIpc.size()) : "";
}

} // namespace sdrstreamd
