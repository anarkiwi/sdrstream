#include "sdrstream/common/log.hpp"
#include "sdrstreamd/server.hpp"
#include "sdrstreamd/vendor.hpp"

#include <CLI/CLI.hpp>
#include <spdlog/spdlog.h>

#include <csignal>
#include <cstdlib>
#include <iostream>

int main(int argc, char **argv) {
  CLI::App app{"sdrstreamd: SDR streaming server"};
  std::vector<std::string> listen;
  std::vector<std::string> unix_sockets;
  const char *vendor_env = std::getenv("SDRSTREAM_VENDOR");
  std::string vendor = vendor_env ? vendor_env : "";
  std::string log_level = "info";
  double status_interval = 5.0;
  std::string unix_mode = "0660";
  std::string unix_group;
  app.add_option("--listen", listen, "TCP address host:port to serve on");
  app.add_option("--unix", unix_sockets, "Unix socket path to serve on");
  app.add_option("--unix-mode", unix_mode,
                 "Octal permissions of the Unix sockets, e.g. 0666 for any "
                 "local user")
      ->capture_default_str();
  app.add_option("--unix-group", unix_group,
                 "Group (name or gid) to own the Unix sockets");
  app.add_option("--vendor", vendor,
                 "Vendor directory (uhd/images, bladerf/, soapy/); default "
                 "$SDRSTREAM_VENDOR");
  app.add_option("--log-level", log_level,
                 "trace, debug, info, warn, error, critical or off")
      ->capture_default_str();
  app.add_option("--status-interval", status_interval,
                 "Seconds between status log lines, 0 for none")
      ->capture_default_str()
      ->check(CLI::NonNegativeNumber);
  CLI11_PARSE(app, argc, argv);

  sdrstreamd::ServerOptions options;
  try {
    sdrstream::setup_logging(log_level);
    options.unix_mode = sdrstreamd::parse_unix_mode(unix_mode);
    if (!unix_group.empty()) {
      options.unix_group = sdrstreamd::parse_unix_group(unix_group);
    }
  } catch (const std::exception &e) {
    std::cerr << e.what() << "\n";
    return 2;
  }
  if (listen.empty() && unix_sockets.empty()) {
    listen.push_back("0.0.0.0:50051");
    unix_sockets.push_back("/run/sdrstream/sdrstream.sock");
  }

  sigset_t signals;
  sigemptyset(&signals);
  sigaddset(&signals, SIGINT);
  sigaddset(&signals, SIGTERM);
  pthread_sigmask(SIG_BLOCK, &signals, nullptr);

  options.listen = listen;
  options.unix_sockets = unix_sockets;
  options.core.vendor = sdrstreamd::detect_vendor(vendor);
  options.core.status_interval =
      std::chrono::milliseconds(static_cast<int64_t>(status_interval * 1000));
  sdrstreamd::apply_vendor(options.core.vendor);

  sdrstreamd::Server server(std::move(options));
  try {
    server.start();
  } catch (const std::exception &e) {
    spdlog::critical("{}", e.what());
    return 1;
  }
  int sig = 0;
  sigwait(&signals, &sig);
  spdlog::info("signal {}: shutting down", sig);
  server.shutdown();
  return 0;
}
