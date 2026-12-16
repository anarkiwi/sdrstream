#include "commands.hpp"

#include "ctl.hpp"
#include "sdrstream/common/yaml_proto.hpp"

#include <fstream>
#include <iostream>
#include <sstream>

namespace sdrstream::ctl {

namespace {

std::string read_input(const std::string &path) {
  std::ostringstream buf;
  if (path == "-") {
    buf << std::cin.rdbuf();
    return buf.str();
  }
  std::ifstream in(path);
  if (!in) {
    throw std::runtime_error("cannot read " + path);
  }
  buf << in.rdbuf();
  return buf.str();
}

} // namespace

void add_call(CLI::App &app, Context &ctx) {
  auto *cmd = app.add_subcommand(
      "call", "Send Requests from YAML on one session and print the replies");
  auto path = std::make_shared<std::string>();
  auto timeout = std::make_shared<double>(0);
  cmd->add_option("file", *path,
                  "YAML file of Requests (a list or several documents), or - "
                  "for stdin")
      ->required();
  cmd->add_option("--timeout", *timeout,
                  "Seconds to wait for all replies, 0 for no limit")
      ->check(CLI::NonNegativeNumber);
  cmd->callback([&ctx, path, timeout] {
    ctx.action = [&ctx, path, timeout] {
      std::vector<v1::Request> requests;
      try {
        requests = yaml_text_to_messages<v1::Request>(read_input(*path));
      } catch (const YamlError &e) {
        ctx.err << "error: " << *path << ": " << e.what() << "\n";
        return 2;
      }
      auto client = ctx.connect();
      auto session = client->session();
      std::vector<std::future<v1::Reply>> replies;
      for (auto &req : requests) {
        replies.push_back(session->send(std::move(req)));
      }
      const auto limit =
          std::chrono::steady_clock::now() +
          std::chrono::milliseconds(static_cast<int64_t>(*timeout * 1000));
      int status = 0;
      for (auto &f : replies) {
        while (f.wait_for(std::chrono::milliseconds(100)) !=
               std::future_status::ready) {
          if (stop_requested()) {
            ctx.err << "interrupted\n";
            return 130;
          }
          if (*timeout > 0 && std::chrono::steady_clock::now() > limit) {
            ctx.err << "error: timed out waiting for replies\n";
            return 1;
          }
        }
        const auto reply = f.get();
        print_yaml(ctx.out, reply);
        if (has_error(reply)) {
          status = 1;
        }
      }
      session->close();
      return status;
    };
  });
}

} // namespace sdrstream::ctl
