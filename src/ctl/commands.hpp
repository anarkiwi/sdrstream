#pragma once

#include "sdrstream/client.hpp"

#include <CLI/CLI.hpp>

#include <functional>
#include <iosfwd>
#include <memory>
#include <stdexcept>
#include <string>

namespace sdrstream::ctl {

// A command line or config error; exit status 2.
class UsageError : public std::runtime_error {
public:
  using std::runtime_error::runtime_error;
};

// A stop was requested while waiting; exit status 130.
class Interrupted : public std::runtime_error {
public:
  Interrupted() : std::runtime_error("interrupted") {}
};

// What every subcommand shares: the parsed global options, the output
// streams, and the action the chosen subcommand registered.
struct Context {
  std::string server = "unix:///run/sdrstream/sdrstream.sock";
  std::ostream &out;
  std::ostream &err;
  std::function<int()> action;

  std::unique_ptr<Client> connect() const {
    return std::make_unique<Client>(server);
  }
};

// Each adds one subcommand (or a group of them) that sets ctx.action when
// selected.
void add_devices(CLI::App &app, Context &ctx);
void add_status(CLI::App &app, Context &ctx);
void add_events(CLI::App &app, Context &ctx);
void add_call(CLI::App &app, Context &ctx);
void add_radio(CLI::App &app, Context &ctx);
void add_tune(CLI::App &app, Context &ctx);
void add_time(CLI::App &app, Context &ctx);
void add_stream(CLI::App &app, Context &ctx);
void add_seq(CLI::App &app, Context &ctx);
void add_pending(CLI::App &app, Context &ctx);
void add_driver_access(CLI::App &app, Context &ctx);
void add_rx(CLI::App &app, Context &ctx);
void add_tx(CLI::App &app, Context &ctx);

// A subcommand whose positional arguments are never taken for a parent's
// subcommand names.
inline CLI::App *add_sub(CLI::App &parent, const std::string &name,
                         const std::string &description) {
  auto *cmd = parent.add_subcommand(name, description);
  cmd->subcommand_fallthrough(false);
  return cmd;
}

// True if the reply, or any nested sequence step reply, is an error.
bool has_error(const v1::Reply &reply);

// Write msg as one YAML document.
void print_yaml(std::ostream &out, const google::protobuf::Message &msg);

// Wait for a reply; throws Interrupted if a stop is requested first.
v1::Reply wait_reply(std::future<v1::Reply> &f);

// Send one request on a new session, print its reply and return the exit
// status: 0, or 1 if the reply is an error.
int run_request(Context &ctx, v1::Request req);

} // namespace sdrstream::ctl
