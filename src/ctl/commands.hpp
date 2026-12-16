#pragma once

#include "sdrstream/client.hpp"

#include <CLI/CLI.hpp>

#include <functional>
#include <iosfwd>
#include <memory>
#include <string>

namespace sdrstream::ctl {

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

// Each adds one subcommand that sets ctx.action when selected.
void add_devices(CLI::App &app, Context &ctx);
void add_status(CLI::App &app, Context &ctx);
void add_events(CLI::App &app, Context &ctx);
void add_call(CLI::App &app, Context &ctx);

// True if the reply, or any nested sequence step reply, is an error.
bool has_error(const v1::Reply &reply);

// Write msg as one YAML document.
void print_yaml(std::ostream &out, const google::protobuf::Message &msg);

} // namespace sdrstream::ctl
