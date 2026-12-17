#include "ctl.hpp"

#include "commands.hpp"
#include "sdrstream/common/yaml_proto.hpp"

#include <condition_variable>
#include <mutex>
#include <ostream>

namespace sdrstream::ctl {

namespace {
std::mutex g_stop_m;
std::condition_variable g_stop_cv;
bool g_stop = false;
} // namespace

void request_stop() {
  std::lock_guard lock(g_stop_m);
  g_stop = true;
  g_stop_cv.notify_all();
}

void reset_stop() {
  std::lock_guard lock(g_stop_m);
  g_stop = false;
}

bool stop_requested() {
  std::lock_guard lock(g_stop_m);
  return g_stop;
}

bool wait_stop(std::chrono::milliseconds timeout) {
  std::unique_lock lock(g_stop_m);
  return g_stop_cv.wait_for(lock, timeout, [] { return g_stop; });
}

bool has_error(const v1::Reply &reply) {
  if (reply.has_error()) {
    return true;
  }
  if (reply.has_sequence()) {
    for (const auto &step : reply.sequence().steps()) {
      if (has_error(step)) {
        return true;
      }
    }
  }
  return false;
}

void print_yaml(std::ostream &out, const google::protobuf::Message &msg) {
  out << "---\n" << message_to_yaml_text(msg);
  out.flush();
}

v1::Reply wait_reply(std::future<v1::Reply> &f) {
  while (f.wait_for(std::chrono::milliseconds(50)) !=
         std::future_status::ready) {
    if (stop_requested()) {
      throw Interrupted();
    }
  }
  return f.get();
}

int run_request(Context &ctx, v1::Request req) {
  auto client = ctx.connect();
  auto session = client->session();
  auto f = session->send(std::move(req));
  const auto reply = wait_reply(f);
  print_yaml(ctx.out, reply);
  session->close();
  if (has_error(reply)) {
    if (reply.has_error()) {
      ctx.err << "error: " << v1::Error::Code_Name(reply.error().code()) << ": "
              << reply.error().message() << "\n";
    }
    return 1;
  }
  return 0;
}

int run(int argc, const char *const *argv, std::ostream &out,
        std::ostream &err) {
  CLI::App app{"sdrstreamctl: control an sdrstream server"};
  app.require_subcommand(1);
  // Global options are also accepted after the subcommand.
  app.fallthrough();
  Context ctx{.out = out, .err = err, .action = {}};
  app.add_option("-s,--server", ctx.server,
                 "Server: host:port, unix:/path or unix:///path")
      ->envname("SDRSTREAM_SERVER")
      ->capture_default_str();
  add_devices(app, ctx);
  add_status(app, ctx);
  add_events(app, ctx);
  add_call(app, ctx);
  add_radio(app, ctx);
  add_tune(app, ctx);
  add_time(app, ctx);
  add_stream(app, ctx);
  add_seq(app, ctx);
  add_pending(app, ctx);
  add_driver_access(app, ctx);
  add_rx(app, ctx);
  add_tx(app, ctx);
  try {
    app.parse(argc, argv);
  } catch (const CLI::ParseError &e) {
    return app.exit(e, out, err);
  }
  try {
    return ctx.action();
  } catch (const UsageError &e) {
    err << "error: " << e.what() << "\n";
    return 2;
  } catch (const Interrupted &) {
    err << "interrupted\n";
    return 130;
  } catch (const RpcError &e) {
    err << "error: " << ctx.server << ": " << e.what() << "\n";
  } catch (const std::exception &e) {
    err << "error: " << e.what() << "\n";
  }
  return 1;
}

} // namespace sdrstream::ctl
