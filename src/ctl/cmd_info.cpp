#include "commands.hpp"

#include "ctl.hpp"
#include "options.hpp"

#include <mutex>
#include <ostream>

namespace sdrstream::ctl {

void add_devices(CLI::App &app, Context &ctx) {
  auto *cmd = app.add_subcommand("devices", "List devices the server sees");
  auto filter = std::make_shared<std::string>();
  auto backend = std::make_shared<std::string>();
  cmd->add_option("--filter", *filter,
                  "Driver args filter, e.g. driver=rtlsdr");
  cmd->add_option("--backend", *backend, "Only this backend: soapy or uhd");
  cmd->callback([&ctx, filter, backend] {
    ctx.action = [&ctx, filter, backend] {
      v1::EnumerateRequest req;
      req.set_filter(*filter);
      if (!backend->empty()) {
        req.set_backend(parse_backend(*backend));
      }
      print_yaml(ctx.out, ctx.connect()->enumerate(req));
      return 0;
    };
  });
}

void add_status(CLI::App &app, Context &ctx) {
  auto *cmd = app.add_subcommand("status", "Show server state");
  cmd->callback([&ctx] {
    ctx.action = [&ctx] {
      print_yaml(ctx.out, ctx.connect()->status());
      return 0;
    };
  });
}

void add_events(CLI::App &app, Context &ctx) {
  auto *cmd = app.add_subcommand("events", "Print notices until interrupted");
  auto radios = std::make_shared<std::vector<std::string>>();
  cmd->add_option("--radio", *radios, "Only notices for these radio ids");
  cmd->callback([&ctx, radios] {
    ctx.action = [&ctx, radios] {
      v1::WatchRequest req;
      for (const auto &r : *radios) {
        req.add_radio_ids(r);
      }
      auto client = ctx.connect();
      std::mutex out_m;
      auto watch = client->watch(req, [&](const v1::Event &ev) {
        std::lock_guard lock(out_m);
        print_yaml(ctx.out, ev);
      });
      for (;;) {
        if (wait_stop(std::chrono::milliseconds(100))) {
          watch->stop();
          return 0;
        }
        if (watch->wait_for(std::chrono::milliseconds(0))) {
          ctx.err << "error: " << ctx.server << ": event stream ended\n";
          return 1;
        }
      }
    };
  });
}

} // namespace sdrstream::ctl
