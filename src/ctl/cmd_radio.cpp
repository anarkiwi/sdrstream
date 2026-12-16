#include "commands.hpp"
#include "options.hpp"

#include "sdrstream/common/time.hpp"

#include <cmath>

namespace sdrstream::ctl {

namespace {

void require_radio(const std::string &id) {
  if (id.empty()) {
    throw UsageError("a radio id is needed (-r/--radio or radio_id in the "
                     "config)");
  }
}

struct Timed {
  std::string at;
  std::string clock;
};

void add_timing(CLI::App *cmd, Timed &t) {
  cmd->add_option("--at", t.at,
                  "When: +SECONDS (relative), SECONDS since the epoch, or pps");
  cmd->add_option("--clock", t.clock,
                  "host or device (default: device for relative times and "
                  "pps, host for absolute)");
}

void apply_timing(v1::Request &req, const Timed &t) {
  if (!t.at.empty()) {
    *req.mutable_at() = parse_timing(t.at, t.clock);
  } else if (!t.clock.empty()) {
    throw UsageError("--clock needs --at");
  }
}

} // namespace

void add_radio(CLI::App &app, Context &ctx) {
  auto *radio =
      add_sub(app, "radio", "Open, configure, close or inspect a radio");
  radio->require_subcommand(1);

  auto open_opts = std::make_shared<RadioOptions>();
  auto *open = add_sub(*radio, "open",
                       "Open a radio that stays open after this command");
  add_radio_options(open, *open_opts);
  open->callback([&ctx, open_opts] {
    ctx.action = [&ctx, open_opts] {
      auto cmd = load_radio(*open_opts);
      require_radio(cmd.radio_id());
      cmd.set_lifetime(v1::PERSISTENT);
      v1::Request req;
      *req.mutable_radio_open() = std::move(cmd);
      return run_request(ctx, std::move(req));
    };
  });

  auto conf_opts = std::make_shared<RadioOptions>();
  auto *conf = add_sub(*radio, "configure",
                       "Change an open radio's channels, settings or format");
  add_radio_options(conf, *conf_opts);
  conf->callback([&ctx, conf_opts] {
    ctx.action = [&ctx, conf_opts] {
      auto cmd = to_configure(load_radio(*conf_opts));
      require_radio(cmd.radio_id());
      v1::Request req;
      *req.mutable_radio_configure() = std::move(cmd);
      return run_request(ctx, std::move(req));
    };
  });

  auto close_id = std::make_shared<std::string>();
  auto *close = add_sub(*radio, "close", "Close a radio and its streams");
  close->add_option("-r,--radio", *close_id, "Radio id")->required();
  close->callback([&ctx, close_id] {
    ctx.action = [&ctx, close_id] {
      v1::Request req;
      req.mutable_radio_close()->set_radio_id(*close_id);
      return run_request(ctx, std::move(req));
    };
  });

  auto info_id = std::make_shared<std::string>();
  auto *info =
      add_sub(*radio, "info", "Show a radio's capabilities, ranges and state");
  info->add_option("-r,--radio", *info_id, "Radio id")->required();
  info->callback([&ctx, info_id] {
    ctx.action = [&ctx, info_id] {
      v1::Request req;
      req.mutable_radio_info()->set_radio_id(*info_id);
      return run_request(ctx, std::move(req));
    };
  });
}

void add_tune(CLI::App &app, Context &ctx) {
  struct Opts {
    std::string radio;
    std::string freq;
    std::vector<std::string> channels;
    std::string direction;
    std::string lo_offset;
    Timed timed;
  };
  auto o = std::make_shared<Opts>();
  auto *cmd = add_sub(app, "tune", "Tune a radio's channels");
  cmd->add_option("-r,--radio", o->radio, "Radio id")->required();
  cmd->add_option("freq", o->freq, "Frequency, Hz (1090M, 1.09e9)")->required();
  cmd->add_option("--channel", o->channels,
                  "Channels (default: every active channel)")
      ->allow_extra_args(false);
  cmd->add_option("--direction", o->direction, "rx (default) or tx");
  cmd->add_option("--lo-offset", o->lo_offset, "LO offset, Hz");
  add_timing(cmd, o->timed);
  cmd->callback([&ctx, o] {
    ctx.action = [&ctx, o] {
      v1::Request req;
      auto *t = req.mutable_tune();
      t->set_radio_id(o->radio);
      t->set_freq(parse_number(o->freq));
      if (!o->direction.empty()) {
        t->set_direction(parse_direction(o->direction));
      }
      for (auto c : parse_channels(o->channels)) {
        t->add_channels(c);
      }
      if (!o->lo_offset.empty()) {
        t->set_lo_offset(parse_number(o->lo_offset));
      }
      apply_timing(req, o->timed);
      return run_request(ctx, std::move(req));
    };
  });
}

void add_time(CLI::App &app, Context &ctx) {
  auto *time = add_sub(app, "time", "Read or set a radio's hardware time");
  time->require_subcommand(1);

  struct GetOpts {
    std::string radio;
    std::string what;
  };
  auto g = std::make_shared<GetOpts>();
  auto *get = add_sub(*time, "get", "Read the device time");
  get->add_option("-r,--radio", g->radio, "Radio id")->required();
  get->add_option("--what", g->what, "Driver time source name");
  get->callback([&ctx, g] {
    ctx.action = [&ctx, g] {
      v1::Request req;
      req.mutable_get_time()->set_radio_id(g->radio);
      req.mutable_get_time()->set_what(g->what);
      return run_request(ctx, std::move(req));
    };
  });

  struct SetOpts {
    std::string radio;
    std::string time;
    std::string what;
    bool pps = false;
  };
  auto s = std::make_shared<SetOpts>();
  auto *set = add_sub(*time, "set", "Set the device time");
  set->add_option("-r,--radio", s->radio, "Radio id")->required();
  set->add_option("time", s->time,
                  "Seconds, or now for the host clock (the next whole second "
                  "with --pps)")
      ->required();
  set->add_option("--what", s->what, "Driver time source name");
  set->add_flag("--pps", s->pps, "Set the time at the next PPS edge");
  set->callback([&ctx, s] {
    ctx.action = [&ctx, s] {
      int64_t ns = 0;
      if (s->time == "now") {
        ns = host_now_ns();
        if (s->pps) {
          ns = (ns / 1000000000LL + 1) * 1000000000LL;
        }
      } else {
        ns = static_cast<int64_t>(std::llround(parse_number(s->time) * 1e9));
      }
      v1::Request req;
      auto *t = req.mutable_set_time();
      t->set_radio_id(s->radio);
      t->set_time_ns(ns);
      t->set_what(s->what);
      t->set_at_next_pps(s->pps);
      return run_request(ctx, std::move(req));
    };
  });
}

} // namespace sdrstream::ctl
