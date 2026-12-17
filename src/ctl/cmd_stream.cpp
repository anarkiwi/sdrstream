#include "commands.hpp"
#include "ctl.hpp"
#include "options.hpp"

#include "sdrstream/common/yaml_proto.hpp"

#include <algorithm>
#include <cctype>
#include <fstream>
#include <iostream>
#include <mutex>
#include <sstream>

namespace sdrstream::ctl {

namespace {

std::string lower(std::string s) {
  std::transform(s.begin(), s.end(), s.begin(),
                 [](unsigned char c) { return std::tolower(c); });
  return s;
}

v1::ZmqTransport::Socket parse_socket(const std::string &text) {
  const auto t = lower(text);
  if (t == "pub") {
    return v1::ZmqTransport::PUB;
  }
  if (t == "push") {
    return v1::ZmqTransport::PUSH;
  }
  if (t == "sub") {
    return v1::ZmqTransport::SUB;
  }
  if (t == "pull") {
    return v1::ZmqTransport::PULL;
  }
  throw UsageError("unknown socket '" + text + "' (pub, push, sub, pull)");
}

v1::ChannelLayout parse_layout(const std::string &text) {
  const auto t = lower(text);
  if (t == "separate") {
    return v1::SEPARATE;
  }
  if (t == "interleaved") {
    return v1::INTERLEAVED;
  }
  throw UsageError("unknown layout '" + text + "' (separate, interleaved)");
}

void add_stream_id_command(CLI::App &parent, Context &ctx,
                           const std::string &name,
                           const std::string &description,
                           void (*fill)(v1::Request &, const std::string &)) {
  auto id = std::make_shared<std::string>();
  auto *cmd = add_sub(parent, name, description);
  cmd->add_option("stream_id", *id, "Stream id")->required();
  cmd->callback([&ctx, id, fill] {
    ctx.action = [&ctx, id, fill] {
      v1::Request req;
      fill(req, *id);
      return run_request(ctx, std::move(req));
    };
  });
}

} // namespace

v1::StreamCreate build_stream_create(const StreamOptions &o) {
  v1::StreamCreate sc;
  sc.set_stream_id(o.stream_id);
  sc.set_radio_id(o.radio);
  if (!o.direction.empty()) {
    sc.set_direction(parse_direction(o.direction));
  }
  for (auto c : parse_channels(o.channels)) {
    sc.add_channels(c);
  }
  if (!o.layout.empty()) {
    sc.set_layout(parse_layout(o.layout));
  }
  if (!o.format.empty()) {
    sc.set_wire_format(parse_format(o.format));
  }
  sc.set_lifetime(v1::PERSISTENT);
  if (!o.rtltcp.empty()) {
    if (!o.socket.empty() || !o.endpoints.empty() || o.connect || o.tags ||
        !o.compress.empty() || !o.squelch.threshold.empty() ||
        !o.squelch.preset.empty()) {
      throw UsageError("--rtltcp cannot be combined with ZeroMQ options");
    }
    auto *r = sc.mutable_rtltcp();
    r->set_listen(o.rtltcp);
    r->set_allow_control(o.allow_control);
    r->set_tuner_type(o.tuner_type);
    return sc;
  }
  if (o.allow_control || o.tuner_type != 0) {
    throw UsageError("--allow-control and --tuner-type need --rtltcp");
  }
  auto *z = sc.mutable_zmq();
  if (!o.socket.empty()) {
    z->set_socket(parse_socket(o.socket));
  }
  for (const auto &ep : o.endpoints) {
    z->add_endpoints(ep);
  }
  z->set_connect(o.connect);
  z->set_tags(o.tags);
  z->set_hwm(o.hwm);
  z->set_items_per_message(o.items_per_message);
  if (!o.compress.empty()) {
    *z->mutable_compression() = parse_compression(o.compress);
  }
  if (const auto sq = parse_squelch(o.squelch)) {
    *z->mutable_squelch() = *sq;
  }
  return sc;
}

void add_stream(CLI::App &app, Context &ctx) {
  auto *stream = add_sub(app, "stream",
                         "Create, start, stop or delete data "
                         "streams that stay after this command");
  stream->require_subcommand(1);

  auto o = std::make_shared<StreamOptions>();
  auto *create = add_sub(*stream, "create", "Create a data stream");
  create->add_option("stream_id", o->stream_id, "Stream id")->required();
  create->add_option("-r,--radio", o->radio, "Radio id")->required();
  create->add_option("--direction", o->direction, "rx (default) or tx");
  create
      ->add_option("--channels", o->channels,
                   "Channels (default: the radio's streamer channels)")
      ->allow_extra_args(false);
  create->add_option("--layout", o->layout, "separate or interleaved");
  create->add_option("--format", o->format,
                     "Wire format: cf32, cs16, cs8, cu8");
  create->add_option("--socket", o->socket,
                     "ZeroMQ socket: pub, push, "
                     "sub, pull");
  create
      ->add_option("--endpoint", o->endpoints,
                   "ZeroMQ endpoint, one per channel for separate layout "
                   "(default tcp://*:0)")
      ->allow_extra_args(false);
  create->add_flag("--connect", o->connect,
                   "Connect to the endpoints instead of binding them");
  create->add_flag("--tags", o->tags, "GNU Radio pass_tags framing");
  create->add_option("--hwm", o->hwm, "ZeroMQ high water mark");
  create->add_option("--items-per-message", o->items_per_message,
                     "Items per message (default: one driver read)");
  create->add_option("--compress", o->compress,
                     "none, zstd or zstd:LEVEL: each message as a zstd frame "
                     "(receive streams)");
  add_squelch_options(create, o->squelch);
  create->add_option("--rtltcp", o->rtltcp,
                     "Serve rtl_tcp on host:port instead of ZeroMQ");
  create->add_flag("--allow-control", o->allow_control,
                   "Apply rtl_tcp client commands to the radio");
  create->add_option("--tuner-type", o->tuner_type,
                     "rtl_tcp header tuner type (default from the driver)");
  create->callback([&ctx, o] {
    ctx.action = [&ctx, o] {
      v1::Request req;
      *req.mutable_stream_create() = build_stream_create(*o);
      return run_request(ctx, std::move(req));
    };
  });

  add_stream_id_command(*stream, ctx, "start", "Start sending",
                        [](v1::Request &r, const std::string &id) {
                          r.mutable_stream_start()->set_stream_id(id);
                        });
  add_stream_id_command(*stream, ctx, "stop", "Stop sending",
                        [](v1::Request &r, const std::string &id) {
                          r.mutable_stream_stop()->set_stream_id(id);
                        });
  add_stream_id_command(*stream, ctx, "delete", "Delete the stream",
                        [](v1::Request &r, const std::string &id) {
                          r.mutable_stream_delete()->set_stream_id(id);
                        });
}

void add_seq(CLI::App &app, Context &ctx) {
  auto *seq = add_sub(app, "seq", "Run sequences of commands on the server");
  seq->require_subcommand(1);
  auto path = std::make_shared<std::string>();
  auto *run = add_sub(*seq, "run",
                      "Run a Sequence from YAML and print its reply; repeated "
                      "sequences print a progress notice per pass");
  run->add_option("file", *path, "YAML Sequence, or - for stdin")->required();
  run->callback([&ctx, path] {
    ctx.action = [&ctx, path] {
      std::ostringstream text;
      if (*path == "-") {
        text << std::cin.rdbuf();
      } else {
        std::ifstream in(*path);
        if (!in) {
          throw UsageError("cannot read " + *path);
        }
        text << in.rdbuf();
      }
      v1::Request req;
      try {
        yaml_text_to_message(text.str(), *req.mutable_sequence());
      } catch (const YamlError &e) {
        throw UsageError(*path + ": " + e.what());
      }
      auto client = ctx.connect();
      std::mutex out_m;
      uint64_t id = 1;
      req.set_id(id);
      auto session = client->session([&](const v1::Notice &n) {
        if (n.has_sequence_progress() &&
            n.sequence_progress().request_id() == id) {
          std::lock_guard lock(out_m);
          print_yaml(ctx.out, n);
        }
      });
      auto f = session->send(std::move(req));
      v1::Reply reply;
      try {
        reply = wait_reply(f);
      } catch (const Interrupted &) {
        session->close(std::chrono::milliseconds(0));
        throw;
      }
      {
        std::lock_guard lock(out_m);
        print_yaml(ctx.out, reply);
      }
      session->close();
      return has_error(reply) ? 1 : 0;
    };
  });
}

void add_pending(CLI::App &app, Context &ctx) {
  auto *pending = add_sub(app, "pending", "List or cancel timed commands");
  pending->require_subcommand(1);
  auto *list = add_sub(*pending, "list", "List pending timed commands");
  list->callback([&ctx] {
    ctx.action = [&ctx] {
      v1::Request req;
      req.mutable_list_pending();
      return run_request(ctx, std::move(req));
    };
  });
  auto id = std::make_shared<uint64_t>(0);
  auto *cancel = add_sub(*pending, "cancel",
                         "Cancel a pending command or sequence by request id");
  cancel->add_option("request_id", *id, "Request id from pending list")
      ->required();
  cancel->callback([&ctx, id] {
    ctx.action = [&ctx, id] {
      v1::Request req;
      req.mutable_cancel()->set_request_id(*id);
      return run_request(ctx, std::move(req));
    };
  });
}

} // namespace sdrstream::ctl
