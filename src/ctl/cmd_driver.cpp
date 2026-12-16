#include "commands.hpp"
#include "options.hpp"

namespace sdrstream::ctl {

namespace {

struct Kind {
  const char *name;
  v1::DriverAccess::Kind kind;
  const char *description;
  const char *name_help;
  bool settable;
  bool addressed; // takes --address
  bool masked;    // takes --mask
  bool channel;   // takes --channel/--direction
  const char *default_type;
};

constexpr Kind kKinds[] = {
    {"setting", v1::DriverAccess::SETTING, "Driver settings", "Setting key",
     true, false, false, true, "string"},
    {"property", v1::DriverAccess::PROPERTY, "Property tree (UHD backend)",
     "Property path", true, false, false, false, "string"},
    {"register", v1::DriverAccess::REGISTER, "Registers", "Register interface",
     true, true, true, false, "uint"},
    {"gpio", v1::DriverAccess::GPIO, "GPIO banks", "GPIO bank", true, false,
     true, false, "uint"},
    {"sensor", v1::DriverAccess::SENSOR, "Sensors (read only)", "Sensor name",
     false, false, false, true, "string"},
};

struct Opts {
  std::string radio;
  std::string name;
  std::string value;
  std::string type;
  std::string address;
  std::string mask;
  std::string direction;
  int64_t channel = -1;
};

void add_op(CLI::App &parent, Context &ctx, const Kind &k,
            v1::DriverAccess::Op op) {
  const char *op_name = op == v1::DriverAccess::GET    ? "get"
                        : op == v1::DriverAccess::SET  ? "set"
                        : op == v1::DriverAccess::LIST ? "list"
                                                       : "exists";
  const char *op_help = op == v1::DriverAccess::GET    ? "Read a value"
                        : op == v1::DriverAccess::SET  ? "Write a value"
                        : op == v1::DriverAccess::LIST ? "List the names"
                                                       : "Check a name exists";
  auto o = std::make_shared<Opts>();
  auto *cmd = add_sub(parent, op_name, op_help);
  cmd->add_option("-r,--radio", o->radio, "Radio id")->required();
  if (op != v1::DriverAccess::LIST || k.kind == v1::DriverAccess::PROPERTY) {
    auto *name = cmd->add_option("name", o->name, k.name_help);
    if (op != v1::DriverAccess::LIST) {
      name->required();
    }
  }
  if (op == v1::DriverAccess::SET) {
    cmd->add_option("value", o->value, "Value")->required();
    cmd->add_option("--type", o->type,
                    std::string("Value type: string, bool, int, uint, double "
                                "(default ") +
                        k.default_type + ")");
  }
  if (k.addressed && op != v1::DriverAccess::LIST) {
    cmd->add_option("--address", o->address, "Register address")->required();
  }
  if (k.masked && op == v1::DriverAccess::SET) {
    cmd->add_option("--mask", o->mask, "Only change these bits");
  }
  if (k.channel) {
    cmd->add_option("--channel", o->channel, "Channel scoped access")
        ->check(CLI::NonNegativeNumber);
    cmd->add_option("--direction", o->direction, "rx (default) or tx");
  }
  cmd->callback([&ctx, o, k, op] {
    ctx.action = [&ctx, o, k, op] {
      v1::Request req;
      auto *a = req.mutable_driver_access();
      a->set_radio_id(o->radio);
      a->set_kind(k.kind);
      a->set_op(op);
      a->set_name(o->name);
      if (!o->address.empty()) {
        a->set_address(parse_uint(o->address));
      }
      if (!o->mask.empty()) {
        a->set_mask(parse_uint(o->mask));
      }
      if (o->channel >= 0) {
        a->set_channel(static_cast<uint32_t>(o->channel));
      }
      if (!o->direction.empty()) {
        a->set_direction(parse_direction(o->direction));
      }
      if (op == v1::DriverAccess::SET) {
        *a->mutable_value() =
            parse_value(o->value, o->type.empty() ? k.default_type : o->type);
      }
      return run_request(ctx, std::move(req));
    };
  });
}

} // namespace

void add_driver_access(CLI::App &app, Context &ctx) {
  for (const auto &k : kKinds) {
    auto *group = add_sub(app, k.name, k.description);
    group->require_subcommand(1);
    add_op(*group, ctx, k, v1::DriverAccess::GET);
    if (k.settable) {
      add_op(*group, ctx, k, v1::DriverAccess::SET);
    }
    add_op(*group, ctx, k, v1::DriverAccess::LIST);
    add_op(*group, ctx, k, v1::DriverAccess::EXISTS);
  }
}

} // namespace sdrstream::ctl
