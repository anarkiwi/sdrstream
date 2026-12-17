#include "zmqtool.hpp"

#include <CLI/CLI.hpp>
#include <zlib.h>
#include <zmq.hpp>

#include <algorithm>
#include <chrono>
#include <cstring>
#include <fstream>
#include <stdexcept>

namespace sdrstream::zmqtool {

namespace {

using Clock = std::chrono::steady_clock;
using json = nlohmann::json;

template <typename T> void put(std::string &out, T v) {
  out.append(reinterpret_cast<const char *>(&v), sizeof(v));
}

std::string to_hex(std::string_view bytes) {
  static const char digits[] = "0123456789abcdef";
  std::string out;
  for (unsigned char c : bytes) {
    out.push_back(digits[c >> 4]);
    out.push_back(digits[c & 0xf]);
  }
  return out;
}

std::string from_hex(const std::string &hex) {
  if (hex.size() % 2 != 0) {
    throw std::invalid_argument("odd-length hex string");
  }
  std::string out;
  for (size_t i = 0; i < hex.size(); i += 2) {
    out.push_back(static_cast<char>(std::stoi(hex.substr(i, 2), nullptr, 16)));
  }
  return out;
}

// Logs counts and rates to a stream at most once a second.
class Progress {
public:
  Progress(std::ostream &err, std::string what)
      : err_(err), what_(std::move(what)), start_(Clock::now()), last_(start_) {
  }
  void add(size_t items) {
    ++messages_;
    items_ += items;
    if (Clock::now() - last_ >= std::chrono::seconds(1)) {
      report();
      last_ = Clock::now();
    }
  }
  void report() const {
    double secs = std::chrono::duration<double>(Clock::now() - start_).count();
    err_ << what_ << ": " << messages_ << " messages, " << items_ << " items, "
         << static_cast<uint64_t>(secs > 0 ? items_ / secs : 0) << " items/s"
         << std::endl;
  }
  uint64_t messages() const { return messages_; }
  uint64_t items() const { return items_; }

private:
  std::ostream &err_;
  std::string what_;
  Clock::time_point start_;
  Clock::time_point last_;
  uint64_t messages_ = 0;
  uint64_t items_ = 0;
};

struct PubOptions {
  std::string endpoint;
  std::string format = "cf32";
  uint64_t items = 1000;
  uint64_t per_message = 100;
  uint64_t start = 0;
  bool tags = false;
  std::vector<std::string> tag_specs;
  std::vector<std::string> tag_only_specs;
  std::string socket = "pub";
  bool connect = false;
  int wait_ms = 0;
  int linger_ms = 5000;
  std::string compress = "none";
};

struct SubOptions {
  std::string endpoint;
  std::string format = "cf32";
  size_t channels = 1;
  std::string socket = "sub";
  bool bind = false;
  bool tags = false;
  uint64_t count = 0;
  uint64_t items = 0;
  int timeout_ms = 5000;
  size_t first = 4;
  std::string output;
  std::string compress = "none";
};

std::vector<wire::Tag> parse_tags(const std::vector<std::string> &specs) {
  std::vector<wire::Tag> tags;
  for (const auto &s : specs) {
    tags.push_back(parse_tag(s));
  }
  std::stable_sort(tags.begin(), tags.end(), [](const auto &a, const auto &b) {
    return a.offset < b.offset;
  });
  return tags;
}

// Tags from the front of a sorted list with offsets below end.
std::vector<wire::Tag> take_before(std::vector<wire::Tag> &tags, uint64_t end) {
  auto it = std::find_if(tags.begin(), tags.end(),
                         [&](const auto &t) { return t.offset >= end; });
  std::vector<wire::Tag> out(std::make_move_iterator(tags.begin()),
                             std::make_move_iterator(it));
  tags.erase(tags.begin(), it);
  return out;
}

int pub(const PubOptions &o, std::ostream &err) {
  v1::SampleFormat format = parse_format(o.format);
  if (o.per_message == 0) {
    throw std::invalid_argument("--per-message must be positive");
  }
  std::vector<wire::Tag> tags = parse_tags(o.tag_specs);
  std::vector<wire::Tag> tag_only = parse_tags(o.tag_only_specs);
  if (!o.tags && !(tags.empty() && tag_only.empty())) {
    throw std::invalid_argument("tags need --tags framing");
  }
  bool is_pub = o.socket == "pub";
  if (!is_pub && o.socket != "push") {
    throw std::invalid_argument("--socket is pub or push");
  }
  zmq::context_t ctx;
  zmq::socket_t sock(ctx, is_pub ? ZMQ_XPUB : ZMQ_PUSH);
  sock.set(zmq::sockopt::linger, o.linger_ms);
  sock.set(zmq::sockopt::sndhwm, 0);
  if (!is_pub && o.wait_ms > 0) {
    sock.set(zmq::sockopt::sndtimeo, o.wait_ms);
  }
  if (o.connect) {
    sock.connect(o.endpoint);
  } else {
    sock.bind(o.endpoint);
  }
  err << "pub: " << sock.get(zmq::sockopt::last_endpoint) << std::endl;
  if (is_pub && o.wait_ms > 0) {
    zmq::pollitem_t item{sock.handle(), 0, ZMQ_POLLIN, 0};
    zmq::poll(&item, 1, std::chrono::milliseconds(o.wait_ms));
    if (!(item.revents & ZMQ_POLLIN)) {
      err << "pub: no subscriber" << std::endl;
      return 1;
    }
    zmq::message_t sub;
    (void)sock.recv(sub);
  }
  wire::Codec codec(wire::parse_compression(o.compress));
  Progress progress(err, "pub");
  auto send = [&](uint64_t offset, const std::vector<wire::Tag> &t,
                  std::string_view items) {
    const std::string m = wire::encode_message(offset, t, items, o.tags);
    if (!sock.send(zmq::buffer(codec.compress(m)))) {
      throw std::runtime_error("send timed out");
    }
    progress.add(items.size() / wire::sample_size(format));
  };
  const uint64_t end = o.start + o.items;
  for (uint64_t at = o.start; at < end; at += o.per_message) {
    uint64_t n = std::min(o.per_message, end - at);
    for (auto &t : take_before(tag_only, at + n)) {
      send(t.offset, {t}, "");
    }
    send(at, take_before(tags, at + n), pattern(format, at, n));
  }
  for (auto &t : tag_only) {
    send(t.offset, {t}, "");
  }
  if (!tags.empty()) {
    send(end, tags, "");
  }
  progress.report();
  return 0;
}

int sub(const SubOptions &o, std::ostream &out, std::ostream &err) {
  v1::SampleFormat format = parse_format(o.format);
  const size_t ss = wire::sample_size(format);
  const size_t item_size = ss * o.channels;
  if (item_size == 0) {
    throw std::invalid_argument("--channels must be positive");
  }
  bool is_sub = o.socket == "sub";
  if (!is_sub && o.socket != "pull") {
    throw std::invalid_argument("--socket is sub or pull");
  }
  zmq::context_t ctx;
  zmq::socket_t sock(ctx, is_sub ? ZMQ_SUB : ZMQ_PULL);
  sock.set(zmq::sockopt::linger, 0);
  if (is_sub) {
    sock.set(zmq::sockopt::subscribe, "");
  }
  if (o.bind) {
    sock.bind(o.endpoint);
  } else {
    sock.connect(o.endpoint);
  }
  err << "sub: " << sock.get(zmq::sockopt::last_endpoint) << std::endl;
  std::ofstream payload;
  if (!o.output.empty()) {
    payload.open(o.output, std::ios::binary);
    if (!payload) {
      throw std::runtime_error("cannot write " + o.output);
    }
  }
  wire::Codec codec(wire::parse_compression(o.compress));
  Progress progress(err, "sub");
  auto done = [&] {
    return (o.count > 0 && progress.messages() >= o.count) ||
           (o.items > 0 && progress.items() >= o.items);
  };
  while (!done()) {
    zmq::pollitem_t item{sock.handle(), 0, ZMQ_POLLIN, 0};
    zmq::poll(&item, 1, std::chrono::milliseconds(o.timeout_ms));
    if (!(item.revents & ZMQ_POLLIN)) {
      break;
    }
    zmq::message_t msg;
    (void)sock.recv(msg);
    wire::Message m = wire::decode_message(
        codec.decompress(std::string_view(static_cast<const char *>(msg.data()),
                                          msg.size())),
        o.tags);
    if (m.items.size() % item_size != 0) {
      throw std::invalid_argument("message is not whole items");
    }
    size_t n = m.items.size() / item_size;
    json j;
    j["offset"] = m.offset;
    j["n"] = n;
    j["tags"] = json::array();
    for (const auto &t : m.tags) {
      j["tags"].push_back(
          {{"offset", t.offset}, {"key", t.key}, {"value", to_json(t.value)}});
    }
    j["crc32"] = crc32(0, reinterpret_cast<const Bytef *>(m.items.data()),
                       static_cast<uInt>(m.items.size()));
    size_t k = std::min(o.first, m.items.size() / ss);
    std::vector<float> first(2 * k);
    wire::convert(format, m.items.data(), v1::CF32, first.data(), k);
    j["first"] = first;
    out << j.dump() << std::endl;
    if (payload) {
      payload.write(m.items.data(),
                    static_cast<std::streamsize>(m.items.size()));
    }
    progress.add(n);
  }
  progress.report();
  return (o.count > 0 || o.items > 0) && !done() ? 1 : 0;
}

} // namespace

std::string pattern(v1::SampleFormat format, uint64_t first, size_t n) {
  std::string out;
  out.reserve(n * wire::sample_size(format));
  for (uint64_t k = first; k < first + n; ++k) {
    switch (format) {
    case v1::CF32:
      put(out, static_cast<float>(k));
      put(out, -static_cast<float>(k));
      break;
    case v1::CS16:
      put(out, static_cast<int16_t>(k & 0x7fff));
      put(out, static_cast<int16_t>(-static_cast<int16_t>(k & 0x7fff)));
      break;
    case v1::CS8:
      put(out, static_cast<int8_t>(k & 0x7f));
      put(out, static_cast<int8_t>(-static_cast<int8_t>(k & 0x7f)));
      break;
    default:
      put(out, static_cast<uint8_t>(k & 0xff));
      put(out, static_cast<uint8_t>(255 - (k & 0xff)));
      break;
    }
  }
  return out;
}

v1::SampleFormat parse_format(const std::string &name) {
  for (auto f : {v1::CF32, v1::CS16, v1::CS8, v1::CU8}) {
    std::string n = v1::SampleFormat_Name(f);
    std::transform(n.begin(), n.end(), n.begin(), ::tolower);
    if (name == n) {
      return f;
    }
  }
  throw std::invalid_argument("unknown format " + name);
}

json to_json(const v1::Value &v) {
  switch (v.v_case()) {
  case v1::Value::kB:
    return {{"type", "bool"}, {"value", v.b()}};
  case v1::Value::kI:
    return {{"type", "long"}, {"value", v.i()}};
  case v1::Value::kU:
    return {{"type", "uint64"}, {"value", v.u()}};
  case v1::Value::kD:
    return {{"type", "double"}, {"value", v.d()}};
  case v1::Value::kS:
    return {{"type", "symbol"}, {"value", v.s()}};
  case v1::Value::kRaw:
    return {{"type", "raw"}, {"value", to_hex(v.raw())}};
  case v1::Value::kC:
    return {{"type", "complex"}, {"value", {v.c().re(), v.c().im()}}};
  case v1::Value::kTuple: {
    json items = json::array();
    for (const auto &item : v.tuple().items()) {
      items.push_back(to_json(item));
    }
    return {{"type", "tuple"}, {"value", items}};
  }
  case v1::Value::kDict: {
    json items = json::object();
    for (const auto &[k, item] : v.dict().items()) {
      items[k] = to_json(item);
    }
    return {{"type", "dict"}, {"value", items}};
  }
  case v1::Value::kNil:
  case v1::Value::V_NOT_SET:
    break;
  }
  return {{"type", "null"}};
}

v1::Value from_json(const json &j) {
  v1::Value v;
  const std::string type = j.at("type").get<std::string>();
  if (type == "null") {
    v.mutable_nil();
    return v;
  }
  const json &x = j.at("value");
  if (type == "bool") {
    v.set_b(x.get<bool>());
  } else if (type == "long") {
    v.set_i(x.get<int64_t>());
  } else if (type == "uint64") {
    v.set_u(x.get<uint64_t>());
  } else if (type == "double") {
    v.set_d(x.get<double>());
  } else if (type == "symbol") {
    v.set_s(x.get<std::string>());
  } else if (type == "raw") {
    v.set_raw(from_hex(x.get<std::string>()));
  } else if (type == "complex") {
    v.mutable_c()->set_re(x.at(0).get<double>());
    v.mutable_c()->set_im(x.at(1).get<double>());
  } else if (type == "tuple") {
    v.mutable_tuple();
    for (const auto &item : x) {
      *v.mutable_tuple()->add_items() = from_json(item);
    }
  } else if (type == "dict") {
    v.mutable_dict();
    for (const auto &[k, item] : x.items()) {
      (*v.mutable_dict()->mutable_items())[k] = from_json(item);
    }
  } else {
    throw std::invalid_argument("unknown value type " + type);
  }
  return v;
}

wire::Tag parse_tag(const std::string &spec) {
  size_t a = spec.find(':');
  size_t b = a == std::string::npos ? a : spec.find(':', a + 1);
  size_t c = b == std::string::npos ? b : spec.find(':', b + 1);
  if (c == std::string::npos) {
    throw std::invalid_argument("tag is OFFSET:KEY:TYPE:VALUE: " + spec);
  }
  wire::Tag tag;
  tag.offset = std::stoull(spec.substr(0, a));
  tag.key = spec.substr(a + 1, b - a - 1);
  std::string type = spec.substr(b + 1, c - b - 1);
  std::string value = spec.substr(c + 1);
  if (type == "bool") {
    if (value != "true" && value != "false") {
      throw std::invalid_argument("bool is true or false: " + value);
    }
    tag.value.set_b(value == "true");
  } else if (type == "long") {
    tag.value.set_i(std::stoll(value));
  } else if (type == "uint64") {
    tag.value.set_u(std::stoull(value));
  } else if (type == "double") {
    tag.value.set_d(std::stod(value));
  } else if (type == "symbol") {
    tag.value.set_s(value);
  } else if (type == "complex") {
    size_t comma = value.find(',');
    if (comma == std::string::npos) {
      throw std::invalid_argument("complex is RE,IM: " + value);
    }
    tag.value.mutable_c()->set_re(std::stod(value.substr(0, comma)));
    tag.value.mutable_c()->set_im(std::stod(value.substr(comma + 1)));
  } else if (type == "time") {
    tag.value = wire::time_value(std::stoll(value));
  } else if (type == "json") {
    tag.value = from_json(json::parse(value));
  } else {
    throw std::invalid_argument("unknown tag type " + type);
  }
  return tag;
}

int run(int argc, const char *const *argv, std::ostream &out,
        std::ostream &err) {
  CLI::App app("Send or receive GNU Radio zeromq sink messages");
  app.require_subcommand(1);
  PubOptions po;
  auto *p = app.add_subcommand("pub", "send a deterministic test pattern");
  p->add_option("endpoint", po.endpoint, "zmq endpoint")->required();
  p->add_option("--format", po.format, "cf32, cs16, cs8 or cu8");
  p->add_option("--items", po.items, "samples to send");
  p->add_option("--per-message", po.per_message, "samples per message");
  p->add_option("--start", po.start, "offset of the first sample");
  p->add_flag("--tags", po.tags, "pass_tags framing");
  p->add_option("--tag", po.tag_specs,
                "OFFSET:KEY:TYPE:VALUE, on the message holding OFFSET");
  p->add_option("--tag-only", po.tag_only_specs,
                "OFFSET:KEY:TYPE:VALUE, in its own message without samples");
  p->add_option("--socket", po.socket, "pub or push");
  p->add_flag("--connect", po.connect, "connect instead of binding");
  p->add_option("--wait-subscriber-ms", po.wait_ms,
                "wait for a subscriber (pub) or peer (push) before sending");
  p->add_option("--linger-ms", po.linger_ms,
                "time to deliver queued messages at exit");
  p->add_option("--compress", po.compress,
                "none, zstd or zstd:LEVEL: each message as a zstd frame");
  SubOptions so;
  auto *s = app.add_subcommand("sub", "print one JSON object per message");
  s->add_option("endpoint", so.endpoint, "zmq endpoint")->required();
  s->add_option("--format", so.format, "cf32, cs16, cs8 or cu8");
  s->add_option("--channels", so.channels, "samples per item");
  s->add_option("--socket", so.socket, "sub or pull");
  s->add_flag("--bind", so.bind, "bind instead of connecting");
  s->add_flag("--tags", so.tags, "pass_tags framing");
  s->add_option("--count", so.count, "messages to receive; 0 for no limit");
  s->add_option("--items", so.items, "items to receive; 0 for no limit");
  s->add_option("--timeout-ms", so.timeout_ms,
                "give up after this long without a message");
  s->add_option("--first", so.first, "samples to print from each message");
  s->add_option("--output", so.output, "write the received samples here");
  s->add_option("--compress", so.compress,
                "none, zstd or zstd:LEVEL: messages are zstd frames");
  try {
    app.parse(argc, argv);
  } catch (const CLI::ParseError &e) {
    return app.exit(e, out, err);
  }
  try {
    if (*p) {
      return pub(po, err);
    }
    return sub(so, out, err);
  } catch (const std::exception &e) {
    err << "error: " << e.what() << std::endl;
    return 2;
  }
}

} // namespace sdrstream::zmqtool
