#include "sdrstream/common/yaml_proto.hpp"

#include <google/protobuf/descriptor.h>

#include <charconv>
#include <cmath>
#include <limits>
#include <map>
#include <set>
#include <string_view>

namespace sdrstream {

namespace pb = google::protobuf;
using FD = pb::FieldDescriptor;

YamlError::YamlError(const std::string &path, int line,
                     const std::string &message)
    : std::runtime_error(
          (line > 0 ? "line " + std::to_string(line) + ": " : std::string()) +
          (path.empty() ? std::string() : path + ": ") + message),
      path_(path), line_(line) {}

namespace {

constexpr const char *kBinaryTag = "tag:yaml.org,2002:binary";

[[noreturn]] void fail(const YAML::Node &node, const std::string &path,
                       const std::string &message) {
  const auto mark = node.Mark();
  throw YamlError(path, mark.is_null() ? 0 : mark.line + 1, message);
}

std::string join(const std::string &path, const std::string &name) {
  return path.empty() ? name : path + "." + name;
}

bool quoted(const YAML::Node &node) { return node.Tag() == "!"; }

const std::string &scalar(const YAML::Node &node, const std::string &path,
                          const char *expected) {
  if (!node.IsScalar()) {
    fail(node, path, std::string("expected ") + expected);
  }
  return node.Scalar();
}

const std::string &number_text(const YAML::Node &node, const std::string &path,
                               const char *expected) {
  const auto &s = scalar(node, path, expected);
  if (quoted(node)) {
    fail(node, path, std::string("expected ") + expected + ", got a string");
  }
  return s;
}

bool parse_double_text(const std::string &s, double &out) {
  static const std::map<std::string, double> special = {
      {".inf", std::numeric_limits<double>::infinity()},
      {".Inf", std::numeric_limits<double>::infinity()},
      {".INF", std::numeric_limits<double>::infinity()},
      {"+.inf", std::numeric_limits<double>::infinity()},
      {"+.Inf", std::numeric_limits<double>::infinity()},
      {"+.INF", std::numeric_limits<double>::infinity()},
      {"-.inf", -std::numeric_limits<double>::infinity()},
      {"-.Inf", -std::numeric_limits<double>::infinity()},
      {"-.INF", -std::numeric_limits<double>::infinity()},
      {".nan", std::numeric_limits<double>::quiet_NaN()},
      {".NaN", std::numeric_limits<double>::quiet_NaN()},
      {".NAN", std::numeric_limits<double>::quiet_NaN()},
  };
  if (auto it = special.find(s); it != special.end()) {
    out = it->second;
    return true;
  }
  if (s.empty() ||
      s.find_first_not_of("0123456789+-.eE_") != std::string::npos) {
    return false;
  }
  std::string_view v(s);
  if (!v.empty() && v.front() == '+') {
    v.remove_prefix(1);
  }
  const auto res = std::from_chars(v.data(), v.data() + v.size(), out);
  return res.ec == std::errc() && res.ptr == v.data() + v.size();
}

enum class IntText { ok, out_of_range, invalid };

// Parse an integer literal into a sign and magnitude: decimal, or hex with
// a 0x prefix, optionally signed.
IntText parse_int_text(const std::string &s, bool &negative, uint64_t &mag) {
  std::string_view v(s);
  negative = false;
  if (!v.empty() && (v.front() == '+' || v.front() == '-')) {
    negative = v.front() == '-';
    v.remove_prefix(1);
  }
  int base = 10;
  if (v.size() > 2 && v[0] == '0' && (v[1] == 'x' || v[1] == 'X')) {
    base = 16;
    v.remove_prefix(2);
  }
  if (v.empty()) {
    return IntText::invalid;
  }
  const auto res = std::from_chars(v.data(), v.data() + v.size(), mag, base);
  if (res.ptr != v.data() + v.size()) {
    return IntText::invalid;
  }
  if (res.ec == std::errc::result_out_of_range) {
    return IntText::out_of_range;
  }
  return res.ec == std::errc() ? IntText::ok : IntText::invalid;
}

template <typename T>
T parse_integer(const YAML::Node &node, const std::string &path) {
  const auto &s = number_text(node, path, "an integer");
  bool negative = false;
  uint64_t mag = 0;
  const std::string range = "out of range for " +
                            std::string(std::is_signed_v<T> ? "int" : "uint") +
                            std::to_string(sizeof(T) * 8);
  const auto parsed = parse_int_text(s, negative, mag);
  if (parsed == IntText::out_of_range) {
    fail(node, path, "'" + s + "' is " + range);
  }
  if (parsed == IntText::invalid) {
    double d = 0;
    if (!parse_double_text(s, d) || !std::isfinite(d) || std::floor(d) != d) {
      fail(node, path, "expected an integer, got '" + s + "'");
    }
    if (std::fabs(d) > 9007199254740992.0) {
      fail(node, path, "'" + s + "' is not exactly representable");
    }
    negative = d < 0;
    mag = static_cast<uint64_t>(std::fabs(d));
  }
  if constexpr (std::is_signed_v<T>) {
    const uint64_t limit =
        static_cast<uint64_t>(std::numeric_limits<T>::max()) + (negative);
    if (mag > limit) {
      fail(node, path, "'" + s + "' is " + range);
    }
    if (negative) {
      return mag == limit ? std::numeric_limits<T>::min()
                          : -static_cast<T>(mag);
    }
    return static_cast<T>(mag);
  } else {
    if ((negative && mag != 0) ||
        mag > static_cast<uint64_t>(std::numeric_limits<T>::max())) {
      fail(node, path, "'" + s + "' is " + range);
    }
    return static_cast<T>(mag);
  }
}

double parse_double(const YAML::Node &node, const std::string &path) {
  const auto &s = number_text(node, path, "a number");
  double d = 0;
  if (!parse_double_text(s, d)) {
    fail(node, path, "expected a number, got '" + s + "'");
  }
  return d;
}

float parse_float(const YAML::Node &node, const std::string &path) {
  const double d = parse_double(node, path);
  if (std::isfinite(d) && std::fabs(d) > std::numeric_limits<float>::max()) {
    fail(node, path, "'" + node.Scalar() + "' is out of range for float");
  }
  return static_cast<float>(d);
}

bool parse_bool(const YAML::Node &node, const std::string &path) {
  const auto &s = number_text(node, path, "true or false");
  if (s == "true" || s == "True" || s == "TRUE") {
    return true;
  }
  if (s == "false" || s == "False" || s == "FALSE") {
    return false;
  }
  fail(node, path, "expected true or false, got '" + s + "'");
}

std::string parse_string(const YAML::Node &node, const std::string &path,
                         bool bytes) {
  if (node.IsNull()) {
    fail(node, path, "expected a string, got null (quote it: \"\")");
  }
  const auto &s = scalar(node, path, "a string");
  if (bytes && node.Tag() == kBinaryTag) {
    const auto data = YAML::DecodeBase64(s);
    if (data.empty() && !s.empty()) {
      fail(node, path, "invalid base64");
    }
    return std::string(data.begin(), data.end());
  }
  return s;
}

const pb::EnumValueDescriptor *parse_enum(const YAML::Node &node,
                                          const std::string &path,
                                          const pb::EnumDescriptor *e) {
  const auto &s = scalar(node, path, "an enum name");
  if (const auto *v = e->FindValueByName(s)) {
    return v;
  }
  std::string names;
  for (int i = 0; i < e->value_count(); ++i) {
    names += (i ? ", " : "") + std::string(e->value(i)->name());
  }
  fail(node, path,
       "'" + s + "' is not a " + std::string(e->name()) + " (" + names + ")");
}

void parse_message(const YAML::Node &node, pb::Message &msg,
                   const std::string &path);

// Assign one value (a singular field, or one element of a repeated field).
void parse_value(const YAML::Node &node, pb::Message &msg, const FD *f,
                 const std::string &path) {
  const auto *r = msg.GetReflection();
  const bool rep = f->is_repeated();
  switch (f->cpp_type()) {
  case FD::CPPTYPE_INT32: {
    const auto v = parse_integer<int32_t>(node, path);
    rep ? r->AddInt32(&msg, f, v) : r->SetInt32(&msg, f, v);
    break;
  }
  case FD::CPPTYPE_INT64: {
    const auto v = parse_integer<int64_t>(node, path);
    rep ? r->AddInt64(&msg, f, v) : r->SetInt64(&msg, f, v);
    break;
  }
  case FD::CPPTYPE_UINT32: {
    const auto v = parse_integer<uint32_t>(node, path);
    rep ? r->AddUInt32(&msg, f, v) : r->SetUInt32(&msg, f, v);
    break;
  }
  case FD::CPPTYPE_UINT64: {
    const auto v = parse_integer<uint64_t>(node, path);
    rep ? r->AddUInt64(&msg, f, v) : r->SetUInt64(&msg, f, v);
    break;
  }
  case FD::CPPTYPE_DOUBLE: {
    const auto v = parse_double(node, path);
    rep ? r->AddDouble(&msg, f, v) : r->SetDouble(&msg, f, v);
    break;
  }
  case FD::CPPTYPE_FLOAT: {
    const auto v = parse_float(node, path);
    rep ? r->AddFloat(&msg, f, v) : r->SetFloat(&msg, f, v);
    break;
  }
  case FD::CPPTYPE_BOOL: {
    const auto v = parse_bool(node, path);
    rep ? r->AddBool(&msg, f, v) : r->SetBool(&msg, f, v);
    break;
  }
  case FD::CPPTYPE_STRING: {
    auto v = parse_string(node, path, f->type() == FD::TYPE_BYTES);
    rep ? r->AddString(&msg, f, std::move(v))
        : r->SetString(&msg, f, std::move(v));
    break;
  }
  case FD::CPPTYPE_ENUM: {
    const auto *v = parse_enum(node, path, f->enum_type());
    rep ? r->AddEnum(&msg, f, v) : r->SetEnum(&msg, f, v);
    break;
  }
  case FD::CPPTYPE_MESSAGE: {
    auto *sub = rep ? r->AddMessage(&msg, f) : r->MutableMessage(&msg, f);
    parse_message(node, *sub, path);
    break;
  }
  }
}

void parse_map(const YAML::Node &node, pb::Message &msg, const FD *f,
               const std::string &path) {
  if (node.IsNull()) {
    return;
  }
  if (!node.IsMap()) {
    fail(node, path, "expected a mapping");
  }
  const auto *key_f = f->message_type()->map_key();
  const auto *value_f = f->message_type()->map_value();
  std::set<std::string> seen;
  for (const auto &kv : node) {
    const auto &key = kv.first;
    const std::string key_text = key.IsScalar() ? key.Scalar() : "?";
    const std::string entry_path = path + "[" + key_text + "]";
    if (!seen.insert(key_text).second) {
      fail(key, entry_path, "duplicate key");
    }
    auto *entry = msg.GetReflection()->AddMessage(&msg, f);
    parse_value(key, *entry, key_f, entry_path);
    parse_value(kv.second, *entry, value_f, entry_path);
  }
}

void parse_field(const YAML::Node &node, pb::Message &msg, const FD *f,
                 const std::string &path) {
  if (f->is_map()) {
    msg.GetReflection()->ClearField(&msg, f);
    parse_map(node, msg, f, path);
  } else if (f->is_repeated()) {
    msg.GetReflection()->ClearField(&msg, f);
    if (node.IsNull()) {
      return;
    }
    if (!node.IsSequence()) {
      fail(node, path, "expected a sequence");
    }
    for (std::size_t i = 0; i < node.size(); ++i) {
      parse_value(node[i], msg, f, path + "[" + std::to_string(i) + "]");
    }
  } else {
    parse_value(node, msg, f, path);
  }
}

void parse_message(const YAML::Node &node, pb::Message &msg,
                   const std::string &path) {
  if (node.IsNull()) {
    return;
  }
  if (!node.IsMap()) {
    fail(node, path,
         "expected a mapping for " + std::string(msg.GetDescriptor()->name()));
  }
  const auto *desc = msg.GetDescriptor();
  std::set<std::string> seen;
  std::map<const pb::OneofDescriptor *, std::string> oneofs;
  for (const auto &kv : node) {
    if (!kv.first.IsScalar()) {
      fail(kv.first, path, "field names must be scalars");
    }
    const auto &name = kv.first.Scalar();
    const auto field_path = join(path, name);
    const auto *f = desc->FindFieldByName(name);
    if (f == nullptr) {
      fail(kv.first, field_path,
           "unknown field of " + std::string(desc->full_name()));
    }
    if (!seen.insert(name).second) {
      fail(kv.first, field_path, "duplicate field");
    }
    if (const auto *o = f->real_containing_oneof()) {
      auto [it, inserted] = oneofs.emplace(o, name);
      if (!inserted) {
        fail(kv.first, field_path,
             "only one of '" + std::string(o->name()) +
                 "' may be set, already have '" + it->second + "'");
      }
    }
    parse_field(kv.second, msg, f, field_path);
  }
}

std::string format_double(double d) {
  if (std::isnan(d)) {
    return ".nan";
  }
  if (std::isinf(d)) {
    return d > 0 ? ".inf" : "-.inf";
  }
  char buf[64];
  const auto res = std::to_chars(buf, buf + sizeof(buf), d);
  return std::string(buf, res.ptr);
}

bool needs_quotes(const std::string &s) {
  if (s.empty()) {
    return true;
  }
  double d = 0;
  bool neg = false;
  uint64_t mag = 0;
  if (parse_double_text(s, d) ||
      parse_int_text(s, neg, mag) != IntText::invalid) {
    return true;
  }
  static const std::set<std::string> reserved = {
      "true", "True", "TRUE", "false", "False", "FALSE", "null", "Null", "NULL",
      "~",    "yes",  "Yes",  "YES",   "no",    "No",    "NO",   "on",   "On",
      "ON",   "off",  "Off",  "OFF",   "y",     "Y",     "n",    "N"};
  return reserved.count(s) > 0;
}

void emit_message(YAML::Emitter &out, const pb::Message &msg);

void emit_value(YAML::Emitter &out, const pb::Message &msg, const FD *f,
                int index) {
  const auto *r = msg.GetReflection();
  const bool rep = index >= 0;
  switch (f->cpp_type()) {
  case FD::CPPTYPE_INT32:
    out << (rep ? r->GetRepeatedInt32(msg, f, index) : r->GetInt32(msg, f));
    break;
  case FD::CPPTYPE_INT64:
    out << (rep ? r->GetRepeatedInt64(msg, f, index) : r->GetInt64(msg, f));
    break;
  case FD::CPPTYPE_UINT32:
    out << (rep ? r->GetRepeatedUInt32(msg, f, index) : r->GetUInt32(msg, f));
    break;
  case FD::CPPTYPE_UINT64:
    out << (rep ? r->GetRepeatedUInt64(msg, f, index) : r->GetUInt64(msg, f));
    break;
  case FD::CPPTYPE_DOUBLE:
    out << format_double(rep ? r->GetRepeatedDouble(msg, f, index)
                             : r->GetDouble(msg, f));
    break;
  case FD::CPPTYPE_FLOAT:
    out << format_double(rep ? r->GetRepeatedFloat(msg, f, index)
                             : r->GetFloat(msg, f));
    break;
  case FD::CPPTYPE_BOOL:
    out << YAML::TrueFalseBool
        << (rep ? r->GetRepeatedBool(msg, f, index) : r->GetBool(msg, f));
    break;
  case FD::CPPTYPE_STRING: {
    const std::string s =
        rep ? r->GetRepeatedString(msg, f, index) : r->GetString(msg, f);
    if (f->type() == FD::TYPE_BYTES) {
      out << YAML::Binary(reinterpret_cast<const unsigned char *>(s.data()),
                          s.size());
    } else if (needs_quotes(s)) {
      out << YAML::DoubleQuoted << s;
    } else {
      out << s;
    }
    break;
  }
  case FD::CPPTYPE_ENUM: {
    const auto *e =
        rep ? r->GetRepeatedEnum(msg, f, index) : r->GetEnum(msg, f);
    out << std::string(e->name());
    break;
  }
  case FD::CPPTYPE_MESSAGE:
    emit_message(out, rep ? r->GetRepeatedMessage(msg, f, index)
                          : r->GetMessage(msg, f));
    break;
  }
}

std::string map_key_text(const pb::Message &entry, const FD *key_f) {
  const auto *r = entry.GetReflection();
  switch (key_f->cpp_type()) {
  case FD::CPPTYPE_INT32:
    return std::to_string(r->GetInt32(entry, key_f));
  case FD::CPPTYPE_INT64:
    return std::to_string(r->GetInt64(entry, key_f));
  case FD::CPPTYPE_UINT32:
    return std::to_string(r->GetUInt32(entry, key_f));
  case FD::CPPTYPE_UINT64:
    return std::to_string(r->GetUInt64(entry, key_f));
  case FD::CPPTYPE_BOOL:
    return r->GetBool(entry, key_f) ? "true" : "false";
  default:
    return r->GetString(entry, key_f);
  }
}

void emit_map(YAML::Emitter &out, const pb::Message &msg, const FD *f) {
  const auto *r = msg.GetReflection();
  const auto *key_f = f->message_type()->map_key();
  const auto *value_f = f->message_type()->map_value();
  std::map<std::string, const pb::Message *> sorted;
  for (int i = 0; i < r->FieldSize(msg, f); ++i) {
    const auto &entry = r->GetRepeatedMessage(msg, f, i);
    sorted[map_key_text(entry, key_f)] = &entry;
  }
  out << YAML::BeginMap;
  for (const auto &[key, entry] : sorted) {
    out << YAML::Key;
    if (key_f->cpp_type() == FD::CPPTYPE_STRING && needs_quotes(key)) {
      out << YAML::DoubleQuoted;
    }
    out << key << YAML::Value;
    emit_value(out, *entry, value_f, -1);
  }
  out << YAML::EndMap;
}

void emit_message(YAML::Emitter &out, const pb::Message &msg) {
  const auto *r = msg.GetReflection();
  std::vector<const FD *> fields;
  r->ListFields(msg, &fields);
  if (fields.empty()) {
    out << YAML::Flow << YAML::BeginMap << YAML::EndMap;
    return;
  }
  out << YAML::BeginMap;
  for (const auto *f : fields) {
    out << YAML::Key << std::string(f->name()) << YAML::Value;
    if (f->is_map()) {
      emit_map(out, msg, f);
    } else if (f->is_repeated()) {
      out << YAML::BeginSeq;
      for (int i = 0; i < r->FieldSize(msg, f); ++i) {
        emit_value(out, msg, f, i);
      }
      out << YAML::EndSeq;
    } else {
      emit_value(out, msg, f, -1);
    }
  }
  out << YAML::EndMap;
}

} // namespace

void yaml_to_message(const YAML::Node &node, pb::Message &msg) {
  parse_message(node, msg, "");
}

void yaml_text_to_message(const std::string &text, pb::Message &msg) {
  YAML::Node node;
  try {
    node = YAML::Load(text);
  } catch (const YAML::Exception &e) {
    throw YamlError("", e.mark.line + 1, e.msg);
  }
  yaml_to_message(node, msg);
}

std::string message_to_yaml_text(const pb::Message &msg) {
  YAML::Emitter out;
  emit_message(out, msg);
  return std::string(out.c_str()) + "\n";
}

YAML::Node message_to_yaml(const pb::Message &msg) {
  return YAML::Load(message_to_yaml_text(msg));
}

} // namespace sdrstream
