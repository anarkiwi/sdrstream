#include "sdrstream/common/sigmf.hpp"

#include "sdrstream/wire/wire.hpp"

#include <algorithm>
#include <cctype>
#include <cstdio>
#include <ctime>
#include <set>

namespace sdrstream::sigmf {

namespace fs = std::filesystem;
using json = nlohmann::json;

namespace {

constexpr int64_t kNsPerSecond = 1000000000LL;

const std::set<std::string> kGlobalKeys = {"core:datatype",
                                           "core:sample_rate",
                                           "core:version",
                                           "core:num_channels",
                                           "core:sha512",
                                           "core:offset",
                                           "core:description",
                                           "core:author",
                                           "core:meta_doi",
                                           "core:data_doi",
                                           "core:recorder",
                                           "core:license",
                                           "core:hw",
                                           "core:dataset",
                                           "core:trailing_bytes",
                                           "core:metadata_only",
                                           "core:geolocation",
                                           "core:extensions",
                                           "core:collection"};
const std::set<std::string> kCaptureKeys = {
    "core:sample_start", "core:global_index", "core:header_bytes",
    "core:frequency", "core:datetime"};
const std::set<std::string> kAnnotationKeys = {
    "core:sample_start",    "core:sample_count", "core:generator",
    "core:label",           "core:comment",      "core:freq_lower_edge",
    "core:freq_upper_edge", "core:uuid"};

void check_keys(const json &obj, const std::set<std::string> &known,
                const std::string &where) {
  if (!obj.is_object()) {
    throw Error(where + ": expected an object");
  }
  for (const auto &[key, value] : obj.items()) {
    if (key.rfind("core:", 0) == 0 && !known.contains(key)) {
      throw Error(where + ": unknown field " + key);
    }
  }
}

const json *field(const json &obj, const char *key) {
  const auto it = obj.find(key);
  return it == obj.end() ? nullptr : &*it;
}

std::string get_string(const json &obj, const char *key,
                       const std::string &where, bool required) {
  const json *v = field(obj, key);
  if (v == nullptr) {
    if (required) {
      throw Error(where + ": missing " + key);
    }
    return {};
  }
  if (!v->is_string()) {
    throw Error(where + "." + key + ": expected a string");
  }
  return v->get<std::string>();
}

std::optional<double> get_number(const json &obj, const char *key,
                                 const std::string &where) {
  const json *v = field(obj, key);
  if (v == nullptr) {
    return std::nullopt;
  }
  if (!v->is_number()) {
    throw Error(where + "." + key + ": expected a number");
  }
  return v->get<double>();
}

std::optional<uint64_t> get_uint(const json &obj, const char *key,
                                 const std::string &where, bool required) {
  const json *v = field(obj, key);
  if (v == nullptr) {
    if (required) {
      throw Error(where + ": missing " + key);
    }
    return std::nullopt;
  }
  if (!v->is_number_unsigned() &&
      !(v->is_number_integer() && v->get<int64_t>() >= 0)) {
    throw Error(where + "." + key + ": expected a non-negative integer");
  }
  return v->get<uint64_t>();
}

int digits(std::string_view s, size_t &i, size_t n, const char *what) {
  if (i + n > s.size()) {
    throw Error(std::string("datetime: truncated ") + what);
  }
  int v = 0;
  for (size_t k = 0; k < n; ++k, ++i) {
    if (!std::isdigit(static_cast<unsigned char>(s[i]))) {
      throw Error(std::string("datetime: bad ") + what);
    }
    v = v * 10 + (s[i] - '0');
  }
  return v;
}

void expect(std::string_view s, size_t &i, char c) {
  if (i >= s.size() || s[i] != c) {
    throw Error("datetime: expected '" + std::string(1, c) + "' at " +
                std::to_string(i));
  }
  ++i;
}

} // namespace

std::string format_datetime(int64_t ns) {
  int64_t secs = ns / kNsPerSecond;
  int64_t frac = ns % kNsPerSecond;
  if (frac < 0) {
    frac += kNsPerSecond;
    --secs;
  }
  const std::time_t t = static_cast<std::time_t>(secs);
  std::tm tm{};
  gmtime_r(&t, &tm);
  char buf[64];
  std::snprintf(buf, sizeof(buf), "%04d-%02d-%02dT%02d:%02d:%02d.%09lldZ",
                tm.tm_year + 1900, tm.tm_mon + 1, tm.tm_mday, tm.tm_hour,
                tm.tm_min, tm.tm_sec, static_cast<long long>(frac));
  return buf;
}

int64_t parse_datetime(std::string_view s) {
  size_t i = 0;
  std::tm tm{};
  tm.tm_year = digits(s, i, 4, "year") - 1900;
  expect(s, i, '-');
  tm.tm_mon = digits(s, i, 2, "month") - 1;
  expect(s, i, '-');
  tm.tm_mday = digits(s, i, 2, "day");
  expect(s, i, 'T');
  tm.tm_hour = digits(s, i, 2, "hour");
  expect(s, i, ':');
  tm.tm_min = digits(s, i, 2, "minute");
  expect(s, i, ':');
  tm.tm_sec = digits(s, i, 2, "second");
  if (tm.tm_mon < 0 || tm.tm_mon > 11 || tm.tm_mday < 1 || tm.tm_mday > 31 ||
      tm.tm_hour > 23 || tm.tm_min > 59 || tm.tm_sec > 60) {
    throw Error("datetime: field out of range: " + std::string(s));
  }
  int64_t frac = 0;
  if (i < s.size() && s[i] == '.') {
    ++i;
    int64_t scale = kNsPerSecond;
    size_t start = i;
    while (i < s.size() && std::isdigit(static_cast<unsigned char>(s[i]))) {
      if (scale > 1) {
        scale /= 10;
        frac += (s[i] - '0') * scale;
      }
      ++i;
    }
    if (i == start) {
      throw Error("datetime: empty fraction");
    }
  }
  int64_t offset_s = 0;
  if (i < s.size() && s[i] == 'Z') {
    ++i;
  } else if (i < s.size() && (s[i] == '+' || s[i] == '-')) {
    const int sign = s[i] == '-' ? -1 : 1;
    ++i;
    const int hh = digits(s, i, 2, "offset hour");
    expect(s, i, ':');
    const int mm = digits(s, i, 2, "offset minute");
    offset_s = sign * (hh * 3600 + mm * 60);
  } else {
    throw Error("datetime: missing time zone: " + std::string(s));
  }
  if (i != s.size()) {
    throw Error("datetime: trailing text: " + std::string(s));
  }
  const int64_t secs = static_cast<int64_t>(timegm(&tm)) - offset_s;
  return secs * kNsPerSecond + frac;
}

nlohmann::ordered_json to_json(const Metadata &meta) {
  nlohmann::ordered_json g;
  g["core:datatype"] = meta.global.datatype;
  if (meta.global.sample_rate) {
    g["core:sample_rate"] = *meta.global.sample_rate;
  }
  g["core:version"] = meta.global.version;
  if (meta.global.num_channels != 1) {
    g["core:num_channels"] = meta.global.num_channels;
  }
  if (!meta.global.hw.empty()) {
    g["core:hw"] = meta.global.hw;
  }
  if (!meta.global.recorder.empty()) {
    g["core:recorder"] = meta.global.recorder;
  }
  if (!meta.global.description.empty()) {
    g["core:description"] = meta.global.description;
  }
  if (!meta.global.author.empty()) {
    g["core:author"] = meta.global.author;
  }
  auto captures = nlohmann::ordered_json::array();
  for (const auto &c : meta.captures) {
    nlohmann::ordered_json j;
    j["core:sample_start"] = c.sample_start;
    if (c.frequency) {
      j["core:frequency"] = *c.frequency;
    }
    if (c.datetime_ns) {
      j["core:datetime"] = format_datetime(*c.datetime_ns);
    }
    captures.push_back(std::move(j));
  }
  auto annotations = nlohmann::ordered_json::array();
  for (const auto &a : meta.annotations) {
    nlohmann::ordered_json j;
    j["core:sample_start"] = a.sample_start;
    if (a.sample_count) {
      j["core:sample_count"] = *a.sample_count;
    }
    if (!a.label.empty()) {
      j["core:label"] = a.label;
    }
    if (!a.comment.empty()) {
      j["core:comment"] = a.comment;
    }
    if (!a.generator.empty()) {
      j["core:generator"] = a.generator;
    }
    annotations.push_back(std::move(j));
  }
  nlohmann::ordered_json doc;
  doc["global"] = std::move(g);
  doc["captures"] = std::move(captures);
  doc["annotations"] = std::move(annotations);
  return doc;
}

Metadata from_json(const json &doc) {
  if (!doc.is_object()) {
    throw Error("metadata: expected an object");
  }
  for (const auto &[key, value] : doc.items()) {
    if (key != "global" && key != "captures" && key != "annotations") {
      throw Error("metadata: unknown field " + key);
    }
  }
  for (const char *key : {"global", "captures", "annotations"}) {
    if (field(doc, key) == nullptr) {
      throw Error(std::string("metadata: missing ") + key);
    }
  }
  Metadata m;
  const json &g = doc["global"];
  check_keys(g, kGlobalKeys, "global");
  m.global.datatype = get_string(g, "core:datatype", "global", true);
  format_of(m.global.datatype);
  m.global.version = get_string(g, "core:version", "global", true);
  if (m.global.version.rfind("1.", 0) != 0) {
    throw Error("global.core:version: unsupported " + m.global.version);
  }
  m.global.sample_rate = get_number(g, "core:sample_rate", "global");
  if (m.global.sample_rate && *m.global.sample_rate <= 0) {
    throw Error("global.core:sample_rate: must be positive");
  }
  const auto channels = get_uint(g, "core:num_channels", "global", false);
  m.global.num_channels = static_cast<uint32_t>(channels.value_or(1));
  if (m.global.num_channels == 0) {
    throw Error("global.core:num_channels: must be at least 1");
  }
  m.global.hw = get_string(g, "core:hw", "global", false);
  m.global.recorder = get_string(g, "core:recorder", "global", false);
  m.global.description = get_string(g, "core:description", "global", false);
  m.global.author = get_string(g, "core:author", "global", false);
  if (get_uint(g, "core:offset", "global", false).value_or(0) != 0 ||
      get_uint(g, "core:trailing_bytes", "global", false).value_or(0) != 0) {
    throw Error("global: offset and trailing bytes are not supported");
  }

  const json &captures = doc["captures"];
  if (!captures.is_array()) {
    throw Error("captures: expected an array");
  }
  for (size_t i = 0; i < captures.size(); ++i) {
    const std::string where = "captures[" + std::to_string(i) + "]";
    const json &c = captures[i];
    check_keys(c, kCaptureKeys, where);
    Capture cap;
    cap.sample_start = *get_uint(c, "core:sample_start", where, true);
    if (!m.captures.empty() &&
        cap.sample_start <= m.captures.back().sample_start) {
      throw Error(where + ": sample_start not after the previous capture");
    }
    if (get_uint(c, "core:header_bytes", where, false).value_or(0) != 0) {
      throw Error(where + ": header bytes are not supported");
    }
    get_uint(c, "core:global_index", where, false);
    cap.frequency = get_number(c, "core:frequency", where);
    const auto dt = get_string(c, "core:datetime", where, false);
    if (!dt.empty()) {
      try {
        cap.datetime_ns = parse_datetime(dt);
      } catch (const Error &e) {
        throw Error(where + ".core:datetime: " + e.what());
      }
    }
    m.captures.push_back(cap);
  }

  const json &annotations = doc["annotations"];
  if (!annotations.is_array()) {
    throw Error("annotations: expected an array");
  }
  for (size_t i = 0; i < annotations.size(); ++i) {
    const std::string where = "annotations[" + std::to_string(i) + "]";
    const json &a = annotations[i];
    check_keys(a, kAnnotationKeys, where);
    Annotation ann;
    ann.sample_start = *get_uint(a, "core:sample_start", where, true);
    if (!m.annotations.empty() &&
        ann.sample_start < m.annotations.back().sample_start) {
      throw Error(where + ": annotations are not in sample order");
    }
    ann.sample_count = get_uint(a, "core:sample_count", where, false);
    ann.label = get_string(a, "core:label", where, false);
    ann.comment = get_string(a, "core:comment", where, false);
    ann.generator = get_string(a, "core:generator", where, false);
    get_number(a, "core:freq_lower_edge", where);
    get_number(a, "core:freq_upper_edge", where);
    get_string(a, "core:uuid", where, false);
    m.annotations.push_back(std::move(ann));
  }
  return m;
}

fs::path base_path(const fs::path &path) {
  const auto ext = path.extension().string();
  if (ext == kDataExt || ext == kMetaExt) {
    auto out = path;
    out.replace_extension();
    return out;
  }
  return path;
}

fs::path data_path(const fs::path &base) {
  return fs::path(base.string() + kDataExt);
}

fs::path meta_path(const fs::path &base) {
  return fs::path(base.string() + kMetaExt);
}

v1::SampleFormat format_of(const std::string &datatype) {
  const auto f = wire::format_from_sigmf(datatype);
  if (f == v1::FORMAT_UNSPECIFIED) {
    throw Error("global.core:datatype: unsupported " + datatype);
  }
  return f;
}

Writer::Writer(const fs::path &base, Global global) : base_(base_path(base)) {
  meta_.global = std::move(global);
  if (meta_.global.num_channels == 0) {
    throw Error("a recording needs at least one channel");
  }
  item_size_ = wire::sample_size(format_of(meta_.global.datatype)) *
               meta_.global.num_channels;
  data_.open(data_path(base_), std::ios::binary | std::ios::trunc);
  if (!data_) {
    throw Error("cannot create " + data_path(base_).string());
  }
  flush();
}

Writer::~Writer() {
  try {
    close();
  } catch (const std::exception &) {
    // The destructor cannot report; close() explicitly to see errors.
  }
}

void Writer::write(const void *items, size_t n) {
  data_.write(static_cast<const char *>(items),
              static_cast<std::streamsize>(n * item_size_));
  if (!data_) {
    throw Error("write to " + data_path(base_).string() + " failed");
  }
  samples_ += n;
}

void Writer::capture(const Capture &c) {
  auto &caps = meta_.captures;
  auto it = std::lower_bound(
      caps.begin(), caps.end(), c.sample_start,
      [](const Capture &a, uint64_t s) { return a.sample_start < s; });
  if (it != caps.end() && it->sample_start == c.sample_start) {
    if (c.frequency) {
      it->frequency = c.frequency;
    }
    if (c.datetime_ns) {
      it->datetime_ns = c.datetime_ns;
    }
    return;
  }
  caps.insert(it, c);
}

void Writer::annotate(const Annotation &a) {
  auto &anns = meta_.annotations;
  auto it = std::upper_bound(
      anns.begin(), anns.end(), a.sample_start,
      [](uint64_t s, const Annotation &x) { return s < x.sample_start; });
  anns.insert(it, a);
}

void Writer::flush() {
  data_.flush();
  const auto path = meta_path(base_);
  const auto tmp = fs::path(path.string() + ".tmp");
  {
    std::ofstream out(tmp, std::ios::trunc);
    out << to_json(meta_).dump(2) << "\n";
    if (!out) {
      throw Error("cannot write " + tmp.string());
    }
  }
  fs::rename(tmp, path);
}

void Writer::close() {
  if (closed_) {
    return;
  }
  closed_ = true;
  flush();
  data_.close();
}

Reader::Reader(const fs::path &path) {
  const auto base = base_path(path);
  std::ifstream meta(meta_path(base));
  if (!meta) {
    throw Error("cannot read " + meta_path(base).string());
  }
  json doc;
  try {
    doc = json::parse(meta);
  } catch (const json::parse_error &e) {
    throw Error(meta_path(base).string() + ": " + e.what());
  }
  meta_ = from_json(doc);
  format_ = format_of(meta_.global.datatype);
  item_size_ = wire::sample_size(format_) * meta_.global.num_channels;
  std::error_code ec;
  const auto bytes = fs::file_size(data_path(base), ec);
  if (ec) {
    throw Error("cannot read " + data_path(base).string());
  }
  if (bytes % item_size_ != 0) {
    throw Error(data_path(base).string() + ": " + std::to_string(bytes) +
                " bytes is not whole samples of " + std::to_string(item_size_));
  }
  samples_ = bytes / item_size_;
  for (const auto &c : meta_.captures) {
    if (c.sample_start > 0 && c.sample_start >= samples_) {
      throw Error("capture at sample " + std::to_string(c.sample_start) +
                  " is past the end of the data (" + std::to_string(samples_) +
                  " samples)");
    }
  }
  data_.open(data_path(base), std::ios::binary);
}

size_t Reader::read(void *items, size_t n) {
  data_.read(static_cast<char *>(items),
             static_cast<std::streamsize>(n * item_size_));
  return static_cast<size_t>(data_.gcount()) / item_size_;
}

const Capture *Reader::capture_at(uint64_t index) const {
  const Capture *found = nullptr;
  for (const auto &c : meta_.captures) {
    if (c.sample_start > index) {
      break;
    }
    found = &c;
  }
  return found;
}

} // namespace sdrstream::sigmf
