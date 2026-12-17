#include "rx_support.hpp"

#include "options.hpp"
#include "sdrstream/common/time.hpp"
#include "sdrstream/wire/wire.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <ostream>

namespace sdrstream::ctl {

namespace {

constexpr const char *kGenerator = "sdrstreamctl";

bool starts_with(const std::string &s, const char *prefix) {
  return s.rfind(prefix, 0) == 0;
}

// host and port of tcp://host:port.
std::pair<std::string, std::string> tcp_parts(const std::string &ep) {
  const auto rest = ep.substr(6);
  const auto colon = rest.rfind(':');
  if (colon == std::string::npos) {
    return {rest, ""};
  }
  return {rest.substr(0, colon), rest.substr(colon + 1)};
}

} // namespace

std::string server_host(const std::string &server) {
  if (starts_with(server, "unix:")) {
    return "";
  }
  if (starts_with(server, "[")) {
    const auto close = server.find(']');
    return server.substr(0, close == std::string::npos ? server.size()
                                                       : close + 1);
  }
  return server.substr(0, server.rfind(':'));
}

std::string server_socket_dir(const std::string &server) {
  if (!starts_with(server, "unix:")) {
    return "";
  }
  auto path = server.substr(5);
  if (starts_with(path, "//")) {
    path = path.substr(2);
  }
  return std::filesystem::path(path).parent_path().string();
}

std::string bind_endpoint(const std::string &data, const std::string &server,
                          const std::string &unique,
                          const std::string &prefix) {
  if (!data.empty()) {
    if (starts_with(data, "tcp://")) {
      return "tcp://*:" + tcp_parts(data).second;
    }
    return data;
  }
  const auto dir = server_socket_dir(server);
  if (!dir.empty()) {
    return "ipc://" + dir + "/" + prefix + "-" + unique + ".ipc";
  }
  return "tcp://*:0";
}

std::string connect_endpoint(const std::string &bound, const std::string &data,
                             const std::string &server) {
  if (!starts_with(bound, "tcp://")) {
    return bound;
  }
  std::string host;
  if (starts_with(data, "tcp://")) {
    host = tcp_parts(data).first;
  }
  if (host.empty() || host == "*" || host == "0.0.0.0") {
    host = server_host(server);
  }
  if (host.empty()) {
    host = "127.0.0.1";
  }
  return "tcp://" + host + ":" + tcp_parts(bound).second;
}

std::string si(double v) {
  static const char *units[] = {"", "k", "M", "G", "T"};
  int u = 0;
  while (std::fabs(v) >= 1000.0 && u < 4) {
    v /= 1000.0;
    ++u;
  }
  char buf[32];
  std::snprintf(buf, sizeof(buf), u == 0 ? "%.0f%s" : "%.2f%s", v, units[u]);
  return buf;
}

std::string clock_text(double seconds) {
  const auto s = static_cast<long long>(std::max(0.0, seconds));
  char buf[32];
  if (s >= 3600) {
    std::snprintf(buf, sizeof(buf), "%lld:%02lld:%02lld", s / 3600,
                  (s / 60) % 60, s % 60);
  } else {
    std::snprintf(buf, sizeof(buf), "%02lld:%02lld", s / 60, s % 60);
  }
  return buf;
}

std::optional<uint64_t> parse_retry(const std::string &text) {
  if (text == "forever") {
    return std::nullopt;
  }
  return parse_uint(text);
}

RetryPolicy::RetryPolicy(std::optional<uint64_t> max_retries, double initial,
                         double max_delay)
    : max_retries_(max_retries), initial_(initial),
      max_delay_(std::max(initial, max_delay)), delay_(initial) {}

std::optional<double> RetryPolicy::next(double streamed) {
  if (streamed >= max_delay_) {
    failures_ = 0;
    delay_ = initial_;
  }
  ++failures_;
  if (max_retries_ && failures_ > *max_retries_) {
    return std::nullopt;
  }
  const double d = delay_;
  delay_ = std::min(delay_ * 2, max_delay_);
  return d;
}

Progress::Progress(std::ostream &err, bool enabled,
                   std::optional<uint64_t> total,
                   std::chrono::milliseconds interval, std::string label)
    : err_(err), enabled_(enabled), total_(total), interval_(interval),
      start_(std::chrono::steady_clock::now()), last_(start_),
      label_(std::move(label)) {}

std::string Progress::error_fields(uint64_t errors, uint64_t dropped) {
  return "errors " + std::to_string(errors) + ", dropped " +
         si(static_cast<double>(dropped));
}

double Progress::rate(uint64_t since_first, double streaming) {
  constexpr double kMinSeconds = 0.25;
  return streaming >= kMinSeconds ? static_cast<double>(since_first) / streaming
                                  : 0;
}

std::string Progress::line(uint64_t samples, uint64_t errors, uint64_t dropped,
                           double elapsed,
                           std::optional<double> rate_now) const {
  return line(samples, error_fields(errors, dropped), elapsed, rate_now);
}

std::string Progress::line(uint64_t samples, const std::string &fields,
                           double elapsed,
                           std::optional<double> rate_now) const {
  const double rate = rate_now.value_or(0);
  std::string tail = clock_text(elapsed);
  std::string head = label_ + ": ";
  if (total_ && *total_ > 0) {
    const double frac = std::min(1.0, static_cast<double>(samples) /
                                          static_cast<double>(*total_));
    constexpr int kWidth = 20;
    const int fill = static_cast<int>(frac * kWidth);
    char pct[8];
    std::snprintf(pct, sizeof(pct), "%3d%%", static_cast<int>(frac * 100));
    head += std::string(pct) + "|" + std::string(fill, '#') +
            std::string(kWidth - fill, ' ') + "| " + si(samples) + "/" +
            si(static_cast<double>(*total_)) + " samples";
    const double left =
        rate > 0
            ? static_cast<double>(*total_ - std::min(samples, *total_)) / rate
            : 0;
    tail += "<" + clock_text(left);
  } else {
    head += si(static_cast<double>(samples)) + " samples";
  }
  const auto speed = rate_now ? si(rate) + " samples/s" : "waiting";
  return head + " [" + tail + ", " + speed + ", " + fields +
         (reconnects_ > 0 ? ", reconnects " + std::to_string(reconnects_)
                          : "") +
         "]";
}

void Progress::draw(uint64_t samples, const std::string &fields) {
  const auto now = std::chrono::steady_clock::now();
  const auto secs = [&](auto from) {
    return std::chrono::duration<double>(now - from).count();
  };
  const double wire_rate =
      first_ ? rate(wire_bytes_ - first_wire_, secs(*first_)) : 0;
  err_ << (drawn_ ? "\r" : "")
       << line(samples, fields + wire_fields(wire_rate) + squelch_fields(),
               secs(start_),
               first_ ? std::optional<double>(
                            rate(samples - first_samples_, secs(*first_)))
                      : std::nullopt)
       << (drawn_ ? "\x1b[K" : "");
}

void Progress::update(uint64_t samples, uint64_t errors, uint64_t dropped) {
  update(samples, error_fields(errors, dropped));
}

void Progress::update(uint64_t samples, const std::string &fields) {
  const auto now = std::chrono::steady_clock::now();
  if (!first_ && samples > first_samples_) {
    first_ = now;
    first_samples_ = samples;
    first_wire_ = wire_bytes_;
  }
  if (!enabled_ || now - last_ < interval_) {
    return;
  }
  last_ = now;
  draw(samples, fields);
  err_ << std::flush;
  drawn_ = true;
}

void Progress::log(const std::string &line) {
  err_ << (drawn_ ? "\r\x1b[K" : "") << line << "\n" << std::flush;
  drawn_ = false;
}

void Progress::reconnecting(uint64_t samples) {
  ++reconnects_;
  first_.reset();
  first_samples_ = samples;
}

void Progress::set_wire(uint64_t wire_bytes, uint64_t message_bytes,
                        bool compressed) {
  wire_ = true;
  wire_bytes_ = wire_bytes;
  message_bytes_ = message_bytes;
  compressed_ = compressed;
}

std::string Progress::wire_fields(double wire_rate) const {
  if (!wire_) {
    return "";
  }
  char text[64];
  std::snprintf(text, sizeof(text), ", wire %.2f Mbps", wire_rate * 8 / 1e6);
  std::string out = text;
  if (compressed_ && wire_bytes_ > 0) {
    std::snprintf(text, sizeof(text), ", ratio %.2f",
                  static_cast<double>(message_bytes_) /
                      static_cast<double>(wire_bytes_));
    out += text;
  }
  return out;
}

void Progress::set_squelch(uint64_t open, uint64_t samples) {
  squelch_ = true;
  squelch_open_ = open;
  squelch_samples_ = samples;
}

void Progress::set_floor(double db) { floor_db_ = db; }

std::string Progress::squelch_fields() const {
  std::string out;
  char text[48];
  if (squelch_) {
    const double pct = squelch_samples_ > 0
                           ? 100.0 * static_cast<double>(squelch_open_) /
                                 static_cast<double>(squelch_samples_)
                           : 0.0;
    std::snprintf(text, sizeof(text), ", open %.1f%%", pct);
    out += text;
  }
  if (floor_db_) {
    std::snprintf(text, sizeof(text), ", floor %.1f dBFS", *floor_db_);
    out += text;
  }
  return out;
}

void SquelchMeter::add(uint64_t offset, size_t n,
                       const std::vector<wire::Tag> &tags) {
  std::vector<std::pair<uint64_t, bool>> edges;
  for (const auto &t : tags) {
    const bool sob = t.key == wire::SQUELCH_SOB;
    if ((sob || t.key == wire::SQUELCH_EOB) && t.offset >= offset &&
        t.offset < offset + n) {
      edges.emplace_back(t.offset, sob);
    }
  }
  std::stable_sort(
      edges.begin(), edges.end(),
      [](const auto &a, const auto &b) { return a.first < b.first; });
  uint64_t at = offset;
  for (const auto &[where, sob] : edges) {
    open_items_ += open_ ? where - at : 0;
    at = where;
    open_ = sob;
  }
  open_items_ += open_ ? offset + n - at : 0;
  samples_ += n;
}

void Progress::finish(uint64_t samples, uint64_t errors, uint64_t dropped) {
  finish(samples, error_fields(errors, dropped));
}

void Progress::finish(uint64_t samples, const std::string &fields) {
  if (!enabled_) {
    return;
  }
  draw(samples, fields);
  err_ << "\n" << std::flush;
}

Recorder::Recorder(RecorderOptions options, std::ostream &out)
    : o_(std::move(options)), out_(out) {
  sample_size_ = wire::sample_size(o_.format);
  if (o_.output == "-") {
    return;
  }
  if (o_.raw) {
    file_.open(o_.output, std::ios::binary | std::ios::trunc);
    if (!file_) {
      throw std::runtime_error("cannot create " + o_.output);
    }
    return;
  }
  auto g = o_.global;
  g.datatype = wire::sigmf_datatype(o_.format);
  g.num_channels = static_cast<uint32_t>(o_.channels);
  if (o_.rate > 0) {
    g.sample_rate = o_.rate;
  }
  sigmf_ = std::make_unique<sigmf::Writer>(o_.output, std::move(g));
}

Recorder::~Recorder() = default;

void Recorder::capture(uint64_t index, std::optional<int64_t> time_ns) {
  if (!time_ns && capture_time_ && capture_index_ && o_.rate > 0) {
    time_ns =
        *capture_time_ +
        static_cast<int64_t>(std::llround(
            static_cast<double>(index - *capture_index_) * 1e9 / o_.rate));
  }
  capture_index_ = index;
  capture_time_ = time_ns;
  sigmf::Capture c;
  c.sample_start = index;
  if (o_.have_freq) {
    c.frequency = o_.freq;
  }
  c.datetime_ns = time_ns;
  sigmf_->capture(c);
}

bool Recorder::write(const void *items, size_t n) {
  if (sigmf_) {
    sigmf_->write(items, n);
    return true;
  }
  const auto bytes =
      static_cast<std::streamsize>(n * sample_size_ * o_.channels);
  if (file_.is_open()) {
    file_.write(static_cast<const char *>(items), bytes);
    if (!file_) {
      throw std::runtime_error("write to " + o_.output + " failed");
    }
    return true;
  }
  out_.write(static_cast<const char *>(items), bytes);
  out_.flush();
  return static_cast<bool>(out_);
}

bool Recorder::add(const ReadResult &r, std::span<void *const> buffers,
                   size_t n) {
  if (!r.error.empty()) {
    ++errors_;
    if (sigmf_) {
      sigmf::Annotation a;
      a.sample_start = samples_;
      a.label = r.error;
      a.comment = "rx_error " + r.error;
      if (r.error_time_ns) {
        a.comment += " at " + sigmf::format_datetime(*r.error_time_ns +
                                                     o_.time_offset_ns);
      }
      a.generator = kGenerator;
      sigmf_->annotate(a);
    }
    return true;
  }
  if (n == 0) {
    return true;
  }
  if (next_offset_ && r.offset > *next_offset_) {
    const uint64_t gap = r.offset - *next_offset_;
    dropped_ += gap;
    if (sigmf_) {
      sigmf::Annotation a;
      a.sample_start = samples_;
      a.label = "dropped";
      a.comment = std::to_string(gap) + " samples dropped";
      a.generator = kGenerator;
      sigmf_->annotate(a);
    }
  }
  next_offset_ = r.offset + r.n;
  if (sigmf_) {
    if (r.timed) {
      const int64_t t = r.time_ns + o_.time_offset_ns;
      bool continues = false;
      if (capture_time_ && capture_index_ && o_.rate > 0) {
        const double predicted =
            static_cast<double>(*capture_time_) +
            static_cast<double>(samples_ - *capture_index_) * 1e9 / o_.rate;
        continues =
            std::fabs(static_cast<double>(t) - predicted) <= 0.5e9 / o_.rate;
      }
      if (first_ || !continues) {
        capture(samples_, t);
      }
    } else if (first_) {
      capture(samples_, host_now_ns());
    }
    for (const auto &tag : r.tags) {
      if (tag.key != wire::RX_FREQ || !tag.value.has_d() ||
          tag.offset < r.offset || tag.offset - r.offset >= n) {
        continue;
      }
      const double f = tag.value.d();
      const uint64_t at = samples_ + (tag.offset - r.offset);
      if (!o_.have_freq || f != o_.freq || at == capture_index_) {
        o_.freq = f;
        o_.have_freq = true;
        capture(at, at == capture_index_ ? capture_time_ : std::nullopt);
      }
    }
  }
  first_ = false;
  bool ok = true;
  if (o_.channels == 1) {
    ok = write(buffers[0], n);
  } else {
    std::vector<const void *> in(buffers.begin(), buffers.end());
    items_.resize(n * sample_size_ * o_.channels);
    wire::interleave(in, sample_size_, items_.data(), n);
    ok = write(items_.data(), n);
  }
  if (ok) {
    samples_ += n;
    interrupted_ = false;
  }
  return ok;
}

void Recorder::interrupted(const std::string &why) {
  if (sigmf_ && !interrupted_) {
    sigmf::Annotation a;
    a.sample_start = samples_;
    a.label = "reconnect";
    a.comment = why;
    a.generator = kGenerator;
    sigmf_->annotate(a);
  }
  next_offset_.reset();
  first_ = true;
  interrupted_ = true;
}

void Recorder::resume(int64_t time_offset_ns, std::optional<double> freq) {
  o_.time_offset_ns = time_offset_ns;
  if (freq) {
    o_.freq = *freq;
    o_.have_freq = true;
  }
}

void Recorder::finish() {
  if (sigmf_) {
    sigmf_->close();
  }
  if (file_.is_open()) {
    file_.close();
  }
}

} // namespace sdrstream::ctl
