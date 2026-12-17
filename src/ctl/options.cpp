#include "options.hpp"

#include "commands.hpp"
#include "sdrstream/common/yaml_proto.hpp"
#include "sdrstream/wire/wire.hpp"

#include <algorithm>
#include <cctype>
#include <charconv>
#include <cmath>
#include <fstream>
#include <sstream>

namespace sdrstream::ctl {

namespace {

std::string lower(std::string s) {
  std::transform(s.begin(), s.end(), s.begin(),
                 [](unsigned char c) { return std::tolower(c); });
  return s;
}

std::string read_file(const std::string &path) {
  std::ifstream in(path);
  if (!in) {
    throw UsageError("cannot read " + path);
  }
  std::ostringstream buf;
  buf << in.rdbuf();
  return buf.str();
}

bool matches(const v1::ChannelConfig &c, v1::Direction dir) {
  const auto d = c.direction() == v1::TX ? v1::TX : v1::RX;
  return d == dir;
}

// Plain decimal seconds exactly to the nanosecond; anything else through
// parse_number.
int64_t seconds_to_ns(const std::string &text) {
  const auto dot = text.find('.');
  const auto whole = text.substr(0, dot);
  const auto frac = dot == std::string::npos ? "" : text.substr(dot + 1);
  const auto digits = [](const std::string &s) {
    return std::all_of(s.begin(), s.end(),
                       [](unsigned char c) { return std::isdigit(c); });
  };
  if (!whole.empty() && whole.size() <= 10 && digits(whole) &&
      frac.size() <= 9 && digits(frac)) {
    int64_t ns = std::stoll(whole) * 1000000000LL;
    if (!frac.empty()) {
      ns += std::stoll(frac + std::string(9 - frac.size(), '0'));
    }
    return ns;
  }
  return static_cast<int64_t>(std::llround(parse_number(text) * 1e9));
}

} // namespace

double parse_number(const std::string &text) {
  double scale = 1.0;
  std::string digits = text;
  if (!digits.empty()) {
    switch (digits.back()) {
    case 'k':
    case 'K':
      scale = 1e3;
      break;
    case 'M':
      scale = 1e6;
      break;
    case 'G':
      scale = 1e9;
      break;
    case 'u':
      scale = 1e-6;
      break;
    default:
      break;
    }
    if (scale != 1.0) {
      digits.pop_back();
    }
  }
  double v = 0;
  const auto *end = digits.data() + digits.size();
  const auto [ptr, ec] = std::from_chars(digits.data(), end, v);
  if (digits.empty() || ec != std::errc() || ptr != end || !std::isfinite(v)) {
    throw UsageError("not a number: '" + text + "'");
  }
  return v * scale;
}

v1::Compression parse_compression(const std::string &text) {
  try {
    return wire::parse_compression(lower(text));
  } catch (const std::invalid_argument &e) {
    throw UsageError(e.what());
  }
}

void add_squelch_options(CLI::App *cmd, SquelchOptions &o) {
  cmd->add_option("--squelch", o.threshold,
                  "Power squelch threshold, dBFS (e.g. --squelch=-40), or dB "
                  "above the noise floor with --squelch-reference noise: "
                  "closed samples are sent as zero, as GNU Radio's "
                  "pwr_squelch_cc");
  cmd->add_option("--squelch-auto", o.preset,
                  "Squelch preset, adsb (the default): a threshold above the "
                  "noise floor and timing that passes whole Mode S frames; "
                  "other --squelch flags override it")
      ->expected(0, 1)
      ->default_str("adsb");
  cmd->add_option("--squelch-alpha", o.alpha,
                  "Squelch power filter gain in (0, 1] (default 1e-4)");
  cmd->add_option("--squelch-tau", o.tau,
                  "Squelch power filter time constant, seconds (e.g. 5u), "
                  "instead of --squelch-alpha");
  cmd->add_option("--squelch-ramp", o.ramp,
                  "Squelch raised-cosine edge, samples");
  cmd->add_option("--squelch-hold", o.hold,
                  "Seconds the squelch stays open after the power falls");
  cmd->add_flag("--squelch-tags,!--no-squelch-tags", o.tags,
                "squelch_sob / squelch_eob tags (default on)");
  cmd->add_option("--squelch-channel", o.channel,
                  "Channel whose power opens the squelch (default the "
                  "loudest)");
  cmd->add_option("--squelch-reference", o.reference,
                  "absolute (--squelch is dBFS, the default) or noise "
                  "(--squelch is dB above the estimated noise floor)");
  cmd->add_option("--squelch-pre", o.pre,
                  "Seconds the squelch opens ahead of where it triggers");
  cmd->add_option("--squelch-min-open", o.min_open,
                  "Seconds the squelch stays open at least once triggered");
  cmd->add_option("--squelch-noise-window", o.noise_window,
                  "Seconds of history for the noise floor estimate "
                  "(default 0.5)");
}

v1::Squelch squelch_preset(const std::string &name) {
  if (lower(name) != "adsb") {
    throw UsageError("unknown squelch preset '" + name + "' (adsb)");
  }
  // The threshold is the lowest that opens on a negligible fraction of
  // noise alone (docs/design.md#squelch).
  v1::Squelch s;
  s.set_reference(v1::Squelch::NOISE_FLOOR);
  s.set_threshold_db(7.0);
  s.set_tau(1e-6);
  s.set_pre(10e-6);
  s.set_hold(8e-6);
  s.set_min_open(125e-6);
  s.set_tags(true);
  return s;
}

std::optional<v1::Squelch> parse_squelch(const SquelchOptions &o) {
  if (o.threshold.empty() && o.preset.empty()) {
    if (!o.alpha.empty() || !o.tau.empty() || o.ramp != 0 || !o.hold.empty() ||
        !o.channel.empty() || !o.reference.empty() || !o.pre.empty() ||
        !o.min_open.empty() || !o.noise_window.empty()) {
      throw UsageError("--squelch-* options need --squelch or --squelch-auto");
    }
    return std::nullopt;
  }
  if (!o.alpha.empty() && !o.tau.empty()) {
    throw UsageError("--squelch-alpha and --squelch-tau are exclusive");
  }
  v1::Squelch s;
  if (!o.preset.empty()) {
    s = squelch_preset(o.preset);
  } else {
    s.set_alpha(1e-4);
  }
  if (!o.threshold.empty()) {
    s.set_threshold_db(parse_number(o.threshold));
  }
  if (!o.tau.empty()) {
    s.set_tau(parse_number(o.tau));
    s.set_alpha(0);
  } else if (!o.alpha.empty()) {
    s.set_alpha(parse_number(o.alpha));
    s.set_tau(0);
  }
  if (o.ramp != 0) {
    s.set_ramp(o.ramp);
  }
  const auto seconds = [](const std::string &text, auto set) {
    if (!text.empty()) {
      set(parse_number(text));
    }
  };
  seconds(o.hold, [&](double v) { s.set_hold(v); });
  seconds(o.pre, [&](double v) { s.set_pre(v); });
  seconds(o.min_open, [&](double v) { s.set_min_open(v); });
  seconds(o.noise_window, [&](double v) { s.set_noise_window(v); });
  if (!o.reference.empty()) {
    const auto r = lower(o.reference);
    if (r == "absolute") {
      s.set_reference(v1::Squelch::ABSOLUTE);
    } else if (r == "noise") {
      s.set_reference(v1::Squelch::NOISE_FLOOR);
    } else {
      throw UsageError("--squelch-reference is absolute or noise");
    }
  }
  s.set_tags(o.tags);
  if (!o.channel.empty()) {
    const auto ch = parse_uint(o.channel);
    if (ch > UINT32_MAX) {
      throw UsageError("not a channel: '" + o.channel + "'");
    }
    s.set_trigger_channel(static_cast<uint32_t>(ch));
  }
  return s;
}

v1::SampleFormat parse_format(const std::string &text) {
  const auto t = lower(text);
  if (t == "cf32") {
    return v1::CF32;
  }
  if (t == "cs16") {
    return v1::CS16;
  }
  if (t == "cs8") {
    return v1::CS8;
  }
  if (t == "cu8") {
    return v1::CU8;
  }
  throw UsageError("unknown format '" + text + "' (cf32, cs16, cs8, cu8)");
}

v1::Backend parse_backend(const std::string &text) {
  const auto t = lower(text);
  if (t == "soapy") {
    return v1::SOAPY;
  }
  if (t == "uhd") {
    return v1::UHD;
  }
  throw UsageError("unknown backend '" + text + "' (soapy, uhd)");
}

v1::Direction parse_direction(const std::string &text) {
  const auto t = lower(text);
  if (t == "rx") {
    return v1::RX;
  }
  if (t == "tx") {
    return v1::TX;
  }
  throw UsageError("unknown direction '" + text + "' (rx, tx)");
}

uint64_t parse_uint(const std::string &text) {
  int base = 10;
  std::string_view s = text;
  if (s.size() > 2 && s[0] == '0' && (s[1] == 'x' || s[1] == 'X')) {
    base = 16;
    s.remove_prefix(2);
  }
  uint64_t v = 0;
  const auto [ptr, ec] =
      std::from_chars(s.data(), s.data() + s.size(), v, base);
  if (s.empty() || ec != std::errc() || ptr != s.data() + s.size()) {
    throw UsageError("not an unsigned integer: '" + text + "'");
  }
  return v;
}

std::vector<uint32_t> parse_channels(const std::vector<std::string> &items) {
  std::vector<uint32_t> out;
  for (const auto &item : items) {
    std::string tok;
    std::istringstream in(item);
    while (std::getline(in, tok, ',')) {
      std::istringstream words(tok);
      std::string w;
      while (words >> w) {
        const auto v = parse_uint(w);
        if (v > UINT32_MAX) {
          throw UsageError("channel out of range: " + w);
        }
        out.push_back(static_cast<uint32_t>(v));
      }
    }
  }
  return out;
}

v1::Timing parse_timing(const std::string &when, const std::string &clock) {
  v1::Timing t;
  const auto c = lower(clock);
  if (!c.empty() && c != "host" && c != "device") {
    throw UsageError("unknown clock '" + clock + "' (host, device)");
  }
  const bool relative = !when.empty() && when[0] == '+';
  if (lower(when) == "pps") {
    if (c == "host") {
      throw UsageError("pps needs the device clock");
    }
    t.set_clock(v1::Timing::DEVICE);
    t.set_next_pps(true);
    return t;
  }
  const auto text = relative ? when.substr(1) : when;
  const auto ns = seconds_to_ns(text);
  if (ns < 0) {
    throw UsageError("time must not be negative: '" + when + "'");
  }
  const bool device = c.empty() ? relative : c == "device";
  t.set_clock(device ? v1::Timing::DEVICE : v1::Timing::HOST);
  if (relative) {
    t.set_rel_ns(ns);
  } else {
    t.set_abs_ns(ns);
  }
  return t;
}

v1::Value parse_value(const std::string &text, const std::string &type) {
  v1::Value v;
  const auto t = lower(type);
  if (t.empty() || t == "string") {
    v.set_s(text);
  } else if (t == "bool") {
    const auto b = lower(text);
    if (b == "true" || b == "1") {
      v.set_b(true);
    } else if (b == "false" || b == "0") {
      v.set_b(false);
    } else {
      throw UsageError("not a bool: '" + text + "'");
    }
  } else if (t == "int") {
    int64_t i = 0;
    const auto [ptr, ec] =
        std::from_chars(text.data(), text.data() + text.size(), i);
    if (text.empty() || ec != std::errc() || ptr != text.data() + text.size()) {
      throw UsageError("not an integer: '" + text + "'");
    }
    v.set_i(i);
  } else if (t == "uint") {
    v.set_u(parse_uint(text));
  } else if (t == "double") {
    v.set_d(parse_number(text));
  } else {
    throw UsageError("unknown value type '" + type +
                     "' (string, bool, int, uint, double)");
  }
  return v;
}

void add_radio_options(CLI::App *cmd, RadioOptions &o,
                       const std::string &channel_flag) {
  cmd->add_option("-c,--config", o.config,
                  "Radio config: YAML with the fields of RadioOpen");
  cmd->add_option("-r,--radio", o.radio_id, "Radio id");
  cmd->add_option("--backend", o.backend, "Backend: soapy or uhd");
  cmd->add_option("--driver-args", o.driver_args,
                  "Driver args, e.g. driver=rtlsdr,serial=00000001");
  cmd->add_option("--host-format", o.format,
                  "Host format read from the driver (cf32, cs16, cs8, cu8)");
  cmd->add_option("--freq", o.freq, "Centre frequency, Hz (1090M, 1.09e9)");
  cmd->add_option("--rate", o.rate, "Sample rate, Hz");
  cmd->add_option("--gain", o.gain, "Overall gain, dB");
  cmd->add_option("--bandwidth", o.bandwidth, "Analog bandwidth, Hz");
  cmd->add_option("--antenna", o.antenna, "Antenna");
  cmd->add_option("--direction", o.direction, "rx (default) or tx");
  cmd->add_option(channel_flag, o.channels,
                  "Channels, e.g. 0,1 (default: the configured ones, else 0)")
      ->allow_extra_args(false);
  cmd->add_option("--setting", o.settings,
                  "Radio driver setting key=value (repeatable)")
      ->allow_extra_args(false);
}

v1::RadioOpen load_radio(const RadioOptions &o) {
  v1::RadioOpen open;
  if (!o.config.empty()) {
    try {
      yaml_text_to_message(read_file(o.config), open);
    } catch (const YamlError &e) {
      throw UsageError(o.config + ": " + e.what());
    }
  }
  if (!o.radio_id.empty()) {
    open.set_radio_id(o.radio_id);
  }
  if (!o.backend.empty()) {
    open.set_backend(parse_backend(o.backend));
  }
  if (!o.driver_args.empty()) {
    open.set_driver_args(o.driver_args);
  }
  if (!o.format.empty()) {
    open.set_format(parse_format(o.format));
  }
  for (const auto &kv : o.settings) {
    const auto eq = kv.find('=');
    if (eq == std::string::npos || eq == 0) {
      throw UsageError("--setting needs key=value, got '" + kv + "'");
    }
    (*open.mutable_settings())[kv.substr(0, eq)] = kv.substr(eq + 1);
  }
  const bool per_channel = !o.freq.empty() || !o.rate.empty() ||
                           !o.gain.empty() || !o.bandwidth.empty() ||
                           !o.antenna.empty() || !o.channels.empty();
  if (!per_channel) {
    return open;
  }
  const auto dir = o.direction.empty() ? v1::RX : parse_direction(o.direction);
  for (const auto ch : radio_channels(open, o)) {
    v1::ChannelConfig *cfg = nullptr;
    for (auto &c : *open.mutable_channels()) {
      if (c.channel() == ch && matches(c, dir)) {
        cfg = &c;
        break;
      }
    }
    if (cfg == nullptr) {
      cfg = open.add_channels();
      cfg->set_channel(ch);
      if (dir == v1::TX) {
        cfg->set_direction(v1::TX);
      }
    }
    if (!o.freq.empty()) {
      cfg->set_freq(parse_number(o.freq));
    }
    if (!o.rate.empty()) {
      cfg->set_rate(parse_number(o.rate));
    }
    if (!o.gain.empty()) {
      cfg->set_gain(parse_number(o.gain));
    }
    if (!o.bandwidth.empty()) {
      cfg->set_bandwidth(parse_number(o.bandwidth));
    }
    if (!o.antenna.empty()) {
      cfg->set_antenna(o.antenna);
    }
  }
  return open;
}

std::vector<uint32_t> radio_channels(const v1::RadioOpen &open,
                                     const RadioOptions &o) {
  auto chans = parse_channels(o.channels);
  if (!chans.empty()) {
    return chans;
  }
  const auto dir = o.direction.empty() ? v1::RX : parse_direction(o.direction);
  for (const auto &c : open.channels()) {
    if (matches(c, dir) &&
        std::find(chans.begin(), chans.end(), c.channel()) == chans.end()) {
      chans.push_back(c.channel());
    }
  }
  if (chans.empty()) {
    chans.push_back(0);
  }
  return chans;
}

v1::RadioConfigure to_configure(const v1::RadioOpen &open) {
  v1::RadioConfigure c;
  c.set_radio_id(open.radio_id());
  *c.mutable_channels() = open.channels();
  *c.mutable_settings() = open.settings();
  if (!open.clock_source().empty()) {
    c.set_clock_source(open.clock_source());
  }
  if (!open.time_source().empty()) {
    c.set_time_source(open.time_source());
  }
  c.set_format(open.format());
  return c;
}

} // namespace sdrstream::ctl
