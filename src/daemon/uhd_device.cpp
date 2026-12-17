#include "sdrstreamd/uhd_device.hpp"
#include "sdrstreamd/driver_value.hpp"

#include "sdrstream/common/time.hpp"

#include <spdlog/spdlog.h>
#include <uhd/exception.hpp>
#include <uhd/types/device_addr.hpp>

#include <climits>
#include <cmath>
#include <set>

namespace sdrstreamd {

using sdrstream::host_now_ns;
using Dir = UsrpOps::Dir;
using PropType = UsrpOps::PropType;
using PropValue = UsrpOps::PropValue;

namespace {

constexpr int64_t kNsPerSec = 1000000000;

Dir uhd_dir(v1::Direction d) { return d == v1::TX ? Dir::TX : Dir::RX; }

v1::Direction proto_dir(Dir d) { return d == Dir::TX ? v1::TX : v1::RX; }

const char *dir_name(Dir d) { return d == Dir::TX ? "TX" : "RX"; }

int64_t to_ns(const uhd::time_spec_t &t) {
  return t.get_full_secs() * kNsPerSec + std::llround(t.get_frac_secs() * 1e9);
}

uhd::time_spec_t from_ns(int64_t ns) {
  int64_t secs = ns / kNsPerSec;
  int64_t rem = ns % kNsPerSec;
  if (rem < 0) {
    --secs;
    rem += kNsPerSec;
  }
  return {secs, static_cast<double>(rem) / 1e9};
}

v1::Range to_range(const uhd::range_t &r) {
  v1::Range out;
  out.set_min(r.start());
  out.set_max(r.stop());
  out.set_step(r.step());
  return out;
}

v1::Range overall(const uhd::meta_range_t &r) {
  v1::Range out;
  if (r.empty()) {
    return out;
  }
  out.set_min(r.start());
  out.set_max(r.stop());
  out.set_step(or_default([&] { return r.step(); }, 0.0));
  return out;
}

uhd::stream_cmd_t::stream_mode_t uhd_mode(v1::StreamCommand::Mode mode) {
  switch (mode) {
  case v1::StreamCommand::START_CONTINUOUS:
    return uhd::stream_cmd_t::STREAM_MODE_START_CONTINUOUS;
  case v1::StreamCommand::NUM_SAMPS_AND_DONE:
    return uhd::stream_cmd_t::STREAM_MODE_NUM_SAMPS_AND_DONE;
  case v1::StreamCommand::NUM_SAMPS_AND_MORE:
    return uhd::stream_cmd_t::STREAM_MODE_NUM_SAMPS_AND_MORE;
  default:
    return uhd::stream_cmd_t::STREAM_MODE_STOP_CONTINUOUS;
  }
}

v1::Value to_value(const PropValue &p) {
  v1::Value v;
  if (const auto *b = std::get_if<bool>(&p)) {
    v.set_b(*b);
  } else if (const auto *i = std::get_if<int>(&p)) {
    v.set_i(*i);
  } else if (const auto *d = std::get_if<double>(&p)) {
    v.set_d(*d);
  } else {
    v.set_s(std::get<std::string>(p));
  }
  return v;
}

[[noreturn]] void bad_value(const std::string &path, const char *type) {
  throw CommandError(v1::Error::INVALID_ARGUMENT,
                     "property " + path + " takes " + type);
}

bool to_bool(const std::string &path, const v1::Value &v) {
  switch (v.v_case()) {
  case v1::Value::kB:
    return v.b();
  case v1::Value::kI:
    return v.i() != 0;
  case v1::Value::kU:
    return v.u() != 0;
  case v1::Value::kS:
    if (v.s() == "true" || v.s() == "1") {
      return true;
    }
    if (v.s() == "false" || v.s() == "0") {
      return false;
    }
    break;
  default:
    break;
  }
  bad_value(path, "a bool");
}

int to_int(const std::string &path, const v1::Value &v) {
  long long x = 0;
  switch (v.v_case()) {
  case v1::Value::kB:
    x = v.b() ? 1 : 0;
    break;
  case v1::Value::kI:
    x = v.i();
    break;
  case v1::Value::kU:
    if (v.u() > static_cast<uint64_t>(INT_MAX)) {
      bad_value(path, "an int");
    }
    x = static_cast<long long>(v.u());
    break;
  case v1::Value::kD:
    if (std::trunc(v.d()) != v.d() || std::abs(v.d()) > INT_MAX) {
      bad_value(path, "an int");
    }
    x = static_cast<long long>(v.d());
    break;
  case v1::Value::kS:
    try {
      size_t used = 0;
      x = std::stoll(v.s(), &used, 0);
      if (used != v.s().size()) {
        bad_value(path, "an int");
      }
    } catch (const std::logic_error &) {
      bad_value(path, "an int");
    }
    break;
  default:
    bad_value(path, "an int");
  }
  if (x < INT_MIN || x > INT_MAX) {
    bad_value(path, "an int");
  }
  return static_cast<int>(x);
}

double to_double(const std::string &path, const v1::Value &v) {
  switch (v.v_case()) {
  case v1::Value::kD:
    return v.d();
  case v1::Value::kI:
    return static_cast<double>(v.i());
  case v1::Value::kU:
    return static_cast<double>(v.u());
  case v1::Value::kS:
    try {
      size_t used = 0;
      const double d = std::stod(v.s(), &used);
      if (used == v.s().size()) {
        return d;
      }
    } catch (const std::logic_error &) {
    }
    break;
  default:
    break;
  }
  bad_value(path, "a double");
}

v1::Value sensor_value(const uhd::sensor_value_t &s) {
  v1::Value v;
  switch (s.type) {
  case uhd::sensor_value_t::BOOLEAN:
    v.set_b(s.to_bool());
    break;
  case uhd::sensor_value_t::INTEGER:
    v.set_i(s.to_int());
    break;
  case uhd::sensor_value_t::REALNUM:
    v.set_d(s.to_real());
    break;
  default:
    v.set_s(s.value);
    break;
  }
  return v;
}

bool is_path(const std::string &key) { return !key.empty() && key[0] == '/'; }

void check_settings(const google::protobuf::Map<std::string, std::string> &s) {
  for (const auto &[k, v] : s) {
    if (!is_path(k)) {
      throw CommandError(v1::Error::INVALID_ARGUMENT,
                         "UHD settings are property tree paths, not '" + k +
                             "'");
    }
  }
}

} // namespace

// Sets the device command time for the calls made while it lives.
class UhdDevice::CommandTime {
public:
  CommandTime(UsrpOps &ops, const std::optional<uhd::time_spec_t> &t)
      : ops_(ops), timed_(t.has_value()) {
    if (timed_) {
      ops_.set_command_time(*t);
    }
  }
  ~CommandTime() {
    if (timed_) {
      try {
        ops_.clear_command_time();
      } catch (const std::exception &e) {
        spdlog::warn("clearing the command time failed: {}", e.what());
      }
    }
  }
  CommandTime(const CommandTime &) = delete;
  CommandTime &operator=(const CommandTime &) = delete;

private:
  UsrpOps &ops_;
  bool timed_;
};

std::string uhd_format(v1::SampleFormat format) {
  switch (format) {
  case v1::CF32:
    return "fc32";
  case v1::CS16:
    return "sc16";
  case v1::CS8:
    return "sc8";
  default:
    return "";
  }
}

std::string uhd_device_args(const std::string &driver_args) {
  uhd::device_addr_t args(driver_args);
  if (args.has_key("backend")) {
    args.pop("backend");
  }
  return args.to_string();
}

UhdDevice::UhdDevice(const v1::RadioOpen &open, std::unique_ptr<UsrpOps> ops)
    : ops_(std::move(ops)), open_(open) {
  if (open.format() != v1::FORMAT_UNSPECIFIED) {
    if (uhd_format(open.format()).empty()) {
      throw CommandError(v1::Error::INVALID_ARGUMENT,
                         "UHD does not stream " +
                             v1::SampleFormat_Name(open.format()));
    }
    format_ = open.format();
  }
  mboard_ = ops_->get_mboard_name();
  rfnoc_ = ops_->is_rfnoc();
  agc_.assign(ops_->get_num_channels(Dir::RX), false);
  spdlog::info("uhd: opened {} with {} RX and {} TX channels", mboard_,
               agc_.size(), ops_->get_num_channels(Dir::TX));
}

UhdDevice::~UhdDevice() {
  try {
    close();
  } catch (const std::exception &e) {
    spdlog::warn("closing {}: {}", mboard_, e.what());
  }
}

UsrpOps &UhdDevice::ops() const {
  if (!ops_) {
    throw CommandError(v1::Error::FAILED_PRECONDITION, "the radio is closed");
  }
  return *ops_;
}

void UhdDevice::close() {
  rx_.stop();
  tx_.stop();
  if (!ops_) {
    return;
  }
  if (rx_stream_ && rx_continuous_) {
    uhd::stream_cmd_t stop(uhd::stream_cmd_t::STREAM_MODE_STOP_CONTINUOUS);
    stop.stream_now = true;
    try {
      rx_stream_->issue_stream_cmd(stop);
    } catch (const std::exception &e) {
      spdlog::warn("stopping {}: {}", mboard_, e.what());
    }
  }
  rx_continuous_ = false;
  rx_stream_.reset();
  tx_stream_.reset();
  ops_.reset();
}

void UhdDevice::check_channel(Dir dir, uint32_t channel) const {
  if (channel >= ops().get_num_channels(dir)) {
    throw CommandError(v1::Error::INVALID_ARGUMENT,
                       std::string("no ") + dir_name(dir) + " channel " +
                           std::to_string(channel));
  }
}

uhd::time_spec_t UhdDevice::device_time(const At &at) {
  if (at->next_pps) {
    return ops().get_time_last_pps() + uhd::time_spec_t(1.0);
  }
  return from_ns(at->ns);
}

v1::Capabilities UhdDevice::capabilities() {
  v1::Capabilities c;
  c.set_hardware_time(true);
  c.set_timed_commands(true);
  c.set_timed_streams(true);
  c.set_chained_bursts(true);
  c.set_pps(true);
  c.set_property_tree(true);
  c.set_registers(false);
  c.set_gpio(!or_default([&] { return ops().get_gpio_banks(); },
                         std::vector<std::string>())
                  .empty());
  bool sensors = !ops().get_mboard_sensor_names().empty();
  for (size_t ch = 0; ch < agc_.size() && !sensors; ++ch) {
    sensors = !ops().get_sensor_names(Dir::RX, ch).empty();
  }
  c.set_sensors(sensors);
  c.set_device_barrier(true);
  return c;
}

v1::ChannelState UhdDevice::state(Dir dir, uint32_t ch) {
  auto &u = ops();
  v1::ChannelState s;
  s.set_channel(ch);
  s.set_direction(proto_dir(dir));
  s.set_freq(u.get_freq(dir, ch));
  s.set_rate(u.get_rate(dir, ch));
  s.set_bandwidth(or_default([&] { return u.get_bandwidth(dir, ch); }, 0.0));
  s.set_gain(u.get_gain(dir, "", ch));
  for (const auto &g : u.get_gain_names(dir, ch)) {
    (*s.mutable_gains())[g] = u.get_gain(dir, g, ch);
  }
  s.set_antenna(
      or_default([&] { return u.get_antenna(dir, ch); }, std::string()));
  s.set_agc(dir == Dir::RX && ch < agc_.size() && agc_[ch]);
  return s;
}

v1::RadioInfoReply UhdDevice::info() {
  auto &u = ops();
  v1::RadioInfoReply r;
  r.set_driver("uhd");
  r.set_hardware_key(mboard_);
  *r.mutable_capabilities() = capabilities();
  for (const auto dir : {Dir::RX, Dir::TX}) {
    const auto n = u.get_num_channels(dir);
    if (n > 0 && r.hardware_info().empty()) {
      const auto hw = u.get_usrp_info(dir, 0);
      for (const auto &key : hw.keys()) {
        (*r.mutable_hardware_info())[key] = hw[key];
      }
    }
    for (size_t ch = 0; ch < n; ++ch) {
      auto *c = r.add_channels();
      c->set_channel(static_cast<uint32_t>(ch));
      c->set_direction(proto_dir(dir));
      for (const auto &range : u.get_freq_range(dir, ch)) {
        *c->add_freq_ranges() = to_range(range);
      }
      for (const auto &range : u.get_rates(dir, ch)) {
        *c->add_rate_ranges() = to_range(range);
      }
      for (const auto &range :
           or_default([&] { return u.get_bandwidth_range(dir, ch); },
                      uhd::freq_range_t())) {
        *c->add_bandwidth_ranges() = to_range(range);
      }
      *c->mutable_gain_range() = overall(u.get_gain_range(dir, "", ch));
      for (const auto &g : u.get_gain_names(dir, ch)) {
        (*c->mutable_gain_elements())[g] =
            overall(u.get_gain_range(dir, g, ch));
      }
      for (const auto &a : u.get_antennas(dir, ch)) {
        c->add_antennas(a);
      }
      for (const auto f : {v1::CF32, v1::CS16, v1::CS8}) {
        c->add_formats(f);
      }
      c->set_native_format(v1::CS16);
      c->set_native_full_scale(32768);
      *r.add_state() = state(dir, static_cast<uint32_t>(ch));
    }
  }
  r.set_master_clock_rate(u.get_master_clock_rate());
  for (const auto &s : or_default([&] { return u.get_clock_sources(); },
                                  std::vector<std::string>())) {
    r.add_clock_sources(s);
  }
  for (const auto &s : or_default([&] { return u.get_time_sources(); },
                                  std::vector<std::string>())) {
    r.add_time_sources(s);
  }
  for (const auto &s : u.get_mboard_sensor_names()) {
    r.add_sensors(s);
  }
  for (const auto &s : or_default([&] { return u.get_gpio_banks(); },
                                  std::vector<std::string>())) {
    r.add_gpio_banks(s);
  }
  return r;
}

void UhdDevice::apply_channel(const v1::ChannelConfig &c, const At &at) {
  auto &u = ops();
  const auto dir = uhd_dir(c.direction());
  const auto ch = c.channel();
  if (c.has_rate()) {
    u.set_rate(dir, c.rate(), ch);
  }
  if (c.has_bandwidth()) {
    u.set_bandwidth(dir, c.bandwidth(), ch);
  }
  if (c.has_antenna()) {
    u.set_antenna(dir, c.antenna(), ch);
  }
  if (c.has_agc()) {
    u.set_rx_agc(c.agc(), ch);
    agc_[ch] = c.agc();
  }
  if (c.has_gain()) {
    u.set_gain(dir, c.gain(), "", ch);
  }
  for (const auto &[name, value] : c.gains()) {
    u.set_gain(dir, value, name, ch);
  }
  if (c.has_dc_offset_auto()) {
    u.set_rx_dc_offset(c.dc_offset_auto(), ch);
  }
  if (c.has_iq_balance_auto()) {
    u.set_rx_iq_balance(c.iq_balance_auto(), ch);
  }
  for (const auto &[k, v] : c.settings()) {
    v1::Value value;
    value.set_s(v);
    write_property(k, value);
  }
  if (c.has_freq()) {
    u.set_freq(dir, uhd::tune_request_t(c.freq()), ch);
  }
  if (dir == Dir::RX) {
    const auto t = at ? std::optional(at->ns) : std::nullopt;
    if (c.has_rate()) {
      rx_.set_rate(ch, u.get_rate(dir, ch), t);
    }
    if (c.has_freq()) {
      rx_.set_freq(ch, u.get_freq(dir, ch), t);
    }
  }
}

std::vector<uint32_t> UhdDevice::default_rx_channels() const {
  std::set<uint32_t> chans;
  for (const auto &c : open_.channels()) {
    if (c.direction() != v1::TX) {
      chans.insert(c.channel());
    }
  }
  if (chans.empty()) {
    chans.insert(0);
  }
  return {chans.begin(), chans.end()};
}

v1::ConfigureReply UhdDevice::configure(const v1::RadioConfigure &cfg,
                                        const At &at) {
  if (cfg.format() != v1::FORMAT_UNSPECIFIED &&
      uhd_format(cfg.format()).empty()) {
    throw CommandError(v1::Error::INVALID_ARGUMENT,
                       "UHD does not stream " +
                           v1::SampleFormat_Name(cfg.format()));
  }
  check_settings(cfg.settings());
  for (const auto &c : cfg.channels()) {
    const auto dir = uhd_dir(c.direction());
    check_channel(dir, c.channel());
    check_settings(c.settings());
    if (c.has_freq_correction_ppm() && c.freq_correction_ppm() != 0.0) {
      throw CommandError(v1::Error::UNSUPPORTED,
                         "UHD has no frequency correction");
    }
    if (dir == Dir::TX &&
        (c.has_agc() || c.has_dc_offset_auto() || c.has_iq_balance_auto())) {
      throw CommandError(v1::Error::UNSUPPORTED,
                         "UHD has no TX AGC or automatic DC offset and IQ "
                         "balance");
    }
  }
  At when = at;
  if (at && at->next_pps) {
    when = DeviceTime{to_ns(device_time(at)), false};
  }
  {
    CommandTime ct(ops(),
                   when ? std::optional(from_ns(when->ns)) : std::nullopt);
    if (cfg.has_clock_source()) {
      ops().set_clock_source(cfg.clock_source());
    }
    if (cfg.has_time_source()) {
      ops().set_time_source(cfg.time_source());
    }
    for (const auto &[k, v] : cfg.settings()) {
      v1::Value value;
      value.set_s(v);
      write_property(k, value);
    }
    for (const auto &c : cfg.channels()) {
      apply_channel(c, when);
    }
  }
  v1::ConfigureReply reply;
  const bool reformat =
      cfg.format() != v1::FORMAT_UNSPECIFIED && cfg.format() != format_;
  if (reformat) {
    format_ = cfg.format();
  }
  if (reformat && tx_stream_) {
    open_tx(tx_channels_);
  }
  if (!agc_.empty() && (!rx_stream_ || reformat)) {
    const bool had = rx_stream_ != nullptr;
    open_rx(had ? rx_channels_ : default_rx_channels());
    if (had) {
      for (const auto &id : rx_.sink_ids()) {
        reply.add_restarted_streams(id);
      }
    }
  }
  if (cfg.channels().empty()) {
    for (const auto ch : rx_channels_) {
      *reply.add_state() = state(Dir::RX, ch);
    }
  }
  for (const auto &c : cfg.channels()) {
    *reply.add_state() = state(uhd_dir(c.direction()), c.channel());
  }
  reply.set_master_clock_rate(ops().get_master_clock_rate());
  return reply;
}

v1::TuneReply UhdDevice::tune(const v1::Tune &t, const At &at) {
  const auto dir = uhd_dir(t.direction());
  std::vector<uint32_t> chans(t.channels().begin(), t.channels().end());
  if (chans.empty()) {
    chans = dir == Dir::RX ? rx_channels_ : tx_channels_;
  }
  if (chans.empty()) {
    chans.push_back(0);
  }
  for (const auto ch : chans) {
    check_channel(dir, ch);
  }
  uhd::tune_request_t req = t.has_lo_offset()
                                ? uhd::tune_request_t(t.freq(), t.lo_offset())
                                : uhd::tune_request_t(t.freq());
  for (const auto &[k, v] : t.args()) {
    req.args[k] = v;
  }
  std::optional<uhd::time_spec_t> when;
  if (at) {
    when = device_time(at);
  }
  std::vector<uhd::tune_result_t> results;
  {
    CommandTime ct(ops(), when);
    for (const auto ch : chans) {
      results.push_back(ops().set_freq(dir, req, ch));
    }
  }
  const double sign = dir == Dir::RX ? 1.0 : -1.0;
  v1::TuneReply reply;
  for (size_t i = 0; i < chans.size(); ++i) {
    auto *r = reply.add_results();
    r->set_channel(chans[i]);
    r->set_requested(t.freq());
    r->set_actual_rf(results[i].actual_rf_freq);
    r->set_actual_dsp(results[i].actual_dsp_freq);
    r->set_centre(results[i].actual_rf_freq -
                  sign * results[i].actual_dsp_freq);
    if (dir == Dir::RX) {
      rx_.set_freq(chans[i], r->centre(),
                   when ? std::optional(to_ns(*when)) : std::nullopt);
    }
  }
  return reply;
}

uhd::time_spec_t UhdDevice::multi_channel_start() {
  if (chain_next_ns_) {
    return from_ns(*chain_next_ns_);
  }
  return ops().get_time_now() + from_ns(kMultiChannelLeadNs);
}

void UhdDevice::stream_command(const v1::StreamCommand &cmd, const At &at) {
  if (cmd.direction() == v1::TX) {
    throw CommandError(v1::Error::UNSUPPORTED,
                       "TX stream commands are not implemented yet");
  }
  const auto mode = cmd.mode();
  if (mode == v1::StreamCommand::MODE_UNSPECIFIED) {
    throw CommandError(v1::Error::INVALID_ARGUMENT, "stream command mode");
  }
  const bool burst = mode == v1::StreamCommand::NUM_SAMPS_AND_DONE ||
                     mode == v1::StreamCommand::NUM_SAMPS_AND_MORE;
  if (burst && cmd.num_samples() == 0) {
    throw CommandError(v1::Error::INVALID_ARGUMENT,
                       "a burst needs num_samples");
  }
  if (!rx_stream_) {
    throw CommandError(v1::Error::FAILED_PRECONDITION,
                       "the radio has no receive streamer");
  }
  uhd::stream_cmd_t sc(uhd_mode(mode));
  sc.num_samps = burst ? cmd.num_samples() : 0;
  sc.stream_now = !at;
  if (at) {
    sc.time_spec = device_time(at);
  }
  if (mode == v1::StreamCommand::STOP || mode == v1::StreamCommand::FINISH) {
    chain_next_ns_.reset();
    if (mode == v1::StreamCommand::FINISH && rfnoc_) {
      return;
    }
    rx_stream_->issue_stream_cmd(sc);
    if (mode == v1::StreamCommand::STOP) {
      rx_continuous_ = false;
      rx_.on_command(mode);
    }
    return;
  }
  if (sc.stream_now && rx_channels_.size() > 1) {
    sc.stream_now = false;
    sc.time_spec = multi_channel_start();
  }
  rx_.on_command(mode);
  rx_stream_->issue_stream_cmd(sc);
  rx_continuous_ = mode == v1::StreamCommand::START_CONTINUOUS;
  if (mode == v1::StreamCommand::NUM_SAMPS_AND_MORE && !sc.stream_now) {
    const double rate = ops().get_rate(Dir::RX, rx_channels_.front());
    chain_next_ns_ =
        to_ns(sc.time_spec) +
        std::llround(static_cast<double>(sc.num_samps) * 1e9 / rate);
  } else {
    chain_next_ns_.reset();
  }
}

std::vector<std::string>
UhdDevice::open_rx(const std::vector<uint32_t> &channels) {
  for (const auto ch : channels) {
    check_channel(Dir::RX, ch);
  }
  std::vector<std::string> side;
  rx_.pause();
  const bool restart = rx_stream_ && rx_continuous_;
  if (rx_stream_) {
    if (rx_continuous_) {
      uhd::stream_cmd_t stop(uhd::stream_cmd_t::STREAM_MODE_STOP_CONTINUOUS);
      stop.stream_now = true;
      rx_stream_->issue_stream_cmd(stop);
    }
    rx_stream_.reset();
    side.push_back("rx_streamer_closed");
  }
  rx_continuous_ = false;
  chain_next_ns_.reset();
  uhd::stream_args_t args(uhd_format(format_), kWireFormat);
  args.channels.assign(channels.begin(), channels.end());
  rx_stream_ = ops().get_rx_stream(args);
  rx_channels_ = channels;
  rx_mtu_ = rx_stream_->get_max_num_samps();
  if (mboard_.find("B2") != std::string::npos) {
    side.push_back("device_time_rewritten");
  }
  RxStreamer st;
  st.channels = channels;
  st.format = format_;
  st.mtu = rx_mtu_;
  for (const auto ch : channels) {
    st.rate.push_back(ops().get_rate(Dir::RX, ch));
    st.freq.push_back(ops().get_freq(Dir::RX, ch));
  }
  rx_.open(this, std::move(st));
  if (restart) {
    rx_.on_command(v1::StreamCommand::START_CONTINUOUS);
    uhd::stream_cmd_t start(uhd::stream_cmd_t::STREAM_MODE_START_CONTINUOUS);
    start.stream_now = channels.size() == 1;
    if (!start.stream_now) {
      start.time_spec = multi_channel_start();
    }
    rx_stream_->issue_stream_cmd(start);
    rx_continuous_ = true;
    side.push_back("rx_restarted");
  }
  spdlog::info("uhd: {} RX streamer on {} channel(s), {} samples a packet",
               mboard_, channels.size(), rx_mtu_);
  return side;
}

std::vector<std::string>
UhdDevice::open_tx(const std::vector<uint32_t> &channels) {
  for (const auto ch : channels) {
    check_channel(Dir::TX, ch);
  }
  std::vector<std::string> side;
  tx_.pause();
  if (tx_stream_) {
    tx_stream_.reset();
    side.push_back("tx_streamer_closed");
  }
  uhd::stream_args_t args(uhd_format(format_), kWireFormat);
  args.channels.assign(channels.begin(), channels.end());
  tx_stream_ = ops().get_tx_stream(args);
  tx_channels_ = channels;
  tx_in_burst_ = false;
  TxStreamer st;
  st.channels = channels;
  st.format = format_;
  st.mtu = tx_stream_->get_max_num_samps();
  spdlog::info("uhd: {} TX streamer on {} channel(s), {} samples a packet",
               mboard_, channels.size(), st.mtu);
  tx_.open(this, std::move(st));
  return side;
}

v1::SetChannelsReply UhdDevice::set_channels(const v1::SetChannels &cmd) {
  if (cmd.channels().empty()) {
    throw CommandError(v1::Error::INVALID_ARGUMENT, "no channels");
  }
  const std::vector<uint32_t> chans(cmd.channels().begin(),
                                    cmd.channels().end());
  v1::SetChannelsReply reply;
  if (cmd.direction() == v1::TX) {
    for (auto &s : open_tx(chans)) {
      reply.add_side_effects(std::move(s));
    }
    reply.set_max_packet_samples(
        static_cast<uint32_t>(tx_stream_->get_max_num_samps()));
  } else {
    for (auto &s : open_rx(chans)) {
      reply.add_side_effects(std::move(s));
    }
    reply.set_max_packet_samples(static_cast<uint32_t>(rx_mtu_));
  }
  *reply.mutable_channels() = cmd.channels();
  return reply;
}

v1::TimeReply UhdDevice::get_time(const std::string &what) {
  const bool pps = what == "PPS" || what == "pps";
  if (!pps && !what.empty() && what != "now") {
    throw CommandError(v1::Error::UNSUPPORTED,
                       "UHD has no time '" + what + "'");
  }
  auto &u = ops();
  v1::TimeReply r;
  r.set_host_before_ns(host_now_ns());
  r.set_device_time_ns(to_ns(pps ? u.get_time_last_pps() : u.get_time_now()));
  r.set_host_after_ns(host_now_ns());
  return r;
}

void UhdDevice::set_time(const v1::SetTime &cmd) {
  const auto &what = cmd.what();
  const bool pps = cmd.at_next_pps() || what == "PPS" || what == "pps";
  if (!pps && !what.empty() && what != "now") {
    throw CommandError(v1::Error::UNSUPPORTED,
                       "UHD has no time '" + what + "'");
  }
  if (pps) {
    ops().set_time_next_pps(from_ns(cmd.time_ns()));
  } else {
    ops().set_time_now(from_ns(cmd.time_ns()));
  }
}

v1::TimeReply UhdDevice::readback_time() { return get_time(""); }

v1::DriverAccessReply UhdDevice::driver_access(const v1::DriverAccess &cmd,
                                               const At &at) {
  switch (cmd.kind()) {
  case v1::DriverAccess::PROPERTY:
    return property(cmd, at);
  case v1::DriverAccess::GPIO:
    return gpio(cmd, at);
  case v1::DriverAccess::SENSOR:
    return sensor(cmd);
  case v1::DriverAccess::SETTING:
    throw CommandError(v1::Error::UNSUPPORTED,
                       "the UHD backend has no settings; use PROPERTY");
  case v1::DriverAccess::REGISTER:
    throw CommandError(v1::Error::UNSUPPORTED,
                       "the UHD backend has no register access");
  default:
    throw CommandError(v1::Error::INVALID_ARGUMENT, "driver access kind");
  }
}

namespace {

PropValue read_property(UsrpOps &u, const std::string &path) {
  for (const auto type :
       {PropType::BOOL, PropType::INT, PropType::DOUBLE, PropType::STRING}) {
    try {
      return u.tree_get(path, type);
    } catch (const uhd::type_error &) {
    }
  }
  throw CommandError(v1::Error::INVALID_ARGUMENT,
                     "property " + path +
                         " is not a bool, int, double or string");
}

} // namespace

void UhdDevice::write_property(const std::string &path,
                               const v1::Value &value) {
  auto &u = ops();
  require_found(u.tree_exists(path), "property " + path);
  const auto current = read_property(u, path);
  PropValue next;
  if (std::holds_alternative<bool>(current)) {
    next = to_bool(path, value);
  } else if (std::holds_alternative<int>(current)) {
    next = to_int(path, value);
  } else if (std::holds_alternative<double>(current)) {
    next = to_double(path, value);
  } else {
    next = value_string(value);
  }
  u.tree_set(path, next);
}

v1::DriverAccessReply UhdDevice::property(const v1::DriverAccess &cmd,
                                          const At &at) {
  auto &u = ops();
  const auto &path = cmd.name().empty() ? std::string("/") : cmd.name();
  v1::DriverAccessReply r;
  const auto op = access_op(cmd);
  const bool found = path == "/" || u.tree_exists(path);
  r.set_exists(found);
  if (op == v1::DriverAccess::EXISTS) {
    return r;
  }
  require_found(found, "property " + path);
  if (op == v1::DriverAccess::LIST) {
    for (const auto &n : u.tree_list(path)) {
      r.add_names(n);
    }
    return r;
  }
  if (op == v1::DriverAccess::SET) {
    CommandTime ct(u, at ? std::optional(device_time(at)) : std::nullopt);
    write_property(path, cmd.value());
  }
  *r.mutable_value() = to_value(read_property(u, path));
  return r;
}

v1::DriverAccessReply UhdDevice::gpio(const v1::DriverAccess &cmd,
                                      const At &at) {
  auto &u = ops();
  const auto banks = u.get_gpio_banks();
  v1::DriverAccessReply r;
  const auto op = access_op(cmd);
  if (op == v1::DriverAccess::LIST) {
    for (const auto &n : banks) {
      r.add_names(n);
    }
    return r;
  }
  const auto slash = cmd.name().find('/');
  const auto bank = cmd.name().substr(0, slash);
  const bool found = contains(banks, bank);
  r.set_exists(found);
  if (op == v1::DriverAccess::EXISTS) {
    return r;
  }
  if (slash == std::string::npos || slash + 1 == cmd.name().size()) {
    throw CommandError(v1::Error::INVALID_ARGUMENT,
                       "a GPIO name is BANK/ATTR, not '" + cmd.name() + "'");
  }
  require_found(found, "GPIO bank '" + bank + "'");
  const auto attr = cmd.name().substr(slash + 1);
  if (op == v1::DriverAccess::SET) {
    const auto value = static_cast<uint32_t>(value_uint(cmd.value()));
    const auto mask =
        cmd.mask() != 0 ? static_cast<uint32_t>(cmd.mask()) : 0xffffffffu;
    CommandTime ct(u, at ? std::optional(device_time(at)) : std::nullopt);
    u.set_gpio_attr(bank, attr, value, mask);
  }
  r.mutable_value()->set_u(u.get_gpio_attr(bank, attr));
  return r;
}

v1::DriverAccessReply UhdDevice::sensor(const v1::DriverAccess &cmd) {
  auto &u = ops();
  const auto dir = uhd_dir(cmd.direction());
  const bool chan = cmd.has_channel();
  if (chan) {
    check_channel(dir, cmd.channel());
  }
  const auto names = chan ? u.get_sensor_names(dir, cmd.channel())
                          : u.get_mboard_sensor_names();
  v1::DriverAccessReply r;
  const auto op = access_op(cmd);
  if (op == v1::DriverAccess::LIST) {
    for (const auto &n : names) {
      r.add_names(n);
    }
    return r;
  }
  const bool found = contains(names, cmd.name());
  r.set_exists(found);
  if (op == v1::DriverAccess::EXISTS) {
    return r;
  }
  if (op == v1::DriverAccess::SET) {
    throw CommandError(v1::Error::INVALID_ARGUMENT, "sensors are read only");
  }
  require_found(found, "sensor '" + cmd.name() + "'");
  *r.mutable_value() =
      sensor_value(chan ? u.get_sensor(dir, cmd.name(), cmd.channel())
                        : u.get_mboard_sensor(cmd.name()));
  return r;
}

void UhdDevice::mark_streams(uint64_t marker_id) { rx_.mark(marker_id); }

void UhdDevice::emit_tags(const std::vector<v1::Tag> &tags, const At &at) {
  rx_.add_tags(tags,
               at && !at->next_pps ? std::optional(at->ns) : std::nullopt);
}

RxRead UhdDevice::read(void *const *buffs, size_t max, int64_t timeout_us) {
  uhd::rx_metadata_t md;
  const uhd::rx_streamer::buffs_type b(buffs, rx_channels_.size());
  const size_t n =
      rx_stream_->recv(b, max, md, static_cast<double>(timeout_us) / 1e6, true);
  RxRead r;
  r.has_time = md.has_time_spec;
  r.time_ns = to_ns(md.time_spec);
  switch (md.error_code) {
  case uhd::rx_metadata_t::ERROR_CODE_NONE:
    r.n = n;
    r.end_burst = md.end_of_burst;
    break;
  case uhd::rx_metadata_t::ERROR_CODE_TIMEOUT:
    r.error = RxRead::Error::TIMEOUT;
    break;
  case uhd::rx_metadata_t::ERROR_CODE_OVERFLOW:
    r.error = RxRead::Error::OVERFLOW;
    break;
  case uhd::rx_metadata_t::ERROR_CODE_LATE_COMMAND:
    r.error = RxRead::Error::LATE;
    break;
  case uhd::rx_metadata_t::ERROR_CODE_BROKEN_CHAIN:
    r.error = RxRead::Error::BROKEN_CHAIN;
    break;
  default:
    r.error = RxRead::Error::OTHER;
    r.message = md.strerror();
  }
  return r;
}

TxWrite UhdDevice::write(const void *const *buffs, size_t n, const TxMeta &meta,
                         int64_t timeout_us) {
  uhd::tx_metadata_t md;
  md.start_of_burst = meta.sob;
  md.end_of_burst = meta.eob;
  if (meta.time_ns) {
    md.has_time_spec = true;
    md.time_spec = from_ns(*meta.time_ns);
  } else if (!tx_in_burst_ && tx_channels_.size() > 1 && n > 0) {
    md.has_time_spec = true;
    md.time_spec = ops().get_time_now() + from_ns(kMultiChannelLeadNs);
  }
  const uhd::tx_streamer::buffs_type b(buffs, tx_channels_.size());
  TxWrite w;
  w.n = tx_stream_->send(b, n, md, static_cast<double>(timeout_us) / 1e6);
  if (w.n > 0 || (n == 0 && meta.eob)) {
    tx_in_burst_ = !(meta.eob && w.n == n);
  }
  if (w.n < n) {
    w.error = TxWrite::Error::TIMEOUT;
  }
  return w;
}

TxStatus UhdDevice::status(int64_t timeout_us) {
  uhd::async_metadata_t md;
  TxStatus s;
  if (!tx_stream_->recv_async_msg(md, static_cast<double>(timeout_us) / 1e6)) {
    return s;
  }
  s.has_time = md.has_time_spec;
  s.time_ns = to_ns(md.time_spec);
  switch (md.event_code) {
  case uhd::async_metadata_t::EVENT_CODE_BURST_ACK:
    s.kind = TxStatus::Kind::ACK;
    break;
  case uhd::async_metadata_t::EVENT_CODE_UNDERFLOW:
  case uhd::async_metadata_t::EVENT_CODE_UNDERFLOW_IN_PACKET:
    s.kind = TxStatus::Kind::UNDERFLOW;
    break;
  case uhd::async_metadata_t::EVENT_CODE_TIME_ERROR:
    s.kind = TxStatus::Kind::LATE;
    break;
  case uhd::async_metadata_t::EVENT_CODE_SEQ_ERROR:
  case uhd::async_metadata_t::EVENT_CODE_SEQ_ERROR_IN_BURST:
    s.kind = TxStatus::Kind::SEQUENCE;
    break;
  case uhd::async_metadata_t::EVENT_CODE_USER_PAYLOAD:
    s.kind = TxStatus::Kind::NONE;
    break;
  default:
    s.kind = TxStatus::Kind::OTHER;
    s.message = "async event " + std::to_string(md.event_code);
  }
  return s;
}

std::unique_ptr<Device> open_uhd(const v1::RadioOpen &open) {
  std::unique_ptr<UsrpOps> ops;
  try {
    ops = make_usrp_ops(uhd_device_args(open.driver_args()));
  } catch (const uhd::key_error &e) {
    throw CommandError(v1::Error::NOT_FOUND, e.what());
  }
  return std::make_unique<UhdDevice>(open, std::move(ops));
}

} // namespace sdrstreamd
