#include "sdrstreamd/soapy_device.hpp"
#include "sdrstreamd/driver_value.hpp"
#include "sdrstreamd/rtlsdr_model.hpp"

#include "sdrstream/common/time.hpp"

#include <SoapySDR/Device.hpp>
#include <SoapySDR/Errors.hpp>
#include <SoapySDR/Formats.hpp>
#include <SoapySDR/Logger.hpp>
#include <SoapySDR/Types.hpp>
#include <spdlog/spdlog.h>

#include <algorithm>
#include <map>
#include <mutex>
#include <set>
#include <sstream>

namespace sdrstreamd {

using sdrstream::host_now_ns;

namespace {

int soapy_dir(v1::Direction d) {
  return d == v1::TX ? SOAPY_SDR_TX : SOAPY_SDR_RX;
}

v1::Direction proto_dir(int d) { return d == SOAPY_SDR_TX ? v1::TX : v1::RX; }

v1::Range to_range(const SoapySDR::Range &r) {
  v1::Range out;
  out.set_min(r.minimum());
  out.set_max(r.maximum());
  out.set_step(r.step());
  return out;
}

void check_soapy(int ret, const std::string &what) {
  if (ret != 0) {
    throw CommandError(v1::Error::DRIVER_ERROR,
                       what + ": " + SoapySDR::errToStr(ret));
  }
}

std::optional<int64_t> at_ns(const At &at) {
  if (!at) {
    return std::nullopt;
  }
  if (at->next_pps) {
    throw CommandError(v1::Error::UNSUPPORTED,
                       "the Soapy backend cannot time commands to a PPS edge");
  }
  return at->ns;
}

// Sets the driver's command time for the calls made while it lives.
class CommandTime {
public:
  CommandTime(SoapySDR::Device *dev, const At &at) : dev_(dev) {
    if (const auto t = at_ns(at)) {
      dev_->setHardwareTime(*t, "CMD");
      timed_ = true;
    }
  }
  ~CommandTime() {
    if (timed_) {
      try {
        dev_->setHardwareTime(0, "CMD");
      } catch (const std::exception &e) {
        spdlog::warn("clearing the command time failed: {}", e.what());
      }
    }
  }
  CommandTime(const CommandTime &) = delete;
  CommandTime &operator=(const CommandTime &) = delete;

private:
  SoapySDR::Device *dev_;
  bool timed_ = false;
};

void soapy_log(const SoapySDRLogLevel level, const char *message) {
  if (level <= SOAPY_SDR_ERROR) {
    spdlog::error("soapy: {}", message);
  } else if (level <= SOAPY_SDR_WARNING) {
    spdlog::warn("soapy: {}", message);
  } else if (level <= SOAPY_SDR_INFO) {
    spdlog::info("soapy: {}", message);
  } else {
    spdlog::debug("soapy: {}", message);
  }
}

} // namespace

SoapyDriverTraits soapy_driver_traits(const std::string &module) {
  static const std::map<std::string, SoapyDriverTraits> known = {
      {"uhd", {true, true, true}},
      {"sdrstream_sim", {true, true, true}},
      {"rtlsdr", {false, false, false, false}},
  };
  const auto it = known.find(module);
  return it == known.end() ? SoapyDriverTraits{} : it->second;
}

std::string soapy_module(const std::string &driver_args,
                         const std::string &driver_key) {
  const auto args = SoapySDR::KwargsFromString(driver_args);
  const auto it = args.find("driver");
  return it == args.end() || it->second.empty() ? driver_key : it->second;
}

std::string soapy_format(v1::SampleFormat format) {
  switch (format) {
  case v1::CF32:
    return SOAPY_SDR_CF32;
  case v1::CS16:
    return SOAPY_SDR_CS16;
  case v1::CS8:
    return SOAPY_SDR_CS8;
  case v1::CU8:
    return SOAPY_SDR_CU8;
  default:
    return "";
  }
}

v1::SampleFormat from_soapy_format(const std::string &name) {
  for (const auto f : {v1::CF32, v1::CS16, v1::CS8, v1::CU8}) {
    if (soapy_format(f) == name) {
      return f;
    }
  }
  return v1::FORMAT_UNSPECIFIED;
}

SoapyDevice::SoapyDevice(const v1::RadioOpen &open)
    : SoapyDevice(open, librtlsdr_usb_strings) {}

SoapyDevice::SoapyDevice(const v1::RadioOpen &open,
                         const UsbStringsLookup &usb_lookup)
    : open_(open) {
  static std::once_flag log_once;
  std::call_once(log_once, [] { SoapySDR::registerLogHandler(&soapy_log); });
  dev_ = SoapySDR::Device::make(open.driver_args());
  try {
    driver_ = dev_->getDriverKey();
    module_ = soapy_module(open.driver_args(), driver_);
    traits_ = soapy_driver_traits(module_);
    usb_ = rtl_usb_strings(driver_, dev_->getHardwareInfo(), usb_lookup);
    if (usb_) {
      model_ = rtl_model(*usb_);
    }
    if (open.format() != v1::FORMAT_UNSPECIFIED) {
      format_ = open.format();
    } else if (dev_->getNumChannels(SOAPY_SDR_RX) > 0) {
      double full_scale = 0;
      const auto native = from_soapy_format(
          dev_->getNativeStreamFormat(SOAPY_SDR_RX, 0, full_scale));
      const auto formats = dev_->getStreamFormats(SOAPY_SDR_RX, 0);
      format_ = native != v1::FORMAT_UNSPECIFIED    ? native
                : contains(formats, SOAPY_SDR_CS16) ? v1::CS16
                                                    : v1::CF32;
    }
  } catch (...) {
    SoapySDR::Device::unmake(dev_);
    dev_ = nullptr;
    throw;
  }
}

SoapyDevice::~SoapyDevice() {
  try {
    close();
  } catch (const std::exception &e) {
    spdlog::warn("closing {}: {}", driver_, e.what());
  }
}

void SoapyDevice::close() {
  rx_.stop();
  tx_.stop();
  if (!dev_) {
    return;
  }
  if (rx_stream_) {
    dev_->deactivateStream(rx_stream_);
    dev_->closeStream(rx_stream_);
    rx_stream_ = nullptr;
  }
  close_tx();
  SoapySDR::Device::unmake(dev_);
  dev_ = nullptr;
}

void SoapyDevice::check_channel(int dir, uint32_t channel) const {
  if (channel >= dev_->getNumChannels(dir)) {
    throw CommandError(v1::Error::INVALID_ARGUMENT,
                       "no " + std::string(dir == SOAPY_SDR_TX ? "TX" : "RX") +
                           " channel " + std::to_string(channel));
  }
}

bool SoapyDevice::has_time(const std::string &what) const {
  return traits_.hardware_time && dev_->hasHardwareTime(what);
}

v1::Capabilities SoapyDevice::capabilities() {
  v1::Capabilities c;
  const bool hw_time = has_time("");
  c.set_hardware_time(hw_time);
  c.set_timed_streams(hw_time);
  c.set_timed_commands(hw_time && traits_.timed_commands);
  c.set_chained_bursts(traits_.chained_bursts);
  c.set_device_barrier(hw_time && traits_.device_barrier);
  c.set_pps(false);
  c.set_property_tree(false);
  c.set_registers(!dev_->listRegisterInterfaces().empty());
  c.set_gpio(!dev_->listGPIOBanks().empty());
  c.set_sensors(!dev_->listSensors().empty());
  return c;
}

v1::ChannelState SoapyDevice::state(int dir, uint32_t ch) const {
  v1::ChannelState s;
  s.set_channel(ch);
  s.set_direction(proto_dir(dir));
  s.set_freq(dev_->getFrequency(dir, ch));
  s.set_rate(dev_->getSampleRate(dir, ch));
  s.set_bandwidth(or_default([&] { return dev_->getBandwidth(dir, ch); }, 0.0));
  s.set_gain(dev_->getGain(dir, ch));
  for (const auto &g : dev_->listGains(dir, ch)) {
    (*s.mutable_gains())[g] = dev_->getGain(dir, ch, g);
  }
  s.set_antenna(
      or_default([&] { return dev_->getAntenna(dir, ch); }, std::string()));
  s.set_agc(dev_->hasGainMode(dir, ch) && dev_->getGainMode(dir, ch));
  return s;
}

v1::RadioInfoReply SoapyDevice::info() {
  v1::RadioInfoReply r;
  r.set_driver(driver_);
  r.set_hardware_key(dev_->getHardwareKey());
  auto &hw = *r.mutable_hardware_info();
  for (const auto &[k, v] : dev_->getHardwareInfo()) {
    hw[k] = v;
  }
  if (usb_) {
    for (const auto &[k, v] : {std::pair{"manufacturer", usb_->manufacturer},
                               std::pair{"product", usb_->product},
                               std::pair{"serial", usb_->serial}}) {
      if (!v.empty()) {
        hw.insert({k, v});
      }
    }
  }
  if (model_) {
    hw["model"] = model_->name;
  }
  *r.mutable_capabilities() = capabilities();
  for (const int dir : {SOAPY_SDR_RX, SOAPY_SDR_TX}) {
    for (size_t ch = 0; ch < dev_->getNumChannels(dir); ++ch) {
      auto *c = r.add_channels();
      c->set_channel(static_cast<uint32_t>(ch));
      c->set_direction(proto_dir(dir));
      if (model_ && dir == SOAPY_SDR_RX) {
        auto *f = c->add_freq_ranges();
        f->set_min(model_->min_freq);
        f->set_max(model_->max_freq);
      } else {
        for (const auto &range : dev_->getFrequencyRange(dir, ch)) {
          *c->add_freq_ranges() = to_range(range);
        }
      }
      for (const auto &range : dev_->getSampleRateRange(dir, ch)) {
        *c->add_rate_ranges() = to_range(range);
      }
      for (const auto &range : dev_->getBandwidthRange(dir, ch)) {
        *c->add_bandwidth_ranges() = to_range(range);
      }
      *c->mutable_gain_range() = to_range(dev_->getGainRange(dir, ch));
      for (const auto &g : dev_->listGains(dir, ch)) {
        (*c->mutable_gain_elements())[g] =
            to_range(dev_->getGainRange(dir, ch, g));
      }
      for (const auto &a : dev_->listAntennas(dir, ch)) {
        c->add_antennas(a);
      }
      for (const auto &f : dev_->getStreamFormats(dir, ch)) {
        if (const auto pf = from_soapy_format(f);
            pf != v1::FORMAT_UNSPECIFIED) {
          c->add_formats(pf);
        }
      }
      double full_scale = 0;
      c->set_native_format(
          from_soapy_format(dev_->getNativeStreamFormat(dir, ch, full_scale)));
      c->set_native_full_scale(full_scale);
      c->set_has_agc(dev_->hasGainMode(dir, ch));
      *r.add_state() = state(dir, static_cast<uint32_t>(ch));
    }
  }
  r.set_master_clock_rate(
      or_default([&] { return dev_->getMasterClockRate(); }, 0.0));
  for (const auto &s : dev_->listClockSources()) {
    r.add_clock_sources(s);
  }
  for (const auto &s : dev_->listTimeSources()) {
    r.add_time_sources(s);
  }
  for (const auto &s : dev_->listSensors()) {
    r.add_sensors(s);
  }
  for (const auto &s : dev_->listGPIOBanks()) {
    r.add_gpio_banks(s);
  }
  for (const auto &s : dev_->listRegisterInterfaces()) {
    r.add_register_interfaces(s);
  }
  return r;
}

void SoapyDevice::apply_channel(const v1::ChannelConfig &c, const At &at) {
  const int dir = soapy_dir(c.direction());
  const auto ch = c.channel();
  check_channel(dir, ch);
  if (c.has_rate()) {
    dev_->setSampleRate(dir, ch, c.rate());
  }
  if (c.has_bandwidth()) {
    dev_->setBandwidth(dir, ch, c.bandwidth());
  }
  if (c.has_antenna()) {
    dev_->setAntenna(dir, ch, c.antenna());
  }
  if (c.has_agc()) {
    dev_->setGainMode(dir, ch, c.agc());
  }
  if (c.has_gain()) {
    dev_->setGain(dir, ch, c.gain());
  }
  for (const auto &[name, value] : c.gains()) {
    dev_->setGain(dir, ch, name, value);
  }
  if (c.has_freq_correction_ppm()) {
    dev_->setFrequencyCorrection(dir, ch, c.freq_correction_ppm());
  }
  if (c.has_dc_offset_auto()) {
    dev_->setDCOffsetMode(dir, ch, c.dc_offset_auto());
  }
  if (c.has_iq_balance_auto()) {
    dev_->setIQBalanceMode(dir, ch, c.iq_balance_auto());
  }
  for (const auto &[k, v] : c.settings()) {
    dev_->writeSetting(dir, ch, k, v);
  }
  if (c.has_freq()) {
    dev_->setFrequency(dir, ch, c.freq());
  }
  if (dir == SOAPY_SDR_RX) {
    if (c.has_rate()) {
      rx_.set_rate(ch, dev_->getSampleRate(dir, ch), at_ns(at));
    }
    if (c.has_freq()) {
      rx_.set_freq(ch, dev_->getFrequency(dir, ch), at_ns(at));
    }
  }
}

std::vector<uint32_t> SoapyDevice::default_rx_channels() const {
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

v1::ConfigureReply SoapyDevice::configure(const v1::RadioConfigure &cfg,
                                          const At &at) {
  v1::ConfigureReply reply;
  if (cfg.format() != v1::FORMAT_UNSPECIFIED &&
      dev_->getNumChannels(SOAPY_SDR_RX) > 0 &&
      !contains(dev_->getStreamFormats(SOAPY_SDR_RX, 0),
                soapy_format(cfg.format()))) {
    throw CommandError(v1::Error::INVALID_ARGUMENT,
                       driver_ + " does not stream " +
                           v1::SampleFormat_Name(cfg.format()));
  }
  {
    CommandTime ct(dev_, at);
    if (cfg.has_clock_source()) {
      dev_->setClockSource(cfg.clock_source());
    }
    if (cfg.has_time_source()) {
      dev_->setTimeSource(cfg.time_source());
    }
    for (const auto &[k, v] : cfg.settings()) {
      dev_->writeSetting(k, v);
    }
    for (const auto &c : cfg.channels()) {
      apply_channel(c, at);
    }
  }
  const bool reformat =
      cfg.format() != v1::FORMAT_UNSPECIFIED && cfg.format() != format_;
  if (reformat) {
    format_ = cfg.format();
  }
  if (reformat && tx_stream_) {
    open_tx(tx_channels_);
  }
  if (dev_->getNumChannels(SOAPY_SDR_RX) > 0 && (!rx_stream_ || reformat)) {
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
      *reply.add_state() = state(SOAPY_SDR_RX, ch);
    }
  }
  for (const auto &c : cfg.channels()) {
    *reply.add_state() = state(soapy_dir(c.direction()), c.channel());
  }
  reply.set_master_clock_rate(
      or_default([&] { return dev_->getMasterClockRate(); }, 0.0));
  return reply;
}

v1::TuneReply SoapyDevice::tune(const v1::Tune &t, const At &at) {
  const int dir = soapy_dir(t.direction());
  std::vector<uint32_t> chans(t.channels().begin(), t.channels().end());
  if (chans.empty()) {
    chans = dir == SOAPY_SDR_RX ? rx_channels_ : tx_channels_;
  }
  if (chans.empty()) {
    chans.push_back(0);
  }
  for (const auto ch : chans) {
    check_channel(dir, ch);
  }
  SoapySDR::Kwargs args(t.args().begin(), t.args().end());
  if (t.has_lo_offset()) {
    std::ostringstream os;
    os.precision(17);
    os << t.lo_offset();
    args["OFFSET"] = os.str();
  }
  {
    CommandTime ct(dev_, at);
    for (const auto ch : chans) {
      dev_->setFrequency(dir, ch, t.freq(), args);
    }
  }
  v1::TuneReply reply;
  for (const auto ch : chans) {
    const auto parts = dev_->listFrequencies(dir, ch);
    auto *r = reply.add_results();
    r->set_channel(ch);
    r->set_requested(t.freq());
    r->set_centre(dev_->getFrequency(dir, ch));
    r->set_actual_rf(contains(parts, "RF") ? dev_->getFrequency(dir, ch, "RF")
                                           : r->centre());
    r->set_actual_dsp(contains(parts, "BB") ? dev_->getFrequency(dir, ch, "BB")
                                            : 0.0);
    if (dir == SOAPY_SDR_RX) {
      rx_.set_freq(ch, r->centre(), at_ns(at));
    }
  }
  return reply;
}

void SoapyDevice::stream_command(const v1::StreamCommand &cmd, const At &at) {
  if (cmd.direction() == v1::TX) {
    throw CommandError(v1::Error::UNSUPPORTED,
                       "TX stream commands are not implemented yet");
  }
  const auto t = at_ns(at);
  const int timed = t ? SOAPY_SDR_HAS_TIME : 0;
  const long long when = t ? *t : 0;
  const auto mode = cmd.mode();
  const bool burst = mode == v1::StreamCommand::NUM_SAMPS_AND_DONE ||
                     mode == v1::StreamCommand::NUM_SAMPS_AND_MORE;
  if (mode == v1::StreamCommand::MODE_UNSPECIFIED) {
    throw CommandError(v1::Error::INVALID_ARGUMENT, "stream command mode");
  }
  if (burst && cmd.num_samples() == 0) {
    throw CommandError(v1::Error::INVALID_ARGUMENT,
                       "a burst needs num_samples");
  }
  if (!rx_stream_) {
    throw CommandError(v1::Error::FAILED_PRECONDITION,
                       "the radio has no receive streamer");
  }
  if (mode == v1::StreamCommand::STOP || mode == v1::StreamCommand::FINISH) {
    const int flags =
        timed | (mode == v1::StreamCommand::FINISH ? SOAPY_SDR_END_BURST : 0);
    check_soapy(dev_->deactivateStream(rx_stream_, flags, when),
                "deactivateStream");
    if (mode == v1::StreamCommand::STOP) {
      rx_continuous_ = false;
      rx_.on_command(mode);
    }
    return;
  }
  rx_.on_command(mode);
  int flags = timed;
  size_t n = 0;
  if (burst) {
    n = static_cast<size_t>(cmd.num_samples());
    if (mode == v1::StreamCommand::NUM_SAMPS_AND_DONE) {
      flags |= SOAPY_SDR_END_BURST;
    }
  }
  check_soapy(dev_->activateStream(rx_stream_, flags, when, n),
              "activateStream");
  rx_continuous_ = mode == v1::StreamCommand::START_CONTINUOUS;
}

std::vector<std::string>
SoapyDevice::open_rx(const std::vector<uint32_t> &channels) {
  for (const auto ch : channels) {
    check_channel(SOAPY_SDR_RX, ch);
  }
  std::vector<std::string> side;
  rx_.pause();
  const bool restart = rx_stream_ && rx_continuous_;
  if (rx_stream_) {
    dev_->deactivateStream(rx_stream_);
    dev_->closeStream(rx_stream_);
    rx_stream_ = nullptr;
    side.push_back("rx_streamer_closed");
  }
  rx_continuous_ = false;
  const std::vector<size_t> chans(channels.begin(), channels.end());
  rx_stream_ = dev_->setupStream(SOAPY_SDR_RX, soapy_format(format_), chans);
  rx_channels_ = channels;
  rx_mtu_ = dev_->getStreamMTU(rx_stream_);
  RxStreamer st;
  st.channels = channels;
  st.format = format_;
  st.mtu = rx_mtu_;
  for (const auto ch : channels) {
    st.rate.push_back(dev_->getSampleRate(SOAPY_SDR_RX, ch));
    st.freq.push_back(dev_->getFrequency(SOAPY_SDR_RX, ch));
  }
  rx_.open(this, std::move(st));
  if (restart) {
    rx_.on_command(v1::StreamCommand::START_CONTINUOUS);
    check_soapy(dev_->activateStream(rx_stream_, 0, 0, 0), "activateStream");
    rx_continuous_ = true;
    side.push_back("rx_restarted");
  }
  return side;
}

void SoapyDevice::close_tx() {
  if (tx_stream_) {
    dev_->deactivateStream(tx_stream_);
    dev_->closeStream(tx_stream_);
    tx_stream_ = nullptr;
  }
}

std::vector<std::string>
SoapyDevice::open_tx(const std::vector<uint32_t> &channels) {
  for (const auto ch : channels) {
    check_channel(SOAPY_SDR_TX, ch);
  }
  std::vector<std::string> side;
  tx_.pause();
  if (tx_stream_) {
    close_tx();
    side.push_back("tx_streamer_closed");
  }
  const std::vector<size_t> chans(channels.begin(), channels.end());
  tx_stream_ = dev_->setupStream(SOAPY_SDR_TX, soapy_format(format_), chans);
  tx_channels_ = channels;
  tx_mtu_ = dev_->getStreamMTU(tx_stream_);
  check_soapy(dev_->activateStream(tx_stream_), "activateStream");
  TxStreamer st;
  st.channels = channels;
  st.format = format_;
  st.mtu = tx_mtu_;
  tx_.open(this, std::move(st));
  return side;
}

v1::SetChannelsReply SoapyDevice::set_channels(const v1::SetChannels &cmd) {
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
    reply.set_max_packet_samples(static_cast<uint32_t>(tx_mtu_));
  } else {
    for (auto &s : open_rx(chans)) {
      reply.add_side_effects(std::move(s));
    }
    reply.set_max_packet_samples(static_cast<uint32_t>(rx_mtu_));
  }
  *reply.mutable_channels() = cmd.channels();
  return reply;
}

v1::TimeReply SoapyDevice::get_time(const std::string &what) {
  if (!has_time(what)) {
    throw CommandError(v1::Error::UNSUPPORTED,
                       driver_ + " has no hardware time '" + what + "'");
  }
  v1::TimeReply r;
  r.set_host_before_ns(host_now_ns());
  r.set_device_time_ns(dev_->getHardwareTime(what));
  r.set_host_after_ns(host_now_ns());
  return r;
}

void SoapyDevice::set_time(const v1::SetTime &cmd) {
  const std::string what = cmd.at_next_pps() ? "PPS" : cmd.what();
  if (!has_time(what)) {
    throw CommandError(v1::Error::UNSUPPORTED,
                       driver_ + " has no hardware time '" + what + "'");
  }
  dev_->setHardwareTime(cmd.time_ns(), what);
}

v1::TimeReply SoapyDevice::readback_time() { return get_time(""); }

v1::DriverAccessReply SoapyDevice::driver_access(const v1::DriverAccess &cmd,
                                                 const At &at) {
  switch (cmd.kind()) {
  case v1::DriverAccess::SETTING:
    return setting(cmd, at);
  case v1::DriverAccess::REGISTER:
    return reg(cmd, at);
  case v1::DriverAccess::GPIO:
    return gpio(cmd, at);
  case v1::DriverAccess::SENSOR:
    return sensor(cmd);
  case v1::DriverAccess::PROPERTY:
    throw CommandError(v1::Error::UNSUPPORTED,
                       "the Soapy backend has no property tree");
  default:
    throw CommandError(v1::Error::INVALID_ARGUMENT, "driver access kind");
  }
}

v1::DriverAccessReply SoapyDevice::setting(const v1::DriverAccess &cmd,
                                           const At &at) {
  const int dir = soapy_dir(cmd.direction());
  const bool chan = cmd.has_channel();
  if (chan) {
    check_channel(dir, cmd.channel());
  }
  std::vector<std::string> names;
  for (const auto &info : chan ? dev_->getSettingInfo(dir, cmd.channel())
                               : dev_->getSettingInfo()) {
    names.push_back(info.key);
  }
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
  require_found(found, "setting '" + cmd.name() + "'");
  if (op == v1::DriverAccess::SET) {
    const auto value = value_string(cmd.value());
    CommandTime ct(dev_, at);
    if (chan) {
      dev_->writeSetting(dir, cmd.channel(), cmd.name(), value);
    } else {
      dev_->writeSetting(cmd.name(), value);
    }
  }
  r.mutable_value()->set_s(
      chan ? dev_->readSetting(dir, cmd.channel(), cmd.name())
           : dev_->readSetting(cmd.name()));
  return r;
}

v1::DriverAccessReply SoapyDevice::reg(const v1::DriverAccess &cmd,
                                       const At &at) {
  const auto ifaces = dev_->listRegisterInterfaces();
  v1::DriverAccessReply r;
  const auto op = access_op(cmd);
  if (op == v1::DriverAccess::LIST) {
    for (const auto &n : ifaces) {
      r.add_names(n);
    }
    return r;
  }
  const bool found = contains(ifaces, cmd.name());
  r.set_exists(found);
  if (op == v1::DriverAccess::EXISTS) {
    return r;
  }
  require_found(found, "register interface '" + cmd.name() + "'");
  const auto addr = static_cast<unsigned>(cmd.address());
  if (op == v1::DriverAccess::SET) {
    auto value = static_cast<unsigned>(value_uint(cmd.value()));
    if (cmd.mask() != 0) {
      const auto mask = static_cast<unsigned>(cmd.mask());
      value = (dev_->readRegister(cmd.name(), addr) & ~mask) | (value & mask);
    }
    CommandTime ct(dev_, at);
    dev_->writeRegister(cmd.name(), addr, value);
  }
  r.mutable_value()->set_u(dev_->readRegister(cmd.name(), addr));
  return r;
}

v1::DriverAccessReply SoapyDevice::gpio(const v1::DriverAccess &cmd,
                                        const At &at) {
  const auto banks = dev_->listGPIOBanks();
  v1::DriverAccessReply r;
  const auto op = access_op(cmd);
  if (op == v1::DriverAccess::LIST) {
    for (const auto &n : banks) {
      r.add_names(n);
    }
    return r;
  }
  const bool found = contains(banks, cmd.name());
  r.set_exists(found);
  if (op == v1::DriverAccess::EXISTS) {
    return r;
  }
  require_found(found, "GPIO bank '" + cmd.name() + "'");
  if (op == v1::DriverAccess::SET) {
    const auto value = static_cast<unsigned>(value_uint(cmd.value()));
    CommandTime ct(dev_, at);
    if (cmd.mask() != 0) {
      dev_->writeGPIO(cmd.name(), value, static_cast<unsigned>(cmd.mask()));
    } else {
      dev_->writeGPIO(cmd.name(), value);
    }
  }
  r.mutable_value()->set_u(dev_->readGPIO(cmd.name()));
  return r;
}

v1::DriverAccessReply SoapyDevice::sensor(const v1::DriverAccess &cmd) {
  const int dir = soapy_dir(cmd.direction());
  const bool chan = cmd.has_channel();
  if (chan) {
    check_channel(dir, cmd.channel());
  }
  const auto names =
      chan ? dev_->listSensors(dir, cmd.channel()) : dev_->listSensors();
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
  r.mutable_value()->set_s(
      chan ? dev_->readSensor(dir, cmd.channel(), cmd.name())
           : dev_->readSensor(cmd.name()));
  return r;
}

void SoapyDevice::mark_streams(uint64_t marker_id) { rx_.mark(marker_id); }

void SoapyDevice::emit_tags(const std::vector<v1::Tag> &tags, const At &at) {
  rx_.add_tags(tags,
               at && !at->next_pps ? std::optional(at->ns) : std::nullopt);
}

RxRead SoapyDevice::read(void *const *buffs, size_t max, int64_t timeout_us) {
  int flags = 0;
  long long t = 0;
  const int ret = dev_->readStream(rx_stream_, buffs, max, flags, t,
                                   static_cast<long>(timeout_us));
  RxRead r;
  r.has_time = traits_.hardware_time && (flags & SOAPY_SDR_HAS_TIME) != 0;
  r.time_ns = t;
  if (ret >= 0) {
    r.n = static_cast<size_t>(ret);
    r.end_burst = (flags & SOAPY_SDR_END_BURST) != 0;
    return r;
  }
  switch (ret) {
  case SOAPY_SDR_TIMEOUT:
    r.error = RxRead::Error::TIMEOUT;
    break;
  case SOAPY_SDR_OVERFLOW:
    r.error = RxRead::Error::OVERFLOW;
    break;
  case SOAPY_SDR_TIME_ERROR:
    r.error = RxRead::Error::LATE;
    break;
  case SOAPY_SDR_STREAM_ERROR:
    r.error = RxRead::Error::BROKEN_CHAIN;
    break;
  default:
    r.error = RxRead::Error::OTHER;
    r.message = SoapySDR::errToStr(ret);
  }
  return r;
}

TxWrite SoapyDevice::write(const void *const *buffs, size_t n,
                           const TxMeta &meta, int64_t timeout_us) {
  int flags = meta.eob ? SOAPY_SDR_END_BURST : 0;
  long long t = 0;
  if (meta.time_ns) {
    flags |= SOAPY_SDR_HAS_TIME;
    t = *meta.time_ns;
  }
  const int ret = dev_->writeStream(tx_stream_, buffs, n, flags, t,
                                    static_cast<long>(timeout_us));
  TxWrite w;
  if (ret >= 0) {
    w.n = static_cast<size_t>(ret);
    return w;
  }
  switch (ret) {
  case SOAPY_SDR_TIMEOUT:
    w.error = TxWrite::Error::TIMEOUT;
    break;
  case SOAPY_SDR_TIME_ERROR:
    w.error = TxWrite::Error::LATE;
    break;
  case SOAPY_SDR_UNDERFLOW:
    w.error = TxWrite::Error::UNDERFLOW;
    break;
  default:
    w.error = TxWrite::Error::OTHER;
    w.message = SoapySDR::errToStr(ret);
  }
  return w;
}

TxStatus SoapyDevice::status(int64_t timeout_us) {
  size_t mask = 0;
  int flags = 0;
  long long t = 0;
  const int ret = dev_->readStreamStatus(tx_stream_, mask, flags, t,
                                         static_cast<long>(timeout_us));
  TxStatus s;
  s.has_time = (flags & SOAPY_SDR_HAS_TIME) != 0;
  s.time_ns = t;
  switch (ret) {
  case 0:
    s.kind = (flags & SOAPY_SDR_END_BURST) != 0 ? TxStatus::Kind::ACK
                                                : TxStatus::Kind::NONE;
    break;
  case SOAPY_SDR_TIMEOUT:
    s.kind = TxStatus::Kind::NONE;
    break;
  case SOAPY_SDR_NOT_SUPPORTED:
    s.kind = TxStatus::Kind::UNSUPPORTED;
    break;
  case SOAPY_SDR_UNDERFLOW:
    s.kind = TxStatus::Kind::UNDERFLOW;
    break;
  case SOAPY_SDR_TIME_ERROR:
    s.kind = TxStatus::Kind::LATE;
    break;
  case SOAPY_SDR_CORRUPTION:
    s.kind = TxStatus::Kind::SEQUENCE;
    break;
  default:
    s.kind = TxStatus::Kind::OTHER;
    s.message = SoapySDR::errToStr(ret);
  }
  return s;
}

std::unique_ptr<Device> open_soapy(const v1::RadioOpen &open) {
  return std::make_unique<SoapyDevice>(open);
}

} // namespace sdrstreamd
