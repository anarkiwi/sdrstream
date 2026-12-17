#include "sim_device.hpp"

#include <SoapySDR/Formats.hpp>
#include <SoapySDR/Registry.hpp>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <limits>
#include <random>
#include <stdexcept>

namespace sdrstream::sim {

namespace {

constexpr long long kNsPerSecond = 1000000000LL;
// Latency between an untimed write and its first sample leaving the radio.
constexpr long long kTxStartLeadNs = 10000000LL;
constexpr double kMinFreq = 10e6;
constexpr double kMaxFreq = 6e9;
constexpr double kMinRate = 10e3;
constexpr double kMaxRate = 61.44e6;
constexpr double kRateStep = 1e3;
constexpr double kMinBandwidth = 200e3;
constexpr double kMaxBandwidth = 56e6;
constexpr double kLnaMax = 30.0;
constexpr double kVgaMax = 40.0;
constexpr double kGainStep = 0.5;
constexpr const char *kRegisterInterface = "sim";
constexpr const char *kGpioBank = "MAIN";

double quantise(double v, double step) { return std::round(v / step) * step; }

bool parseBool(const std::string &v) {
  if (v == "true" || v == "1") {
    return true;
  }
  if (v == "false" || v == "0") {
    return false;
  }
  throw std::invalid_argument("sdrstream_sim: not a bool: " + v);
}

std::string boolString(bool v) { return v ? "true" : "false"; }

SoapySDR::Range parseRange(const std::string &v) {
  const auto colon = v.find(':');
  if (colon == std::string::npos) {
    throw std::invalid_argument("sdrstream_sim: not a MIN:MAX range: " + v);
  }
  const double lo = std::stod(v.substr(0, colon));
  const double hi = std::stod(v.substr(colon + 1));
  if (lo > hi) {
    throw std::invalid_argument("sdrstream_sim: empty range: " + v);
  }
  return {lo, hi, 1.0};
}

SoapySDR::ArgInfo argInfo(const std::string &key, const std::string &value,
                          SoapySDR::ArgInfo::Type type,
                          const std::string &description) {
  SoapySDR::ArgInfo info;
  info.key = key;
  info.value = value;
  info.name = key;
  info.type = type;
  info.description = description;
  return info;
}

void requireBank(const std::string &bank) {
  if (bank != kGpioBank) {
    throw std::invalid_argument("sdrstream_sim: no GPIO bank " + bank);
  }
}

void requireInterface(const std::string &name) {
  if (name != kRegisterInterface) {
    throw std::invalid_argument("sdrstream_sim: no register interface " + name);
  }
}

} // namespace

bool simPresent(const SoapySDR::Kwargs &args) {
  const auto it = args.find("presence");
  return it == args.end() || it->second.empty() ||
         std::filesystem::exists(it->second);
}

bool SimDevice::absent() const {
  return !presence_.empty() && !std::filesystem::exists(presence_);
}

SimDevice::SimDevice(const SoapySDR::Kwargs &args) {
  auto get = [&](const char *key, const std::string &fallback) {
    const auto it = args.find(key);
    return it == args.end() ? fallback : it->second;
  };
  if (!simPresent(args)) {
    throw std::runtime_error("sdrstream_sim: no device at " +
                             get("presence", ""));
  }
  serial_ = get("serial", "sim0");
  driverKey_ = get("driver_key", kDriverKey);
  hardwareKey_ = get("hardware_key", "sim");
  manufacturer_ = get("manufacturer", "");
  product_ = get("product", "");
  const auto range = [&](const char *key, const SoapySDR::Range &fallback) {
    const auto it = args.find(key);
    return it == args.end() ? fallback : parseRange(it->second);
  };
  freqRange_ = range("freq_range", SoapySDR::Range(kMinFreq, kMaxFreq, 1.0));
  tuneRange_ = range("tune_range", freqRange_);
  presence_ = get("presence", "");
  const auto vanish = get("vanish", "error");
  if (vanish != "error" && vanish != "timeout") {
    throw std::invalid_argument("sdrstream_sim: vanish is error or timeout");
  }
  vanish_timeout_ = vanish == "timeout";
  rx_.resize(std::stoul(get("rx_channels", "2")));
  tx_.resize(std::stoul(get("tx_channels", "2")));
  for (auto &c : rx_) {
    c.antenna = "RX1";
    recordFrequency(c);
  }
  for (auto &c : tx_) {
    c.antenna = "TX1";
    recordFrequency(c);
  }
  for (const auto &info : getSettingInfo()) {
    const auto it = args.find(info.key);
    if (it != args.end()) {
      writeSetting(info.key, it->second);
    }
  }
}

SimDevice::~SimDevice() = default;

std::string SimDevice::getDriverKey() const { return driverKey_; }

std::string SimDevice::getHardwareKey() const { return hardwareKey_; }

SoapySDR::Kwargs SimDevice::getHardwareInfo() const {
  SoapySDR::Kwargs info{{"serial", serial_}};
  if (!manufacturer_.empty()) {
    info["manufacturer"] = manufacturer_;
  }
  if (!product_.empty()) {
    info["product"] = product_;
  }
  return info;
}

size_t SimDevice::getNumChannels(const int direction) const {
  return direction == SOAPY_SDR_RX ? rx_.size() : tx_.size();
}

SoapySDR::Kwargs SimDevice::getChannelInfo(const int direction,
                                           const size_t channel) const {
  chan(direction, channel);
  return {{"name", (direction == SOAPY_SDR_RX ? "RX" : "TX") +
                       std::to_string(channel)}};
}

bool SimDevice::getFullDuplex(const int, const size_t) const { return true; }

SimDevice::Channel &SimDevice::chan(int direction, size_t channel) {
  auto &v = direction == SOAPY_SDR_RX ? rx_ : tx_;
  if (channel >= v.size()) {
    throw std::out_of_range("sdrstream_sim: no channel " +
                            std::to_string(channel));
  }
  return v[channel];
}

const SimDevice::Channel &SimDevice::chan(int direction, size_t channel) const {
  return const_cast<SimDevice *>(this)->chan(direction, channel);
}

SimDevice::Stream &SimDevice::stream(SoapySDR::Stream *handle) const {
  const auto it = streams_.find(handle);
  if (it == streams_.end()) {
    throw std::invalid_argument("sdrstream_sim: unknown stream");
  }
  return *it->second;
}

// Device time.

long long SimDevice::hostNs(Clock::time_point tp) const {
  return std::chrono::duration_cast<std::chrono::nanoseconds>(tp - ref_)
      .count();
}

long long SimDevice::devAt(Clock::time_point tp) const {
  const long long raw = offsetNs_ + hostNs(tp);
  if (pps_ && raw >= pps_->first) {
    return pps_->second + (raw - pps_->first);
  }
  return raw;
}

long long SimDevice::devNow() const {
  const auto tp = Clock::now();
  const long long now = devAt(tp);
  if (pps_ && offsetNs_ + hostNs(tp) >= pps_->first) {
    offsetNs_ += pps_->second - pps_->first;
    pps_.reset();
  }
  return now;
}

SimDevice::Clock::time_point SimDevice::hostOf(long long devNs) const {
  return ref_ + std::chrono::nanoseconds(devNs - offsetNs_);
}

bool SimDevice::hasHardwareTime(const std::string &what) const {
  return what.empty() || what == "CMD" || what == "PPS";
}

long long SimDevice::getHardwareTime(const std::string &what) const {
  std::unique_lock lock(mu_);
  // Readback shares the control path with stream commands, so it completes
  // only after every earlier command has reached the device.
  while (Clock::now() < lastArrival_) {
    cv_.wait_until(lock, lastArrival_);
  }
  if (what == "CMD") {
    return cmdTime_;
  }
  return devNow();
}

void SimDevice::setHardwareTime(const long long timeNs,
                                const std::string &what) {
  std::lock_guard lock(mu_);
  if (what == "CMD") {
    cmdTime_ = timeNs;
    return;
  }
  if (what == "PPS") {
    const long long now = devNow();
    const long long boundary =
        (now >= 0 ? now / kNsPerSecond + 1 : now / kNsPerSecond) * kNsPerSecond;
    pps_ = std::make_pair(boundary, timeNs);
    return;
  }
  if (!what.empty()) {
    throw std::invalid_argument("sdrstream_sim: unknown time " + what);
  }
  pps_.reset();
  offsetNs_ = timeNs - hostNs(Clock::now());
  for (auto &[handle, s] : streams_) {
    if (s->direction == SOAPY_SDR_RX && s->active) {
      s->nextN = sampleIndexAt(timeNs, s->rate);
    }
  }
  cv_.notify_all();
}

void SimDevice::setCommandTime(const long long timeNs, const std::string &) {
  std::lock_guard lock(mu_);
  cmdTime_ = timeNs;
}

// Front end.

std::vector<std::string> SimDevice::listAntennas(const int direction,
                                                 const size_t channel) const {
  chan(direction, channel);
  if (direction == SOAPY_SDR_RX) {
    return {"RX1", "RX2"};
  }
  return {"TX1"};
}

void SimDevice::setAntenna(const int direction, const size_t channel,
                           const std::string &name) {
  const auto names = listAntennas(direction, channel);
  if (std::find(names.begin(), names.end(), name) == names.end()) {
    throw std::invalid_argument("sdrstream_sim: no antenna " + name);
  }
  std::lock_guard lock(mu_);
  chan(direction, channel).antenna = name;
}

std::string SimDevice::getAntenna(const int direction,
                                  const size_t channel) const {
  std::lock_guard lock(mu_);
  return chan(direction, channel).antenna;
}

bool SimDevice::hasFrequencyCorrection(const int, const size_t) const {
  return true;
}

void SimDevice::setFrequencyCorrection(const int direction,
                                       const size_t channel,
                                       const double value) {
  std::lock_guard lock(mu_);
  chan(direction, channel).ppm = value;
}

double SimDevice::getFrequencyCorrection(const int direction,
                                         const size_t channel) const {
  std::lock_guard lock(mu_);
  return chan(direction, channel).ppm;
}

std::vector<std::string> SimDevice::listGains(const int direction,
                                              const size_t channel) const {
  chan(direction, channel);
  return {"LNA", "VGA"};
}

bool SimDevice::hasGainMode(const int, const size_t) const { return true; }

void SimDevice::setGainMode(const int direction, const size_t channel,
                            const bool automatic) {
  std::lock_guard lock(mu_);
  chan(direction, channel).agc = automatic;
}

bool SimDevice::getGainMode(const int direction, const size_t channel) const {
  std::lock_guard lock(mu_);
  return chan(direction, channel).agc;
}

void SimDevice::setGain(const int direction, const size_t channel,
                        const double value) {
  std::lock_guard lock(mu_);
  auto &c = chan(direction, channel);
  const double g =
      quantise(std::clamp(value, 0.0, kLnaMax + kVgaMax), kGainStep);
  c.lna = std::min(g, kLnaMax);
  c.vga = g - c.lna;
}

void SimDevice::setGain(const int direction, const size_t channel,
                        const std::string &name, const double value) {
  const auto range = getGainRange(direction, channel, name);
  std::lock_guard lock(mu_);
  auto &c = chan(direction, channel);
  const double g =
      quantise(std::clamp(value, range.minimum(), range.maximum()), kGainStep);
  (name == "LNA" ? c.lna : c.vga) = g;
}

double SimDevice::getGain(const int direction, const size_t channel) const {
  std::lock_guard lock(mu_);
  const auto &c = chan(direction, channel);
  return c.lna + c.vga;
}

double SimDevice::getGain(const int direction, const size_t channel,
                          const std::string &name) const {
  getGainRange(direction, channel, name);
  std::lock_guard lock(mu_);
  const auto &c = chan(direction, channel);
  return name == "LNA" ? c.lna : c.vga;
}

SoapySDR::Range SimDevice::getGainRange(const int direction,
                                        const size_t channel) const {
  chan(direction, channel);
  return {0.0, kLnaMax + kVgaMax, kGainStep};
}

SoapySDR::Range SimDevice::getGainRange(const int direction,
                                        const size_t channel,
                                        const std::string &name) const {
  chan(direction, channel);
  if (name == "LNA") {
    return {0.0, kLnaMax, kGainStep};
  }
  if (name == "VGA") {
    return {0.0, kVgaMax, kGainStep};
  }
  throw std::invalid_argument("sdrstream_sim: no gain element " + name);
}

void SimDevice::recordFrequency(Channel &c) {
  const long long at = cmdTime_ != 0 ? cmdTime_
                       : c.freqTimeline.empty()
                           ? std::numeric_limits<long long>::min()
                           : devNow();
  const double freq = c.rf + c.bb;
  auto it = std::upper_bound(
      c.freqTimeline.begin(), c.freqTimeline.end(), at,
      [](long long t, const auto &entry) { return t < entry.first; });
  c.freqTimeline.insert(it, {at, freq});
  // Keep one entry at or before the current time.
  const long long now = devNow();
  while (c.freqTimeline.size() > 1 && c.freqTimeline[1].first <= now) {
    c.freqTimeline.erase(c.freqTimeline.begin());
  }
}

void SimDevice::setFrequency(const int direction, const size_t channel,
                             const double frequency,
                             const SoapySDR::Kwargs &args) {
  double offset = 0.0;
  const auto it = args.find("OFFSET");
  if (it != args.end()) {
    offset = std::stod(it->second);
  }
  std::lock_guard lock(mu_);
  auto &c = chan(direction, channel);
  const double target = std::round(frequency);
  c.rf = std::round(
      std::clamp(target + offset, tuneRange_.minimum(), tuneRange_.maximum()));
  c.bb = std::clamp(target - c.rf, -c.rate / 2, c.rate / 2);
  recordFrequency(c);
}

void SimDevice::setFrequency(const int direction, const size_t channel,
                             const std::string &name, const double frequency,
                             const SoapySDR::Kwargs &) {
  std::lock_guard lock(mu_);
  auto &c = chan(direction, channel);
  if (name == "RF") {
    c.rf = std::round(
        std::clamp(frequency, tuneRange_.minimum(), tuneRange_.maximum()));
  } else if (name == "BB") {
    c.bb = std::clamp(frequency, -c.rate / 2, c.rate / 2);
  } else {
    throw std::invalid_argument("sdrstream_sim: no frequency element " + name);
  }
  recordFrequency(c);
}

double SimDevice::getFrequency(const int direction,
                               const size_t channel) const {
  std::lock_guard lock(mu_);
  const auto &c = chan(direction, channel);
  return c.rf + c.bb;
}

double SimDevice::getFrequency(const int direction, const size_t channel,
                               const std::string &name) const {
  std::lock_guard lock(mu_);
  const auto &c = chan(direction, channel);
  if (name == "RF") {
    return c.rf;
  }
  if (name == "BB") {
    return c.bb;
  }
  throw std::invalid_argument("sdrstream_sim: no frequency element " + name);
}

std::vector<std::string>
SimDevice::listFrequencies(const int direction, const size_t channel) const {
  chan(direction, channel);
  return {"RF", "BB"};
}

SoapySDR::RangeList SimDevice::getFrequencyRange(const int direction,
                                                 const size_t channel) const {
  chan(direction, channel);
  return {freqRange_};
}

SoapySDR::RangeList
SimDevice::getFrequencyRange(const int direction, const size_t channel,
                             const std::string &name) const {
  if (name == "RF") {
    return getFrequencyRange(direction, channel);
  }
  if (name == "BB") {
    const double rate = getSampleRate(direction, channel);
    return {SoapySDR::Range(-rate / 2, rate / 2)};
  }
  throw std::invalid_argument("sdrstream_sim: no frequency element " + name);
}

void SimDevice::setSampleRate(const int direction, const size_t channel,
                              const double rate) {
  std::lock_guard lock(mu_);
  chan(direction, channel).rate =
      quantise(std::clamp(rate, kMinRate, kMaxRate), kRateStep);
}

double SimDevice::getSampleRate(const int direction,
                                const size_t channel) const {
  std::lock_guard lock(mu_);
  return chan(direction, channel).rate;
}

std::vector<double> SimDevice::listSampleRates(const int direction,
                                               const size_t channel) const {
  chan(direction, channel);
  return {250e3, 1e6, 2.4e6, 10e6, 20e6};
}

SoapySDR::RangeList SimDevice::getSampleRateRange(const int direction,
                                                  const size_t channel) const {
  chan(direction, channel);
  return {SoapySDR::Range(kMinRate, kMaxRate, kRateStep)};
}

void SimDevice::setBandwidth(const int direction, const size_t channel,
                             const double bw) {
  std::lock_guard lock(mu_);
  chan(direction, channel).bandwidth =
      quantise(std::clamp(bw, kMinBandwidth, kMaxBandwidth), kRateStep);
}

double SimDevice::getBandwidth(const int direction,
                               const size_t channel) const {
  std::lock_guard lock(mu_);
  const auto &c = chan(direction, channel);
  return c.bandwidth > 0 ? c.bandwidth : c.rate;
}

SoapySDR::RangeList SimDevice::getBandwidthRange(const int direction,
                                                 const size_t channel) const {
  chan(direction, channel);
  return {SoapySDR::Range(kMinBandwidth, kMaxBandwidth, kRateStep)};
}

void SimDevice::setMasterClockRate(const double rate) {
  std::lock_guard lock(mu_);
  masterClock_ = rate;
}

double SimDevice::getMasterClockRate() const {
  std::lock_guard lock(mu_);
  return masterClock_;
}

std::vector<std::string> SimDevice::listClockSources() const {
  return {"internal", "external"};
}

void SimDevice::setClockSource(const std::string &source) {
  const auto names = listClockSources();
  if (std::find(names.begin(), names.end(), source) == names.end()) {
    throw std::invalid_argument("sdrstream_sim: no clock source " + source);
  }
  std::lock_guard lock(mu_);
  clockSource_ = source;
}

std::string SimDevice::getClockSource() const {
  std::lock_guard lock(mu_);
  return clockSource_;
}

std::vector<std::string> SimDevice::listTimeSources() const {
  return {"internal", "external"};
}

void SimDevice::setTimeSource(const std::string &source) {
  const auto names = listTimeSources();
  if (std::find(names.begin(), names.end(), source) == names.end()) {
    throw std::invalid_argument("sdrstream_sim: no time source " + source);
  }
  std::lock_guard lock(mu_);
  timeSource_ = source;
}

std::string SimDevice::getTimeSource() const {
  std::lock_guard lock(mu_);
  return timeSource_;
}

// Streams.

std::vector<std::string>
SimDevice::getStreamFormats(const int direction, const size_t channel) const {
  chan(direction, channel);
  return {SOAPY_SDR_CS16, SOAPY_SDR_CF32, SOAPY_SDR_CS8};
}

std::string SimDevice::getNativeStreamFormat(const int direction,
                                             const size_t channel,
                                             double &fullScale) const {
  chan(direction, channel);
  fullScale = 32767.0;
  return SOAPY_SDR_CS16;
}

SoapySDR::Stream *SimDevice::setupStream(const int direction,
                                         const std::string &format,
                                         const std::vector<size_t> &channels,
                                         const SoapySDR::Kwargs &) {
  auto s = std::make_unique<Stream>();
  s->direction = direction;
  s->format = parseFormat(format);
  s->channels = channels.empty() ? std::vector<size_t>{0} : channels;
  std::lock_guard lock(mu_);
  for (const auto ch : s->channels) {
    chan(direction, ch);
  }
  s->rate = chan(direction, s->channels[0]).rate;
  if (direction == SOAPY_SDR_RX && s->channels.size() > 1) {
    if (pairSkewRandom_) {
      std::mt19937_64 rng(static_cast<std::uint64_t>(skewSeed_) + setupCount_);
      pairSkew_ = static_cast<long long>(rng() >> 63);
    }
    s->skew = pairSkew_;
  }
  ++setupCount_;
  if (direction == SOAPY_SDR_TX && !txCapturePath_.empty()) {
    for (size_t p = 0; p < s->channels.size(); ++p) {
      const auto path =
          p == 0 ? txCapturePath_ : txCapturePath_ + "." + std::to_string(p);
      s->capture.push_back(std::make_unique<std::ofstream>(
          path, std::ios::binary | std::ios::app));
    }
  }
  auto *handle = reinterpret_cast<SoapySDR::Stream *>(s.get());
  streams_[handle] = std::move(s);
  return handle;
}

void SimDevice::closeStream(SoapySDR::Stream *handle) {
  std::lock_guard lock(mu_);
  const auto it = streams_.find(handle);
  if (it != streams_.end() && it->second->direction == SOAPY_SDR_TX &&
      !it->second->capture.empty()) {
    std::ofstream(txCapturePath_ + ".log", std::ios::trunc)
        << "tx_bursts=" << txBurstsText() << "\n"
        << "tx_freq_log=" << txFreqLogText() << "\n";
  }
  streams_.erase(handle);
  cv_.notify_all();
}

size_t SimDevice::getStreamMTU(SoapySDR::Stream *) const { return kMtu; }

int SimDevice::activateStream(SoapySDR::Stream *handle, const int flags,
                              const long long timeNs, const size_t numElems) {
  std::lock_guard lock(mu_);
  auto &s = stream(handle);
  s.rate = chan(s.direction, s.channels[0]).rate;
  if (s.direction == SOAPY_SDR_TX) {
    return 0;
  }
  RxCommand cmd;
  cmd.timed = (flags & SOAPY_SDR_HAS_TIME) != 0;
  cmd.timeNs = timeNs;
  cmd.numElems = numElems;
  cmd.continuous = numElems == 0;
  cmd.more = numElems > 0 && (flags & SOAPY_SDR_END_BURST) == 0;
  cmd.arrival = Clock::now() + std::chrono::microseconds(commandDelayUs_);
  lastArrival_ = std::max(lastArrival_, cmd.arrival);
  if (s.active && s.continuous) {
    s.active = false;
  }
  s.queue.push_back(cmd);
  cv_.notify_all();
  return 0;
}

int SimDevice::deactivateStream(SoapySDR::Stream *handle, const int flags,
                                const long long) {
  std::lock_guard lock(mu_);
  auto &s = stream(handle);
  if (s.direction == SOAPY_SDR_TX) {
    s.inBurst = false;
    s.dropping = false;
    return 0;
  }
  s.queue.clear();
  if ((flags & SOAPY_SDR_END_BURST) != 0 && s.active && !s.continuous) {
    s.more = false;
  } else {
    s.active = false;
  }
  cv_.notify_all();
  return 0;
}

void SimDevice::fail(Stream &s, int code, int flags, long long timeNs,
                     const std::string &what) {
  lastError_ = what;
  s.events.push_back({code, flags, timeNs});
  cv_.notify_all();
}

bool SimDevice::startNextRx(Stream &s, Clock::time_point now) {
  if (s.queue.empty() || s.queue.front().arrival > now) {
    return false;
  }
  const auto cmd = s.queue.front();
  s.queue.pop_front();
  const long long arrivedAt = devAt(cmd.arrival);
  if (cmd.timed && cmd.timeNs < arrivedAt) {
    s.pendingError =
        StatusEvent{SOAPY_SDR_TIME_ERROR, SOAPY_SDR_HAS_TIME, cmd.timeNs};
    fail(s, SOAPY_SDR_TIME_ERROR, SOAPY_SDR_HAS_TIME, cmd.timeNs, "late");
    return true;
  }
  s.nextN = sampleIndexAt(cmd.timed ? cmd.timeNs : arrivedAt, s.rate);
  s.active = true;
  s.continuous = cmd.continuous;
  s.more = cmd.more;
  s.remaining = cmd.numElems;
  return true;
}

double SimDevice::toneHzAt(size_t channel, long long devNs) const {
  if (toneFreq_ == 0.0) {
    return toneOffset_;
  }
  const auto &tl = rx_[channel].freqTimeline;
  auto it = std::upper_bound(
      tl.begin(), tl.end(), devNs,
      [](long long t, const auto &entry) { return t < entry.first; });
  const double centre = it == tl.begin() ? tl.front().second : (it - 1)->second;
  return toneFreq_ - centre;
}

void SimDevice::generate(const Stream &s, void *const *buffs, std::int64_t n0,
                         size_t count) const {
  for (size_t p = 0; p < s.channels.size(); ++p) {
    const size_t ch = s.channels[p];
    const std::int64_t lag = p == 0 ? 0 : s.skew;
    for (size_t i = 0; i < count; ++i) {
      const std::int64_t n = n0 + static_cast<std::int64_t>(i);
      const std::int64_t m = n - lag;
      const auto v =
          selfTest_ ? selfTestSample(m)
          : signal_ == "adsb"
              ? adsb_.sample(ch, m, s.rate)
              : toneSample(ch, m, s.rate, toneHzAt(ch, sampleTime(n, s.rate)));
      storeSample(s.format, buffs[p], i, v);
    }
  }
}

int SimDevice::readStream(SoapySDR::Stream *handle, void *const *buffs,
                          const size_t numElems, int &flags, long long &timeNs,
                          const long timeoutUs) {
  std::unique_lock lock(mu_);
  const auto deadline = Clock::now() + std::chrono::microseconds(timeoutUs);
  flags = 0;
  timeNs = 0;
  if (absent()) {
    if (!vanish_timeout_) {
      return SOAPY_SDR_CORRUPTION;
    }
    cv_.wait_until(lock, deadline);
    return SOAPY_SDR_TIMEOUT;
  }
  while (true) {
    auto &s = stream(handle);
    if (s.direction != SOAPY_SDR_RX) {
      return SOAPY_SDR_NOT_SUPPORTED;
    }
    if (s.pendingError) {
      const auto err = *s.pendingError;
      s.pendingError.reset();
      flags = err.flags;
      timeNs = err.timeNs;
      return err.code;
    }
    const auto now = Clock::now();
    if (!s.active) {
      if (startNextRx(s, now)) {
        continue;
      }
      if (now >= deadline) {
        return SOAPY_SDR_TIMEOUT;
      }
      auto until = deadline;
      if (!s.queue.empty()) {
        until = std::min(until, s.queue.front().arrival);
      }
      cv_.wait_until(lock, until);
      continue;
    }
    size_t k = std::min(numElems, kMtu);
    if (!s.continuous) {
      k = static_cast<size_t>(std::min<std::uint64_t>(k, s.remaining));
    }
    if (k == 0) {
      return 0;
    }
    const long long dev = devNow();
    const std::int64_t ready = sampleIndexAt(dev + 1, s.rate) - s.nextN;
    if (ready < static_cast<std::int64_t>(k)) {
      if (now >= deadline) {
        if (ready <= 0) {
          return SOAPY_SDR_TIMEOUT;
        }
        k = static_cast<size_t>(ready);
      } else {
        const auto target =
            hostOf(sampleTime(s.nextN + static_cast<std::int64_t>(k) - 1,
                              s.rate)) +
            std::chrono::nanoseconds(1);
        cv_.wait_until(lock, std::min(target, deadline));
        continue;
      }
    }
    ++s.reads;
    if (overflowEvery_ > 0 && s.continuous &&
        s.reads % static_cast<std::uint64_t>(overflowEvery_) == 0) {
      flags = SOAPY_SDR_HAS_TIME;
      timeNs = sampleTime(s.nextN, s.rate);
      s.nextN += static_cast<std::int64_t>(kMtu);
      fail(s, SOAPY_SDR_OVERFLOW, flags, timeNs, "overflow");
      return SOAPY_SDR_OVERFLOW;
    }
    generate(s, buffs, s.nextN, k);
    flags = SOAPY_SDR_HAS_TIME;
    timeNs = sampleTime(s.nextN, s.rate);
    s.nextN += static_cast<std::int64_t>(k);
    if (!s.continuous) {
      s.remaining -= k;
      if (s.remaining == 0) {
        const auto endHost = hostOf(sampleTime(s.nextN - 1, s.rate));
        if (!s.more) {
          flags |= SOAPY_SDR_END_BURST;
          s.active = false;
        } else if (!s.queue.empty() && s.queue.front().arrival <= endHost) {
          const auto next = s.queue.front();
          s.queue.pop_front();
          s.continuous = next.continuous;
          s.more = next.more;
          s.remaining = next.numElems;
        } else {
          s.active = false;
          s.queue.clear();
          s.pendingError = StatusEvent{SOAPY_SDR_STREAM_ERROR, 0, 0};
          fail(s, SOAPY_SDR_STREAM_ERROR, 0, 0, "broken_chain");
        }
      }
    }
    return static_cast<int>(k);
  }
}

bool SimDevice::checkUnderflow(Stream &s) {
  if (!s.inBurst || devNow() <= sampleTime(s.txN, s.rate)) {
    return false;
  }
  s.inBurst = false;
  fail(s, SOAPY_SDR_UNDERFLOW, SOAPY_SDR_HAS_TIME, sampleTime(s.txN, s.rate),
       "underflow");
  return true;
}

double SimDevice::freqAt(const Channel &c, long long devNs) {
  const auto &tl = c.freqTimeline;
  auto it = std::upper_bound(
      tl.begin(), tl.end(), devNs,
      [](long long t, const auto &entry) { return t < entry.first; });
  return it == tl.begin() ? tl.front().second : (it - 1)->second;
}

void SimDevice::logTxFrequency(const Stream &s, std::int64_t n0, size_t k) {
  if (k == 0) {
    return;
  }
  const auto &c = tx_[s.channels[0]];
  const auto note = [&](std::uint64_t at, double freq) {
    if (txLastFreq_ != freq) {
      txFreqLog_.emplace_back(at, freq);
      if (txFreqLog_.size() > kTxLogEntries) {
        txFreqLog_.pop_front();
      }
      txLastFreq_ = freq;
    }
  };
  note(txWritten_, freqAt(c, sampleTime(n0, s.rate)));
  const auto last = n0 + static_cast<std::int64_t>(k) - 1;
  for (const auto &[t, freq] : c.freqTimeline) {
    const auto n = sampleIndexAt(t, s.rate);
    if (n > n0 && n <= last) {
      note(txWritten_ + static_cast<std::uint64_t>(n - n0), freq);
    }
  }
}

int SimDevice::writeStream(SoapySDR::Stream *handle, const void *const *buffs,
                           const size_t numElems, int &flags,
                           const long long timeNs, const long timeoutUs) {
  std::unique_lock lock(mu_);
  const auto deadline = Clock::now() + std::chrono::microseconds(timeoutUs);
  auto &s = stream(handle);
  if (s.direction != SOAPY_SDR_TX) {
    return SOAPY_SDR_NOT_SUPPORTED;
  }
  if (absent()) {
    if (!vanish_timeout_) {
      return SOAPY_SDR_CORRUPTION;
    }
    cv_.wait_until(lock, deadline);
    return SOAPY_SDR_TIMEOUT;
  }
  const size_t k = std::min(numElems, kMtu);
  const bool endBurst = (flags & SOAPY_SDR_END_BURST) != 0 && k == numElems;
  checkUnderflow(s);
  if (s.dropping) {
    s.dropping = !endBurst;
    return static_cast<int>(k);
  }
  if (!s.inBurst) {
    const long long now = devNow();
    if ((flags & SOAPY_SDR_HAS_TIME) != 0) {
      if (timeNs < now) {
        fail(s, SOAPY_SDR_TIME_ERROR, SOAPY_SDR_HAS_TIME, timeNs, "late");
        s.dropping = !endBurst;
        return static_cast<int>(k);
      }
      s.txN = sampleIndexAt(timeNs, s.rate);
    } else {
      s.txN = sampleIndexAt(now + kTxStartLeadNs, s.rate);
    }
    s.inBurst = true;
    txBursts_.emplace_back(sampleTime(s.txN, s.rate), 0);
    if (txBursts_.size() > kTxLogEntries) {
      txBursts_.pop_front();
    }
  }
  while (true) {
    const std::int64_t last = s.txN + static_cast<std::int64_t>(k) - txBuffer_;
    if (devNow() >= sampleTime(last, s.rate)) {
      break;
    }
    if (Clock::now() >= deadline) {
      return SOAPY_SDR_TIMEOUT;
    }
    cv_.wait_until(lock, std::min(deadline, hostOf(sampleTime(last, s.rate))));
  }
  for (size_t p = 0; p < s.capture.size(); ++p) {
    s.capture[p]->write(
        static_cast<const char *>(buffs[p]),
        static_cast<std::streamsize>(k * formatBytes(s.format)));
    s.capture[p]->flush();
  }
  logTxFrequency(s, s.txN, k);
  txWritten_ += k;
  txBursts_.back().second += k;
  s.txN += static_cast<std::int64_t>(k);
  if (endBurst) {
    s.inBurst = false;
    s.events.push_back({0, SOAPY_SDR_END_BURST | SOAPY_SDR_HAS_TIME,
                        sampleTime(s.txN, s.rate)});
    cv_.notify_all();
  }
  return static_cast<int>(k);
}

int SimDevice::readStreamStatus(SoapySDR::Stream *handle, size_t &chanMask,
                                int &flags, long long &timeNs,
                                const long timeoutUs) {
  std::unique_lock lock(mu_);
  const auto deadline = Clock::now() + std::chrono::microseconds(timeoutUs);
  while (true) {
    auto &s = stream(handle);
    if (s.direction == SOAPY_SDR_TX) {
      checkUnderflow(s);
    }
    if (!s.events.empty()) {
      const auto ev = s.events.front();
      s.events.pop_front();
      chanMask = (size_t{1} << s.channels.size()) - 1;
      flags = ev.flags;
      timeNs = ev.timeNs;
      return ev.code;
    }
    if (Clock::now() >= deadline) {
      return SOAPY_SDR_TIMEOUT;
    }
    auto until = deadline;
    if (s.inBurst) {
      until = std::min(until, hostOf(sampleTime(s.txN, s.rate)) +
                                  std::chrono::microseconds(1));
    }
    cv_.wait_until(lock, until);
  }
}

// Sensors, registers, settings, GPIO.

std::vector<std::string> SimDevice::listSensors() const {
  return {"temp", "lo_locked"};
}

SoapySDR::ArgInfo SimDevice::getSensorInfo(const std::string &key) const {
  if (key == "temp") {
    return argInfo(key, readSensor(key), SoapySDR::ArgInfo::FLOAT,
                   "board temperature in C");
  }
  return argInfo(key, readSensor(key), SoapySDR::ArgInfo::BOOL,
                 "all LOs locked");
}

std::string SimDevice::readSensor(const std::string &key) const {
  if (key == "temp") {
    return "45.0";
  }
  if (key == "lo_locked") {
    return "true";
  }
  throw std::invalid_argument("sdrstream_sim: no sensor " + key);
}

std::vector<std::string> SimDevice::listSensors(const int direction,
                                                const size_t channel) const {
  chan(direction, channel);
  return {"lo_locked"};
}

SoapySDR::ArgInfo SimDevice::getSensorInfo(const int direction,
                                           const size_t channel,
                                           const std::string &key) const {
  return argInfo(key, readSensor(direction, channel, key),
                 SoapySDR::ArgInfo::BOOL, "channel LO locked");
}

std::string SimDevice::readSensor(const int direction, const size_t channel,
                                  const std::string &key) const {
  chan(direction, channel);
  if (key != "lo_locked") {
    throw std::invalid_argument("sdrstream_sim: no sensor " + key);
  }
  return "true";
}

std::vector<std::string> SimDevice::listRegisterInterfaces() const {
  return {kRegisterInterface};
}

void SimDevice::writeRegister(const std::string &name, const unsigned addr,
                              const unsigned value) {
  requireInterface(name);
  std::lock_guard lock(mu_);
  registers_[addr] = value;
}

unsigned SimDevice::readRegister(const std::string &name,
                                 const unsigned addr) const {
  requireInterface(name);
  std::lock_guard lock(mu_);
  const auto it = registers_.find(addr);
  return it == registers_.end() ? 0U : it->second;
}

void SimDevice::writeRegister(const unsigned addr, const unsigned value) {
  writeRegister(kRegisterInterface, addr, value);
}

unsigned SimDevice::readRegister(const unsigned addr) const {
  return readRegister(kRegisterInterface, addr);
}

SoapySDR::ArgInfoList SimDevice::getSettingInfo() const {
  using T = SoapySDR::ArgInfo;
  return {
      argInfo("overflow_every", "0", T::INT,
              "report an overflow every N reads of a continuous stream"),
      argInfo("self_test", "false", T::BOOL,
              "RX outputs PRBS-15 indexed by device sample on all channels"),
      argInfo("pair_skew", "0", T::INT,
              "samples channel 1 lags channel 0 on multi-channel streams"),
      argInfo("pair_skew_random", "false", T::BOOL,
              "choose pair_skew from skew_seed at each streamer setup"),
      argInfo("skew_seed", "0", T::INT, "seed for pair_skew_random"),
      argInfo("command_delay_us", "0", T::INT,
              "control path latency of stream commands"),
      argInfo("tx_capture_path", "", T::STRING,
              "append transmitted samples to this file (and .1, .2 for "
              "further channels); closing a transmit stream writes "
              "tx_bursts and tx_freq_log to this path plus .log"),
      argInfo("tx_buffer", std::to_string(kTxBufferSamples), T::INT,
              "samples a transmit write may run ahead of the device time"),
      argInfo("tx_bursts", "", T::STRING,
              "read only: recent transmit bursts as start_ns:samples;... "
              "(write empty to clear)"),
      argInfo("tx_freq_log", "", T::STRING,
              "read only: sample:frequency;... where the transmitted "
              "frequency changed, samples counted from the open (write "
              "empty to clear)"),
      argInfo("tone_offset", "100000", T::FLOAT,
              "baseband tone frequency when tone_freq is 0"),
      argInfo("tone_freq", "0", T::FLOAT,
              "RF frequency of the simulated emitter, 0 for none"),
      argInfo("signal", "tone", T::STRING,
              "RX signal: tone, or adsb for Mode S extended squitters"),
      argInfo("adsb_icao", "c0ffee", T::STRING,
              "ICAO address (hex) of the simulated aircraft"),
      argInfo("adsb_interval_us", "50000", T::FLOAT,
              "microseconds between ADS-B frames"),
      argInfo("biastee", "false", T::BOOL, "bias tee power (recorded only)"),
      argInfo("direct_samp", "0", T::INT,
              "direct sampling mode 0, 1 or 2 (recorded only)"),
      argInfo("offset_tune", "false", T::BOOL, "offset tuning (recorded only)"),
      argInfo("digital_agc", "false", T::BOOL, "digital AGC (recorded only)"),
      argInfo("last_error", "", T::STRING,
              "read only: last stream error (late, broken_chain, overflow, "
              "underflow)"),
  };
}

void SimDevice::writeSetting(const std::string &key, const std::string &value) {
  std::lock_guard lock(mu_);
  if (key == "overflow_every") {
    overflowEvery_ = std::stoll(value);
  } else if (key == "self_test") {
    selfTest_ = parseBool(value);
  } else if (key == "pair_skew") {
    pairSkew_ = std::stoll(value);
  } else if (key == "pair_skew_random") {
    pairSkewRandom_ = parseBool(value);
  } else if (key == "skew_seed") {
    skewSeed_ = std::stoll(value);
  } else if (key == "command_delay_us") {
    commandDelayUs_ = std::stoll(value);
  } else if (key == "tx_capture_path") {
    txCapturePath_ = value;
  } else if (key == "tx_buffer") {
    const auto n = std::stoll(value);
    if (n < static_cast<long long>(kMtu)) {
      throw std::invalid_argument("sdrstream_sim: tx_buffer is at least " +
                                  std::to_string(kMtu));
    }
    txBuffer_ = n;
  } else if (key == "tx_bursts" || key == "tx_freq_log") {
    if (!value.empty()) {
      throw std::invalid_argument("sdrstream_sim: " + key +
                                  " is read only; write empty to clear");
    }
    if (key == "tx_bursts") {
      txBursts_.clear();
    } else {
      txFreqLog_.clear();
    }
  } else if (key == "tone_offset") {
    toneOffset_ = std::stod(value);
  } else if (key == "tone_freq") {
    toneFreq_ = std::stod(value);
  } else if (key == "biastee") {
    biasTee_ = parseBool(value);
  } else if (key == "direct_samp") {
    const auto mode = std::stoi(value);
    if (mode < 0 || mode > 2) {
      throw std::invalid_argument("sdrstream_sim: direct_samp is 0, 1 or 2");
    }
    directSamp_ = mode;
  } else if (key == "offset_tune") {
    offsetTune_ = parseBool(value);
  } else if (key == "digital_agc") {
    digitalAgc_ = parseBool(value);
  } else if (key == "signal") {
    if (value != "tone" && value != "adsb") {
      throw std::invalid_argument("sdrstream_sim: signal is tone or adsb");
    }
    signal_ = value;
  } else if (key == "adsb_icao") {
    adsb_ =
        AdsbSignal(static_cast<std::uint32_t>(std::stoul(value, nullptr, 16)),
                   adsb_.intervalUs());
  } else if (key == "adsb_interval_us") {
    adsb_ = AdsbSignal(adsb_.icao(), std::stod(value));
  } else if (key == "last_error") {
    lastError_ = value;
  } else {
    throw std::invalid_argument("sdrstream_sim: no setting " + key);
  }
}

std::string SimDevice::txBurstsText() const {
  std::string out;
  for (const auto &[t, n] : txBursts_) {
    out +=
        (out.empty() ? "" : ";") + std::to_string(t) + ":" + std::to_string(n);
  }
  return out;
}

std::string SimDevice::txFreqLogText() const {
  std::string out;
  char buf[64];
  for (const auto &[n, f] : txFreqLog_) {
    std::snprintf(buf, sizeof(buf), "%.17g", f);
    out += (out.empty() ? "" : ";") + std::to_string(n) + ":" + buf;
  }
  return out;
}

std::string SimDevice::readSetting(const std::string &key) const {
  std::lock_guard lock(mu_);
  if (key == "overflow_every") {
    return std::to_string(overflowEvery_);
  }
  if (key == "self_test") {
    return boolString(selfTest_);
  }
  if (key == "pair_skew") {
    return std::to_string(pairSkew_);
  }
  if (key == "pair_skew_random") {
    return boolString(pairSkewRandom_);
  }
  if (key == "skew_seed") {
    return std::to_string(skewSeed_);
  }
  if (key == "command_delay_us") {
    return std::to_string(commandDelayUs_);
  }
  if (key == "tx_capture_path") {
    return txCapturePath_;
  }
  if (key == "tx_buffer") {
    return std::to_string(txBuffer_);
  }
  if (key == "tx_bursts") {
    return txBurstsText();
  }
  if (key == "tx_freq_log") {
    return txFreqLogText();
  }
  if (key == "tone_offset") {
    return std::to_string(toneOffset_);
  }
  if (key == "tone_freq") {
    return std::to_string(toneFreq_);
  }
  if (key == "biastee") {
    return boolString(biasTee_);
  }
  if (key == "direct_samp") {
    return std::to_string(directSamp_);
  }
  if (key == "offset_tune") {
    return boolString(offsetTune_);
  }
  if (key == "digital_agc") {
    return boolString(digitalAgc_);
  }
  if (key == "signal") {
    return signal_;
  }
  if (key == "adsb_icao") {
    char buf[8];
    std::snprintf(buf, sizeof(buf), "%06x", adsb_.icao());
    return buf;
  }
  if (key == "adsb_interval_us") {
    return std::to_string(adsb_.intervalUs());
  }
  if (key == "last_error") {
    return lastError_;
  }
  throw std::invalid_argument("sdrstream_sim: no setting " + key);
}

std::vector<std::string> SimDevice::listGPIOBanks() const {
  return {kGpioBank};
}

void SimDevice::writeGPIO(const std::string &bank, const unsigned value) {
  writeGPIO(bank, value, ~0U);
}

void SimDevice::writeGPIO(const std::string &bank, const unsigned value,
                          const unsigned mask) {
  requireBank(bank);
  std::lock_guard lock(mu_);
  gpio_ = (gpio_ & ~mask) | (value & mask);
}

unsigned SimDevice::readGPIO(const std::string &bank) const {
  requireBank(bank);
  std::lock_guard lock(mu_);
  return gpio_;
}

void SimDevice::writeGPIODir(const std::string &bank, const unsigned dir) {
  writeGPIODir(bank, dir, ~0U);
}

void SimDevice::writeGPIODir(const std::string &bank, const unsigned dir,
                             const unsigned mask) {
  requireBank(bank);
  std::lock_guard lock(mu_);
  gpioDir_ = (gpioDir_ & ~mask) | (dir & mask);
}

unsigned SimDevice::readGPIODir(const std::string &bank) const {
  requireBank(bank);
  std::lock_guard lock(mu_);
  return gpioDir_;
}

// Registration.

namespace {

SoapySDR::KwargsList findSim(const SoapySDR::Kwargs &args) {
  if (!simPresent(args)) {
    return {};
  }
  const auto it = args.find("serial");
  return {{{"driver", kDriverKey},
           {"label", "sdrstream simulator"},
           {"serial", it == args.end() ? "sim0" : it->second}}};
}

SoapySDR::Device *makeSim(const SoapySDR::Kwargs &args) {
  return new SimDevice(args);
}

const SoapySDR::Registry registration(kDriverKey, &findSim, &makeSim,
                                      SOAPY_SDR_ABI_VERSION);

} // namespace

} // namespace sdrstream::sim
