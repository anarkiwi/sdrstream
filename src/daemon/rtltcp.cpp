#include "sdrstreamd/rtltcp.hpp"

#include <algorithm>
#include <cctype>
#include <cstdio>
#include <map>

namespace sdrstreamd::rtltcp {

namespace {

void put_be32(std::string &out, uint32_t v) {
  for (int shift = 24; shift >= 0; shift -= 8) {
    out.push_back(static_cast<char>((v >> shift) & 0xff));
  }
}

std::string lower(std::string s) {
  std::transform(s.begin(), s.end(), s.begin(),
                 [](unsigned char c) { return std::tolower(c); });
  return s;
}

const char *name_of(uint8_t code) {
  switch (code) {
  case SET_FREQ:
    return "set_freq";
  case SET_SAMPLE_RATE:
    return "set_sample_rate";
  case SET_GAIN_MODE:
    return "set_gain_mode";
  case SET_GAIN:
    return "set_gain";
  case SET_FREQ_CORRECTION:
    return "set_freq_correction";
  case SET_IF_GAIN:
    return "set_if_gain";
  case SET_TEST_MODE:
    return "set_test_mode";
  case SET_AGC_MODE:
    return "set_agc_mode";
  case SET_DIRECT_SAMPLING:
    return "set_direct_sampling";
  case SET_OFFSET_TUNING:
    return "set_offset_tuning";
  case SET_RTL_XTAL:
    return "set_rtl_xtal";
  case SET_TUNER_XTAL:
    return "set_tuner_xtal";
  case SET_GAIN_BY_INDEX:
    return "set_gain_by_index";
  case SET_BIAS_TEE:
    return "set_bias_tee";
  default:
    return nullptr;
  }
}

double clamp_to(double v, const v1::Range &r) {
  if (r.max() < r.min()) {
    return v;
  }
  return std::clamp(v, r.min(), r.max());
}

v1::Request configure(const Target &t, v1::ChannelConfig c) {
  v1::Request req;
  auto *cfg = req.mutable_radio_configure();
  cfg->set_radio_id(t.radio_id);
  c.set_channel(t.channel);
  c.set_direction(v1::RX);
  *cfg->add_channels() = std::move(c);
  return req;
}

Mapped gain(const Target &t, int tenths) {
  v1::ChannelConfig c;
  c.set_gain(clamp_to(tenths / 10.0, t.gain_range));
  return {configure(t, std::move(c)), {}};
}

Mapped setting(const Target &t, const std::string &name,
               const std::string &value) {
  const bool device = t.settings.count(name) > 0;
  if (!device && !t.channel_settings.count(name)) {
    return {std::nullopt, "driver has no setting " + name};
  }
  v1::Request req;
  auto *da = req.mutable_driver_access();
  da->set_radio_id(t.radio_id);
  da->set_kind(v1::DriverAccess::SETTING);
  da->set_op(v1::DriverAccess::SET);
  da->set_name(name);
  da->mutable_value()->set_s(value);
  if (!device) {
    da->set_channel(t.channel);
    da->set_direction(v1::RX);
  }
  return {std::move(req), {}};
}

const char *flag(uint32_t v) { return v ? "true" : "false"; }

} // namespace

std::string header(uint32_t tuner_type, uint32_t gain_count) {
  std::string out = "RTL0";
  put_be32(out, tuner_type);
  put_be32(out, gain_count);
  return out;
}

Command parse(const char *bytes) {
  Command c;
  c.code = static_cast<uint8_t>(bytes[0]);
  for (size_t i = 1; i < kCommandSize; ++i) {
    c.param = (c.param << 8) | static_cast<uint8_t>(bytes[i]);
  }
  return c;
}

uint32_t tuner_type(const std::string &driver,
                    const std::string &hardware_key) {
  if (lower(driver) != "rtlsdr") {
    return kTunerR820T;
  }
  static const std::map<std::string, uint32_t> tuners = {
      {"E4000", 1},  {"FC0012", 2}, {"FC0013", 3},
      {"FC2580", 4}, {"R820T", 5},  {"R828D", 6}};
  const auto it = tuners.find(hardware_key);
  return it == tuners.end() ? kTunerR820T : it->second;
}

std::string describe(const Command &cmd) {
  const char *name = name_of(cmd.code);
  if (!name) {
    char code[8];
    std::snprintf(code, sizeof(code), "0x%02x", cmd.code);
    return std::string("command ") + code + " " + std::to_string(cmd.param);
  }
  return std::string(name) + " " + std::to_string(cmd.param);
}

Target target_from(const v1::RadioInfoReply &info, const std::string &radio_id,
                   uint32_t channel) {
  Target t;
  t.radio_id = radio_id;
  t.channel = channel;
  for (const auto &c : info.channels()) {
    if (c.channel() != channel || c.direction() == v1::TX) {
      continue;
    }
    t.gain_range = c.gain_range();
    t.gain_elements = {c.gain_elements().begin(), c.gain_elements().end()};
    t.has_agc = c.has_agc();
  }
  return t;
}

Mapped map_command(const Command &cmd, const Target &t) {
  const auto signed_param = static_cast<int32_t>(cmd.param);
  switch (cmd.code) {
  case SET_FREQ: {
    v1::Request req;
    auto *tune = req.mutable_tune();
    tune->set_radio_id(t.radio_id);
    tune->set_direction(v1::RX);
    tune->add_channels(t.channel);
    tune->set_freq(cmd.param);
    return {std::move(req), {}};
  }
  case SET_SAMPLE_RATE: {
    v1::ChannelConfig c;
    c.set_rate(cmd.param);
    return {configure(t, std::move(c)), {}};
  }
  case SET_GAIN_MODE: {
    if (!t.has_agc) {
      return {std::nullopt, "channel has no automatic gain"};
    }
    v1::ChannelConfig c;
    c.set_agc(cmd.param == 0);
    return {configure(t, std::move(c)), {}};
  }
  case SET_GAIN:
    return gain(t, signed_param);
  case SET_FREQ_CORRECTION: {
    v1::ChannelConfig c;
    c.set_freq_correction_ppm(signed_param);
    return {configure(t, std::move(c)), {}};
  }
  case SET_IF_GAIN: {
    const auto stage = cmd.param >> 16;
    const auto tenths = static_cast<int16_t>(cmd.param & 0xffff);
    for (const auto &name : {"IF" + std::to_string(stage), std::string("IF")}) {
      const auto it = t.gain_elements.find(name);
      if (it != t.gain_elements.end()) {
        v1::ChannelConfig c;
        (*c.mutable_gains())[name] = clamp_to(tenths / 10.0, it->second);
        return {configure(t, std::move(c)), {}};
      }
    }
    return {std::nullopt, "channel has no IF gain element"};
  }
  case SET_AGC_MODE:
    return setting(t, "digital_agc", flag(cmd.param));
  case SET_DIRECT_SAMPLING:
    return setting(t, "direct_samp", std::to_string(cmd.param));
  case SET_OFFSET_TUNING:
    return setting(t, "offset_tune", flag(cmd.param));
  case SET_GAIN_BY_INDEX:
    if (cmd.param >= kGainTable.size()) {
      return {std::nullopt, "gain index out of range"};
    }
    return gain(t, kGainTable[cmd.param]);
  case SET_BIAS_TEE:
    return setting(t, "biastee", flag(cmd.param));
  case SET_TEST_MODE:
  case SET_RTL_XTAL:
  case SET_TUNER_XTAL:
    return {std::nullopt, "not supported"};
  default:
    return {std::nullopt, "unknown command"};
  }
}

} // namespace sdrstreamd::rtltcp
