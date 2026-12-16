#include "sdrstreamd/rtltcp.hpp"

#include <gtest/gtest.h>

namespace rtltcp = sdrstreamd::rtltcp;
namespace v1 = sdrstream::v1;

namespace {

rtltcp::Target target() {
  rtltcp::Target t;
  t.radio_id = "r";
  t.channel = 1;
  t.gain_range.set_min(0);
  t.gain_range.set_max(40);
  v1::Range if_range;
  if_range.set_min(-3);
  if_range.set_max(6);
  t.gain_elements["IF2"] = if_range;
  t.gain_elements["IF"] = if_range;
  t.has_agc = true;
  t.settings = {"digital_agc", "direct_samp"};
  t.channel_settings = {"offset_tune", "biastee"};
  return t;
}

v1::ChannelConfig channel_of(const rtltcp::Mapped &m) {
  EXPECT_TRUE(m.request) << m.ignored;
  EXPECT_TRUE(m.request->has_radio_configure());
  const auto &cfg = m.request->radio_configure();
  EXPECT_EQ(cfg.radio_id(), "r");
  EXPECT_EQ(cfg.channels_size(), 1);
  EXPECT_EQ(cfg.channels(0).channel(), 1u);
  EXPECT_EQ(cfg.channels(0).direction(), v1::RX);
  return cfg.channels(0);
}

v1::DriverAccess setting_of(const rtltcp::Mapped &m) {
  EXPECT_TRUE(m.request) << m.ignored;
  EXPECT_TRUE(m.request->has_driver_access());
  const auto &da = m.request->driver_access();
  EXPECT_EQ(da.radio_id(), "r");
  EXPECT_EQ(da.kind(), v1::DriverAccess::SETTING);
  EXPECT_EQ(da.op(), v1::DriverAccess::SET);
  return da;
}

rtltcp::Mapped map(uint8_t code, uint32_t param,
                   const rtltcp::Target &t = target()) {
  return rtltcp::map_command({code, param}, t);
}

} // namespace

TEST(RtlTcpProtocol, HeaderAndCommandBytes) {
  const auto h = rtltcp::header(5, 29);
  ASSERT_EQ(h.size(), rtltcp::kHeaderSize);
  EXPECT_EQ(h, std::string("RTL0\0\0\0\x05\0\0\0\x1d", 12));
  EXPECT_EQ(rtltcp::header(0x01020304, 0x0a0b0c0d).substr(4),
            std::string("\x01\x02\x03\x04\x0a\x0b\x0c\x0d", 8));
  const char cmd[5] = {0x01, 0x05, static_cast<char>(0xf5),
                       static_cast<char>(0xe1), 0x00};
  const auto c = rtltcp::parse(cmd);
  EXPECT_EQ(c.code, 0x01);
  EXPECT_EQ(c.param, 100000000u);
}

TEST(RtlTcpProtocol, TunerTypeFromTheDriver) {
  EXPECT_EQ(rtltcp::tuner_type("rtlsdr", "E4000"), 1u);
  EXPECT_EQ(rtltcp::tuner_type("RTLSDR", "R828D"), 6u);
  EXPECT_EQ(rtltcp::tuner_type("rtlsdr", "FC0013"), 3u);
  EXPECT_EQ(rtltcp::tuner_type("rtlsdr", "UNKNOWN"), rtltcp::kTunerR820T);
  EXPECT_EQ(rtltcp::tuner_type("sdrstream_sim", "E4000"), rtltcp::kTunerR820T);
}

TEST(RtlTcpProtocol, Describe) {
  EXPECT_EQ(rtltcp::describe({0x01, 100000000}), "set_freq 100000000");
  EXPECT_EQ(rtltcp::describe({0x0e, 1}), "set_bias_tee 1");
  EXPECT_EQ(rtltcp::describe({0x55, 7}), "command 0x55 7");
  for (uint8_t code = 1; code <= 0x0e; ++code) {
    EXPECT_EQ(rtltcp::describe({code, 0}).rfind("set_", 0), 0u) << int(code);
  }
}

TEST(RtlTcpProtocol, TargetFromRadioInfo) {
  v1::RadioInfoReply info;
  for (const auto dir : {v1::RX, v1::TX}) {
    for (uint32_t ch = 0; ch < 2; ++ch) {
      auto *c = info.add_channels();
      c->set_channel(ch);
      c->set_direction(dir);
      c->mutable_gain_range()->set_max(dir == v1::RX ? 10.0 + ch : 99);
      (*c->mutable_gain_elements())[dir == v1::RX ? "LNA" : "PA"].set_max(5);
      c->set_has_agc(dir == v1::RX && ch == 1);
    }
  }
  const auto t = rtltcp::target_from(info, "r", 1);
  EXPECT_EQ(t.radio_id, "r");
  EXPECT_EQ(t.channel, 1u);
  EXPECT_DOUBLE_EQ(t.gain_range.max(), 11.0);
  ASSERT_EQ(t.gain_elements.size(), 1u);
  EXPECT_TRUE(t.gain_elements.count("LNA"));
  EXPECT_TRUE(t.has_agc);
}

TEST(RtlTcpProtocol, FrequencyRateAndCorrection) {
  auto m = map(rtltcp::SET_FREQ, 1090000000);
  ASSERT_TRUE(m.request && m.request->has_tune());
  const auto &tune = m.request->tune();
  EXPECT_EQ(tune.radio_id(), "r");
  EXPECT_EQ(tune.direction(), v1::RX);
  ASSERT_EQ(tune.channels_size(), 1);
  EXPECT_EQ(tune.channels(0), 1u);
  EXPECT_DOUBLE_EQ(tune.freq(), 1.09e9);

  EXPECT_DOUBLE_EQ(channel_of(map(rtltcp::SET_SAMPLE_RATE, 2400000)).rate(),
                   2.4e6);
  const auto ppm = map(rtltcp::SET_FREQ_CORRECTION, static_cast<uint32_t>(-12));
  EXPECT_DOUBLE_EQ(channel_of(ppm).freq_correction_ppm(), -12.0);
}

TEST(RtlTcpProtocol, Gains) {
  const auto agc = map(rtltcp::SET_GAIN_MODE, 0);
  EXPECT_TRUE(channel_of(agc).agc());
  const auto manual = map(rtltcp::SET_GAIN_MODE, 1);
  ASSERT_TRUE(channel_of(manual).has_agc());
  EXPECT_FALSE(channel_of(manual).agc());
  auto no_agc = target();
  no_agc.has_agc = false;
  EXPECT_FALSE(map(rtltcp::SET_GAIN_MODE, 0, no_agc).request);

  EXPECT_DOUBLE_EQ(channel_of(map(rtltcp::SET_GAIN, 297)).gain(), 29.7);
  EXPECT_DOUBLE_EQ(channel_of(map(rtltcp::SET_GAIN, 496)).gain(), 40.0);
  EXPECT_DOUBLE_EQ(
      channel_of(map(rtltcp::SET_GAIN, static_cast<uint32_t>(-10))).gain(),
      0.0);

  EXPECT_DOUBLE_EQ(channel_of(map(rtltcp::SET_GAIN_BY_INDEX, 0)).gain(), 0.0);
  EXPECT_DOUBLE_EQ(channel_of(map(rtltcp::SET_GAIN_BY_INDEX, 10)).gain(), 16.6);
  EXPECT_DOUBLE_EQ(channel_of(map(rtltcp::SET_GAIN_BY_INDEX, 28)).gain(), 40.0);
  const auto out = map(rtltcp::SET_GAIN_BY_INDEX, 29);
  EXPECT_FALSE(out.request);
  EXPECT_EQ(out.ignored, "gain index out of range");

  auto unbounded = target();
  unbounded.gain_range = v1::Range();
  unbounded.gain_range.set_min(1);
  EXPECT_DOUBLE_EQ(channel_of(map(rtltcp::SET_GAIN, 496, unbounded)).gain(),
                   49.6);
}

TEST(RtlTcpProtocol, IfGainUsesANamedElement) {
  const auto stage2 = channel_of(map(rtltcp::SET_IF_GAIN, (2u << 16) | 40u));
  ASSERT_EQ(stage2.gains().size(), 1u);
  EXPECT_DOUBLE_EQ(stage2.gains().at("IF2"), 4.0);
  const auto negative =
      channel_of(map(rtltcp::SET_IF_GAIN, (2u << 16) | 0xffd8u));
  EXPECT_DOUBLE_EQ(negative.gains().at("IF2"), -3.0);
  const auto stage5 = channel_of(map(rtltcp::SET_IF_GAIN, (5u << 16) | 90u));
  EXPECT_DOUBLE_EQ(stage5.gains().at("IF"), 6.0);
  auto none = target();
  none.gain_elements.clear();
  const auto ignored = map(rtltcp::SET_IF_GAIN, 1u << 16, none);
  EXPECT_FALSE(ignored.request);
  EXPECT_EQ(ignored.ignored, "channel has no IF gain element");
}

TEST(RtlTcpProtocol, ListedSettingsAreApplied) {
  const auto agc = setting_of(map(rtltcp::SET_AGC_MODE, 1));
  EXPECT_EQ(agc.name(), "digital_agc");
  EXPECT_EQ(agc.value().s(), "true");
  EXPECT_FALSE(agc.has_channel());
  const auto direct = map(rtltcp::SET_DIRECT_SAMPLING, 2);
  EXPECT_EQ(setting_of(direct).name(), "direct_samp");
  EXPECT_EQ(setting_of(direct).value().s(), "2");
  const auto offset = map(rtltcp::SET_OFFSET_TUNING, 0);
  EXPECT_EQ(setting_of(offset).name(), "offset_tune");
  EXPECT_EQ(setting_of(offset).value().s(), "false");
  ASSERT_TRUE(setting_of(offset).has_channel());
  EXPECT_EQ(setting_of(offset).channel(), 1u);
  EXPECT_EQ(setting_of(offset).direction(), v1::RX);
  const auto bias = map(rtltcp::SET_BIAS_TEE, 1);
  EXPECT_EQ(setting_of(bias).name(), "biastee");
  EXPECT_EQ(setting_of(bias).value().s(), "true");
}

TEST(RtlTcpProtocol, UnlistedSettingsAndOtherCommandsAreIgnored) {
  auto bare = target();
  bare.settings.clear();
  bare.channel_settings.clear();
  for (const auto code : {rtltcp::SET_AGC_MODE, rtltcp::SET_DIRECT_SAMPLING,
                          rtltcp::SET_OFFSET_TUNING, rtltcp::SET_BIAS_TEE}) {
    const auto m = map(code, 1, bare);
    EXPECT_FALSE(m.request) << int(code);
    EXPECT_EQ(m.ignored.rfind("driver has no setting ", 0), 0u);
  }
  for (const auto code :
       {rtltcp::SET_TEST_MODE, rtltcp::SET_RTL_XTAL, rtltcp::SET_TUNER_XTAL}) {
    const auto m = map(code, 1);
    EXPECT_FALSE(m.request);
    EXPECT_EQ(m.ignored, "not supported");
  }
  EXPECT_EQ(map(0x00, 0).ignored, "unknown command");
  EXPECT_EQ(map(0x42, 0).ignored, "unknown command");
}
