#include "sdrstreamd/rx_path.hpp"
#include "sdrstreamd/soapy_device.hpp"
#include "test_util.hpp"

#include <gtest/gtest.h>

#include <memory>

using namespace sdrstream::test;
using sdrstreamd::CommandError;
using sdrstreamd::DeviceTime;
using sdrstreamd::SoapyDevice;

namespace {

v1::RadioOpen open_msg(const std::string &serial,
                       const std::string &yaml = "") {
  v1::RadioOpen o;
  if (!yaml.empty()) {
    sdrstream::yaml_text_to_message(yaml, o);
  }
  o.set_driver_args("driver=sdrstream_sim,serial=" + serial);
  return o;
}

template <typename F> v1::Error::Code code_of(F f) {
  try {
    f();
  } catch (const CommandError &e) {
    return e.code();
  }
  return v1::Error::CODE_UNSPECIFIED;
}

v1::DriverAccess access(const std::string &yaml) {
  v1::DriverAccess a;
  sdrstream::yaml_text_to_message("{" + yaml + "}", a);
  return a;
}

class SoapyDeviceTest : public ::testing::Test {
protected:
  void SetUp() override {
    const auto *info = ::testing::UnitTest::GetInstance()->current_test_info();
    dev_ = std::make_unique<SoapyDevice>(
        open_msg(std::string("dev-") + info->name()));
  }
  void TearDown() override { dev_->close(); }

  v1::ConfigureReply configure(const std::string &yaml,
                               const sdrstreamd::At &at = std::nullopt) {
    v1::RadioConfigure c;
    sdrstream::yaml_text_to_message(yaml, c);
    return dev_->configure(c, at);
  }

  std::unique_ptr<SoapyDevice> dev_;
};

TEST(SoapyFormats, NamesAndTraits) {
  for (const auto f : {v1::CF32, v1::CS16, v1::CS8, v1::CU8}) {
    EXPECT_EQ(sdrstreamd::from_soapy_format(sdrstreamd::soapy_format(f)), f);
  }
  EXPECT_EQ(sdrstreamd::soapy_format(v1::FORMAT_UNSPECIFIED), "");
  EXPECT_EQ(sdrstreamd::from_soapy_format("CS12"), v1::FORMAT_UNSPECIFIED);
  EXPECT_TRUE(sdrstreamd::soapy_driver_traits("uhd").timed_commands);
  EXPECT_TRUE(sdrstreamd::soapy_driver_traits("sdrstream_sim").device_barrier);
  EXPECT_FALSE(sdrstreamd::soapy_driver_traits("rtlsdr").chained_bursts);
  EXPECT_FALSE(sdrstreamd::soapy_driver_traits("rtlsdr").hardware_time);
  EXPECT_TRUE(sdrstreamd::soapy_driver_traits("bladerf").hardware_time);
  EXPECT_EQ(sdrstreamd::soapy_module("driver=uhd,type=b200", "b200"), "uhd");
  EXPECT_EQ(sdrstreamd::soapy_module("type=b200", "b200"), "b200");
  EXPECT_EQ(sdrstreamd::soapy_module("driver=,serial=1", "rtlsdr"), "rtlsdr");
}

TEST(SoapyOpen, MissingDriverThrows) {
  v1::RadioOpen o;
  o.set_driver_args("driver=sdrstream_none");
  EXPECT_THROW(sdrstreamd::open_soapy(o), std::exception);
}

TEST(SoapyOpen, FormatFromOpenOrNative) {
  auto native = SoapyDevice(open_msg("fmt-native"));
  EXPECT_EQ(native.rx_path()->streamer().format, v1::CS16);
  native.configure({}, std::nullopt);
  EXPECT_EQ(native.rx_path()->streamer().format, v1::CS16);
  EXPECT_EQ(native.rx_path()->streamer().channels, std::vector<uint32_t>{0});
  native.close();
  auto f32 = SoapyDevice(open_msg(
      "fmt-f32", "format: CF32\nchannels: [{channel: 1}, {channel: 0}, "
                 "{channel: 1, direction: TX}]"));
  f32.configure({}, std::nullopt);
  const auto st = f32.rx_path()->streamer();
  EXPECT_EQ(st.format, v1::CF32);
  EXPECT_EQ(st.channels, (std::vector<uint32_t>{0, 1}));
  EXPECT_EQ(st.mtu, 2040u);
  f32.close();
  f32.close();
}

TEST_F(SoapyDeviceTest, ConfigureReportsActualValues) {
  auto r = configure(R"(
clock_source: external
time_source: external
settings: {tone_offset: "150000"}
channels:
  - {channel: 0, freq: 915.2e6, rate: 1.0004e6, bandwidth: 100e3, gain: 20.3,
     antenna: RX2, freq_correction_ppm: 1.5, dc_offset_auto: true,
     iq_balance_auto: true}
  - {channel: 1, gains: {LNA: 10.2, VGA: 3.1}, agc: true}
  - {channel: 0, direction: TX, freq: 2.4e9, rate: 2e6, gain: 5}
)");
  ASSERT_EQ(r.state_size(), 3);
  const auto &a = r.state(0);
  EXPECT_EQ(a.direction(), v1::RX);
  EXPECT_DOUBLE_EQ(a.freq(), 915.2e6);
  EXPECT_DOUBLE_EQ(a.rate(), 1e6);
  EXPECT_DOUBLE_EQ(a.bandwidth(), 200e3);
  EXPECT_DOUBLE_EQ(a.gain(), 20.5);
  EXPECT_DOUBLE_EQ(a.gains().at("LNA"), 20.5);
  EXPECT_EQ(a.antenna(), "RX2");
  EXPECT_FALSE(a.agc());
  const auto &b = r.state(1);
  EXPECT_DOUBLE_EQ(b.gains().at("LNA"), 10.0);
  EXPECT_DOUBLE_EQ(b.gains().at("VGA"), 3.0);
  EXPECT_DOUBLE_EQ(b.gain(), 13.0);
  EXPECT_TRUE(b.agc());
  EXPECT_EQ(r.state(2).direction(), v1::TX);
  EXPECT_DOUBLE_EQ(r.state(2).freq(), 2.4e9);
  EXPECT_DOUBLE_EQ(r.master_clock_rate(), 32e6);

  const auto info = dev_->info();
  EXPECT_EQ(info.state(0).antenna(), "RX2");

  r = configure("channels: [{channel: 0, freq: 100e6}]",
                DeviceTime{1000000, false});
  EXPECT_DOUBLE_EQ(r.state(0).freq(), 100e6);
  EXPECT_EQ(code_of([&] {
              configure("channels: [{channel: 0, freq: 1e8}]",
                        DeviceTime{0, true});
            }),
            v1::Error::UNSUPPORTED);
  EXPECT_EQ(code_of([&] { configure("channels: [{channel: 7}]"); }),
            v1::Error::INVALID_ARGUMENT);
  EXPECT_EQ(code_of([&] { configure("format: CU8"); }),
            v1::Error::INVALID_ARGUMENT);
  r = configure("format: CF32");
  EXPECT_EQ(dev_->rx_path()->streamer().format, v1::CF32);
  ASSERT_EQ(r.state_size(), 1);
  EXPECT_EQ(r.state(0).channel(), 0u);
}

TEST_F(SoapyDeviceTest, InfoAndCapabilities) {
  const auto caps = dev_->capabilities();
  EXPECT_TRUE(caps.hardware_time());
  EXPECT_TRUE(caps.timed_commands());
  EXPECT_TRUE(caps.timed_streams());
  EXPECT_TRUE(caps.chained_bursts());
  EXPECT_TRUE(caps.device_barrier());
  EXPECT_TRUE(caps.registers());
  EXPECT_TRUE(caps.gpio());
  EXPECT_TRUE(caps.sensors());
  EXPECT_FALSE(caps.pps());
  EXPECT_FALSE(caps.property_tree());

  const auto info = dev_->info();
  EXPECT_EQ(info.driver(), "sdrstream_sim");
  EXPECT_EQ(info.hardware_key(), "sim");
  EXPECT_EQ(info.hardware_info().at("serial"), "dev-InfoAndCapabilities");
  ASSERT_EQ(info.channels_size(), 4);
  const auto &rx0 = info.channels(0);
  EXPECT_EQ(rx0.direction(), v1::RX);
  EXPECT_DOUBLE_EQ(rx0.freq_ranges(0).min(), 10e6);
  EXPECT_DOUBLE_EQ(rx0.rate_ranges(0).max(), 61.44e6);
  EXPECT_DOUBLE_EQ(rx0.bandwidth_ranges(0).min(), 200e3);
  EXPECT_DOUBLE_EQ(rx0.gain_range().max(), 70);
  EXPECT_DOUBLE_EQ(rx0.gain_elements().at("LNA").max(), 30);
  EXPECT_EQ(rx0.antennas_size(), 2);
  EXPECT_EQ(rx0.formats_size(), 3);
  EXPECT_EQ(rx0.native_format(), v1::CS16);
  EXPECT_DOUBLE_EQ(rx0.native_full_scale(), 32767);
  EXPECT_TRUE(rx0.has_agc());
  EXPECT_EQ(info.channels(2).direction(), v1::TX);
  EXPECT_EQ(info.state_size(), 4);
  EXPECT_DOUBLE_EQ(info.master_clock_rate(), 32e6);
  EXPECT_EQ(info.clock_sources_size(), 2);
  EXPECT_EQ(info.time_sources_size(), 2);
  EXPECT_EQ(info.sensors_size(), 2);
  EXPECT_EQ(info.gpio_banks(0), "MAIN");
  EXPECT_EQ(info.register_interfaces(0), "sim");
}

TEST_F(SoapyDeviceTest, TuneReportsRfAndDsp) {
  configure("channels: [{channel: 0, rate: 1e6}, {channel: 1, rate: 1e6}]");
  v1::Tune t;
  t.set_freq(915e6);
  t.set_lo_offset(100e3);
  auto r = dev_->tune(t, std::nullopt);
  ASSERT_EQ(r.results_size(), 1);
  EXPECT_EQ(r.results(0).channel(), 0u);
  EXPECT_DOUBLE_EQ(r.results(0).requested(), 915e6);
  EXPECT_DOUBLE_EQ(r.results(0).actual_rf(), 915.1e6);
  EXPECT_DOUBLE_EQ(r.results(0).actual_dsp(), -100e3);
  EXPECT_DOUBLE_EQ(r.results(0).centre(), 915e6);

  t.clear_lo_offset();
  t.add_channels(0);
  t.add_channels(1);
  t.set_freq(433.92e6);
  r = dev_->tune(t, DeviceTime{dev_->get_time("").device_time_ns(), false});
  ASSERT_EQ(r.results_size(), 2);
  EXPECT_DOUBLE_EQ(r.results(1).centre(), 433.92e6);
  EXPECT_DOUBLE_EQ(r.results(1).actual_dsp(), 0);

  v1::Tune tx;
  tx.set_direction(v1::TX);
  tx.set_freq(1e9);
  EXPECT_DOUBLE_EQ(dev_->tune(tx, std::nullopt).results(0).actual_rf(), 1e9);
  tx.add_channels(5);
  EXPECT_EQ(code_of([&] { dev_->tune(tx, std::nullopt); }),
            v1::Error::INVALID_ARGUMENT);
}

TEST_F(SoapyDeviceTest, TimeAndChannels) {
  v1::SetTime st;
  st.set_time_ns(5000000000LL);
  dev_->set_time(st);
  const auto t = dev_->get_time("");
  EXPECT_GE(t.device_time_ns(), 5000000000LL);
  EXPECT_LT(t.device_time_ns(), 6000000000LL);
  EXPECT_LE(t.host_before_ns(), t.host_after_ns());
  EXPECT_GE(dev_->readback_time().device_time_ns(), t.device_time_ns());
  st.set_at_next_pps(true);
  st.set_time_ns(0);
  dev_->set_time(st);
  st.set_at_next_pps(false);
  st.set_what("bogus");
  EXPECT_EQ(code_of([&] { dev_->set_time(st); }), v1::Error::UNSUPPORTED);
  EXPECT_EQ(code_of([&] { dev_->get_time("bogus"); }), v1::Error::UNSUPPORTED);

  configure("");
  v1::SetChannels sc;
  sc.add_channels(0);
  sc.add_channels(1);
  auto r = dev_->set_channels(sc);
  EXPECT_EQ(r.channels_size(), 2);
  EXPECT_EQ(r.max_packet_samples(), 2040u);
  EXPECT_EQ(r.side_effects(0), "rx_streamer_closed");
  EXPECT_EQ(dev_->rx_path()->streamer().channels.size(), 2u);

  v1::StreamCommand cmd;
  cmd.set_mode(v1::StreamCommand::START_CONTINUOUS);
  dev_->stream_command(cmd, std::nullopt);
  r = dev_->set_channels(sc);
  EXPECT_EQ(r.side_effects(1), "rx_restarted");
  cmd.set_mode(v1::StreamCommand::STOP);
  dev_->stream_command(cmd, std::nullopt);

  sc.set_direction(v1::TX);
  sc.clear_channels();
  sc.add_channels(1);
  EXPECT_EQ(dev_->set_channels(sc).max_packet_samples(), 2040u);
  EXPECT_EQ(dev_->set_channels(sc).side_effects(0), "tx_streamer_closed");
  sc.clear_channels();
  EXPECT_EQ(code_of([&] { dev_->set_channels(sc); }),
            v1::Error::INVALID_ARGUMENT);
  sc.add_channels(9);
  EXPECT_EQ(code_of([&] { dev_->set_channels(sc); }),
            v1::Error::INVALID_ARGUMENT);
}

TEST_F(SoapyDeviceTest, StreamCommandErrors) {
  v1::StreamCommand cmd;
  cmd.set_mode(v1::StreamCommand::START_CONTINUOUS);
  EXPECT_EQ(code_of([&] { dev_->stream_command(cmd, std::nullopt); }),
            v1::Error::FAILED_PRECONDITION);
  configure("");
  cmd.set_direction(v1::TX);
  EXPECT_EQ(code_of([&] { dev_->stream_command(cmd, std::nullopt); }),
            v1::Error::UNSUPPORTED);
  cmd.set_direction(v1::RX);
  cmd.set_mode(v1::StreamCommand::MODE_UNSPECIFIED);
  EXPECT_EQ(code_of([&] { dev_->stream_command(cmd, std::nullopt); }),
            v1::Error::INVALID_ARGUMENT);
  cmd.set_mode(v1::StreamCommand::NUM_SAMPS_AND_MORE);
  EXPECT_EQ(code_of([&] { dev_->stream_command(cmd, std::nullopt); }),
            v1::Error::INVALID_ARGUMENT);
  cmd.set_num_samples(100);
  dev_->stream_command(cmd, std::nullopt);
  cmd.set_mode(v1::StreamCommand::FINISH);
  dev_->stream_command(cmd, std::nullopt);
  cmd.set_mode(v1::StreamCommand::STOP);
  dev_->stream_command(cmd, DeviceTime{0, false});
  EXPECT_EQ(code_of([&] { dev_->stream_command(cmd, DeviceTime{0, true}); }),
            v1::Error::UNSUPPORTED);
}

TEST_F(SoapyDeviceTest, Settings) {
  auto r = dev_->driver_access(access("kind: SETTING, op: LIST"), std::nullopt);
  EXPECT_GE(r.names_size(), 10);
  r = dev_->driver_access(access("kind: SETTING, op: EXISTS, name: self_test"),
                          std::nullopt);
  EXPECT_TRUE(r.exists());
  r = dev_->driver_access(access("kind: SETTING, op: EXISTS, name: nope"),
                          std::nullopt);
  EXPECT_FALSE(r.exists());
  r = dev_->driver_access(access("kind: SETTING, name: self_test"),
                          std::nullopt);
  EXPECT_EQ(r.value().s(), "false");
  r = dev_->driver_access(
      access("kind: SETTING, op: SET, name: self_test, value: {b: true}"),
      DeviceTime{1, false});
  EXPECT_EQ(r.value().s(), "true");
  for (const auto *v : {"{i: 3}", "{u: 4}", "{s: '5'}"}) {
    r = dev_->driver_access(
        access(std::string("kind: SETTING, op: SET, name: overflow_every, "
                           "value: ") +
               v),
        std::nullopt);
    EXPECT_EQ(r.value().s().size(), 1u);
  }
  r = dev_->driver_access(
      access("kind: SETTING, op: SET, name: tone_offset, value: {d: 1.5e5}"),
      std::nullopt);
  EXPECT_EQ(r.value().s(), "150000.000000");
  EXPECT_EQ(code_of([&] {
              dev_->driver_access(access("kind: SETTING, op: SET, name: "
                                         "self_test, value: {raw: 'AA=='}"),
                                  std::nullopt);
            }),
            v1::Error::INVALID_ARGUMENT);
  EXPECT_EQ(code_of([&] {
              dev_->driver_access(access("kind: SETTING, name: nope"),
                                  std::nullopt);
            }),
            v1::Error::NOT_FOUND);
  r = dev_->driver_access(access("kind: SETTING, op: LIST, channel: 0"),
                          std::nullopt);
  EXPECT_EQ(r.names_size(), 0);
  EXPECT_EQ(code_of([&] {
              dev_->driver_access(access("kind: SETTING, name: x, channel: 0"),
                                  std::nullopt);
            }),
            v1::Error::NOT_FOUND);
  EXPECT_EQ(code_of([&] {
              dev_->driver_access(access("kind: SETTING, name: x, channel: 9"),
                                  std::nullopt);
            }),
            v1::Error::INVALID_ARGUMENT);
  EXPECT_EQ(code_of([&] {
              dev_->driver_access(access("kind: PROPERTY, name: /x"),
                                  std::nullopt);
            }),
            v1::Error::UNSUPPORTED);
  EXPECT_EQ(
      code_of([&] { dev_->driver_access(access("name: x"), std::nullopt); }),
      v1::Error::INVALID_ARGUMENT);
}

TEST_F(SoapyDeviceTest, RegistersGpioSensors) {
  auto r =
      dev_->driver_access(access("kind: REGISTER, op: LIST"), std::nullopt);
  EXPECT_EQ(r.names(0), "sim");
  EXPECT_TRUE(
      dev_->driver_access(access("kind: REGISTER, op: EXISTS, name: sim"),
                          std::nullopt)
          .exists());
  r = dev_->driver_access(access("kind: REGISTER, op: SET, name: sim, "
                                 "address: 4, value: {s: '0xff'}"),
                          std::nullopt);
  EXPECT_EQ(r.value().u(), 0xffu);
  r = dev_->driver_access(access("kind: REGISTER, op: SET, name: sim, "
                                 "address: 4, mask: 15, value: {u: 3}"),
                          DeviceTime{1, false});
  EXPECT_EQ(r.value().u(), 0xf3u);
  r = dev_->driver_access(access("kind: REGISTER, name: sim, address: 4"),
                          std::nullopt);
  EXPECT_EQ(r.value().u(), 0xf3u);
  for (const auto *v : {"{b: true}", "{i: 1}", "{d: 1.0}"}) {
    r = dev_->driver_access(
        access(std::string("kind: REGISTER, op: SET, name: sim, address: 1, "
                           "value: ") +
               v),
        std::nullopt);
    EXPECT_EQ(r.value().u(), 1u);
  }
  for (const auto *v : {"{s: zz}", "{raw: 'AA=='}"}) {
    EXPECT_EQ(code_of([&] {
                dev_->driver_access(
                    access(std::string("kind: REGISTER, op: SET, name: sim, "
                                       "value: ") +
                           v),
                    std::nullopt);
              }),
              v1::Error::INVALID_ARGUMENT);
  }
  EXPECT_EQ(code_of([&] {
              dev_->driver_access(access("kind: REGISTER, name: other"),
                                  std::nullopt);
            }),
            v1::Error::NOT_FOUND);

  r = dev_->driver_access(access("kind: GPIO, op: LIST"), std::nullopt);
  EXPECT_EQ(r.names(0), "MAIN");
  EXPECT_FALSE(dev_->driver_access(access("kind: GPIO, op: EXISTS, name: AUX"),
                                   std::nullopt)
                   .exists());
  r = dev_->driver_access(
      access("kind: GPIO, op: SET, name: MAIN, value: {u: 5}"), std::nullopt);
  EXPECT_EQ(r.value().u(), 5u);
  r = dev_->driver_access(
      access("kind: GPIO, op: SET, name: MAIN, mask: 2, value: {u: 2}"),
      std::nullopt);
  EXPECT_EQ(r.value().u(), 7u);
  EXPECT_EQ(dev_->driver_access(access("kind: GPIO, name: MAIN"), std::nullopt)
                .value()
                .u(),
            7u);
  EXPECT_EQ(code_of([&] {
              dev_->driver_access(access("kind: GPIO, name: AUX"),
                                  std::nullopt);
            }),
            v1::Error::NOT_FOUND);

  r = dev_->driver_access(access("kind: SENSOR, op: LIST"), std::nullopt);
  EXPECT_EQ(r.names_size(), 2);
  r = dev_->driver_access(access("kind: SENSOR, name: temp"), std::nullopt);
  EXPECT_EQ(r.value().s(), "45.0");
  r = dev_->driver_access(access("kind: SENSOR, name: lo_locked, channel: 1"),
                          std::nullopt);
  EXPECT_EQ(r.value().s(), "true");
  EXPECT_TRUE(
      dev_->driver_access(access("kind: SENSOR, op: EXISTS, name: temp"),
                          std::nullopt)
          .exists());
  EXPECT_EQ(code_of([&] {
              dev_->driver_access(access("kind: SENSOR, op: SET, name: temp"),
                                  std::nullopt);
            }),
            v1::Error::INVALID_ARGUMENT);
  EXPECT_EQ(code_of([&] {
              dev_->driver_access(access("kind: SENSOR, name: volts"),
                                  std::nullopt);
            }),
            v1::Error::NOT_FOUND);
}

} // namespace
