#include "fake_usrp.hpp"
#include "rx_util.hpp"
#include "sdrstreamd/core.hpp"
#include "sdrstreamd/uhd_device.hpp"
#include "sim_signal.hpp"
#include "test_util.hpp"

#include <gtest/gtest.h>

#include <deque>
#include <memory>

using namespace sdrstream::test;
namespace sim = sdrstream::sim;
namespace wire = sdrstream::wire;
using sdrstreamd::CommandError;
using sdrstreamd::DeviceTime;
using sdrstreamd::UhdDevice;

namespace {

constexpr double kRate = 1e6;
using St = FakeUsrpState;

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

// A message from YAML: a block mapping, or one line of flow mapping entries.
template <typename M> M msg(const std::string &yaml) {
  M m;
  const bool line = yaml.find('\n') == std::string::npos &&
                    (yaml.empty() || yaml.front() != '{');
  sdrstream::yaml_text_to_message(line ? "{" + yaml + "}" : yaml, m);
  return m;
}

size_t count_prefix(const std::vector<std::string> &calls,
                    const std::string &prefix) {
  return static_cast<size_t>(
      std::count_if(calls.begin(), calls.end(),
                    [&](const auto &c) { return c.rfind(prefix, 0) == 0; }));
}

int index_prefix(const std::vector<std::string> &calls,
                 const std::string &prefix, int from = 0) {
  for (size_t i = static_cast<size_t>(from); i < calls.size(); ++i) {
    if (calls[i].rfind(prefix, 0) == 0) {
      return static_cast<int>(i);
    }
  }
  return -1;
}

class UhdDeviceTest : public ::testing::Test {
protected:
  void SetUp() override { open(); }
  void TearDown() override {
    if (dev_) {
      dev_->close();
    }
  }

  void open(const std::string &yaml = "") {
    if (dev_) {
      dev_->close();
    }
    dev_ = std::make_unique<UhdDevice>(msg<v1::RadioOpen>(yaml),
                                       std::make_unique<FakeUsrp>(st_));
  }

  v1::ConfigureReply configure(const std::string &yaml,
                               const sdrstreamd::At &at = std::nullopt) {
    return dev_->configure(msg<v1::RadioConfigure>(yaml), at);
  }

  std::shared_ptr<St> st_ = std::make_shared<St>();
  std::unique_ptr<UhdDevice> dev_;
};

TEST(UhdNames, FormatsAndArgs) {
  EXPECT_EQ(sdrstreamd::uhd_format(v1::CF32), "fc32");
  EXPECT_EQ(sdrstreamd::uhd_format(v1::CS16), "sc16");
  EXPECT_EQ(sdrstreamd::uhd_format(v1::CS8), "sc8");
  EXPECT_EQ(sdrstreamd::uhd_format(v1::CU8), "");
  EXPECT_EQ(sdrstreamd::uhd_device_args("type=b200,backend=UHD,serial=1"),
            "type=b200,serial=1");
  EXPECT_EQ(sdrstreamd::uhd_device_args("addr=192.168.10.2"),
            "addr=192.168.10.2");
  EXPECT_EQ(sdrstreamd::uhd_device_args(""), "");
}

TEST(UhdOpen, NoDeviceIsNotFound) {
  v1::RadioOpen o;
  o.set_driver_args("type=sdrstream_none,backend=UHD");
  EXPECT_EQ(code_of([&] { sdrstreamd::open_uhd(o); }), v1::Error::NOT_FOUND);
}

TEST(UhdOpen, HostFormatMustBeOneUhdStreams) {
  auto st = std::make_shared<St>();
  EXPECT_EQ(code_of([&] {
              UhdDevice(msg<v1::RadioOpen>("format: CU8"),
                        std::make_unique<FakeUsrp>(st));
            }),
            v1::Error::INVALID_ARGUMENT);
  UhdDevice dev(msg<v1::RadioOpen>("format: CF32"),
                std::make_unique<FakeUsrp>(st));
  dev.configure({}, std::nullopt);
  EXPECT_TRUE(st->called("get_rx_stream fc32/sc16 1"));
  EXPECT_EQ(dev.rx_path()->streamer().format, v1::CF32);
  dev.close();
  dev.close();
  EXPECT_EQ(code_of([&] { dev.get_time(""); }), v1::Error::FAILED_PRECONDITION);
}

TEST_F(UhdDeviceTest, InfoAndCapabilities) {
  const auto info = dev_->info();
  EXPECT_EQ(info.driver(), "uhd");
  EXPECT_EQ(info.hardware_key(), "X310");
  EXPECT_EQ(info.hardware_info().at("mboard_id"), "X310");
  const auto &c = info.capabilities();
  EXPECT_TRUE(c.hardware_time());
  EXPECT_TRUE(c.timed_commands());
  EXPECT_TRUE(c.timed_streams());
  EXPECT_TRUE(c.chained_bursts());
  EXPECT_TRUE(c.pps());
  EXPECT_TRUE(c.property_tree());
  EXPECT_TRUE(c.gpio());
  EXPECT_TRUE(c.sensors());
  EXPECT_TRUE(c.device_barrier());
  EXPECT_FALSE(c.registers());
  ASSERT_EQ(info.channels_size(), 4);
  const auto &rx0 = info.channels(0);
  EXPECT_EQ(rx0.direction(), v1::RX);
  EXPECT_DOUBLE_EQ(rx0.freq_ranges(0).min(), 70e6);
  EXPECT_DOUBLE_EQ(rx0.freq_ranges(0).max(), 6e9);
  EXPECT_DOUBLE_EQ(rx0.rate_ranges(0).max(), 32e6);
  EXPECT_DOUBLE_EQ(rx0.bandwidth_ranges(0).step(), 100e3);
  EXPECT_DOUBLE_EQ(rx0.gain_range().max(), 76);
  EXPECT_DOUBLE_EQ(rx0.gain_elements().at("LNA").max(), 30);
  EXPECT_DOUBLE_EQ(rx0.gain_elements().at("PGA").step(), 0.5);
  EXPECT_EQ(rx0.antennas_size(), 2);
  EXPECT_EQ(rx0.formats_size(), 3);
  EXPECT_EQ(rx0.native_format(), v1::CS16);
  EXPECT_DOUBLE_EQ(rx0.native_full_scale(), 32768);
  EXPECT_EQ(info.channels(2).direction(), v1::TX);
  EXPECT_EQ(info.channels(2).bandwidth_ranges_size(), 0);
  EXPECT_EQ(info.state(2).bandwidth(), 0.0);
  EXPECT_DOUBLE_EQ(info.master_clock_rate(), 32e6);
  EXPECT_EQ(info.clock_sources_size(), 3);
  EXPECT_EQ(info.time_sources(2), "gpsdo");
  EXPECT_EQ(info.sensors_size(), 4);
  EXPECT_EQ(info.gpio_banks(0), "FP0");
  EXPECT_EQ(info.register_interfaces_size(), 0);
}

TEST_F(UhdDeviceTest, ConfigureReportsActualValues) {
  auto r = configure(R"(
clock_source: external
time_source: gpsdo
settings: {/mboards/0/eeprom/revision: "4"}
channels:
  - {channel: 0, freq: 915.1e6, rate: 1.0004e6, bandwidth: 1.23e6, gain: 40.3,
     antenna: TX/RX, freq_correction_ppm: 0, dc_offset_auto: true,
     iq_balance_auto: false, agc: true}
  - {channel: 1, gains: {LNA: 10.2, PGA: 3.1},
     settings: {/mboards/0/dboards/A/rx_frontends/0/self_test: "false"}}
  - {channel: 0, direction: TX, freq: 2.4e9, rate: 2e6, gain: 5}
)");
  ASSERT_EQ(r.state_size(), 3);
  const auto &a = r.state(0);
  EXPECT_DOUBLE_EQ(a.freq(), 915.1e6);
  EXPECT_DOUBLE_EQ(a.rate(), 1e6);
  EXPECT_DOUBLE_EQ(a.bandwidth(), 1.2e6);
  EXPECT_DOUBLE_EQ(a.gain(), 40.5);
  EXPECT_DOUBLE_EQ(a.gains().at("LNA"), 30);
  EXPECT_EQ(a.antenna(), "TX/RX");
  EXPECT_TRUE(a.agc());
  EXPECT_DOUBLE_EQ(r.state(1).gains().at("LNA"), 10);
  EXPECT_DOUBLE_EQ(r.state(1).gains().at("PGA"), 3);
  EXPECT_FALSE(r.state(1).agc());
  EXPECT_EQ(r.state(2).direction(), v1::TX);
  EXPECT_DOUBLE_EQ(r.state(2).freq(), 2.4e9);
  EXPECT_DOUBLE_EQ(r.master_clock_rate(), 32e6);
  EXPECT_EQ(std::get<int>(st_->tree.at("/mboards/0/eeprom/revision")), 4);
  const auto calls = st_->snapshot();
  for (const auto *c :
       {"set_clock_source external", "set_time_source gpsdo", "set_rx_agc 0 1",
        "set_rx_dc_offset 0 1", "set_rx_iq_balance 0 0", "set_gain rx1 LNA",
        "set_gain tx0 ", "get_rx_stream sc16/sc16 1"}) {
    EXPECT_EQ(count_prefix(calls, c), 1u) << c;
  }

  r = configure("{}");
  ASSERT_EQ(r.state_size(), 1);
  EXPECT_EQ(r.state(0).channel(), 0u);
  EXPECT_EQ(count_prefix(st_->snapshot(), "get_rx_stream"), 1u);
}

TEST_F(UhdDeviceTest, ConfigureRefusals) {
  for (const auto *bad : {"format: CU8", "settings: {gain_mode: fast}",
                          "channels: [{channel: 2}]",
                          "channels: [{channel: 0, settings: {x: y}}]"}) {
    EXPECT_EQ(code_of([&] { configure(bad); }), v1::Error::INVALID_ARGUMENT)
        << bad;
  }
  for (const auto *bad :
       {"channels: [{channel: 0, freq_correction_ppm: 1.5}]",
        "channels: [{channel: 0, direction: TX, agc: true}]",
        "channels: [{channel: 0, direction: TX, dc_offset_auto: true}]",
        "channels: [{channel: 0, direction: TX, iq_balance_auto: true}]"}) {
    EXPECT_EQ(code_of([&] { configure(bad); }), v1::Error::UNSUPPORTED) << bad;
  }
  EXPECT_EQ(count_prefix(st_->snapshot(), "set_"), 0u);
  EXPECT_EQ(code_of([&] { configure("settings: {/nope: '1'}"); }),
            v1::Error::NOT_FOUND);
}

TEST_F(UhdDeviceTest, TimedConfigureAndFormatChange) {
  configure("{}");
  configure("channels: [{channel: 0, freq: 101e6}]", DeviceTime{5000, false});
  EXPECT_TRUE(st_->called("set_freq rx0 101000000 rf=101000000 @5000"));
  st_->last_pps_ns = 7000000000;
  configure("channels: [{channel: 0, gain: 3}]", DeviceTime{0, true});
  EXPECT_TRUE(st_->called("set_gain rx0  @8000000000"));
  EXPECT_FALSE(st_->command_ns);

  const auto r = configure("format: CS8");
  EXPECT_EQ(r.restarted_streams_size(), 0);
  EXPECT_TRUE(st_->called("get_rx_stream sc8/sc16 1"));
  EXPECT_EQ(dev_->rx_path()->streamer().format, v1::CS8);
  EXPECT_FALSE(st_->reopen_violation);
}

TEST_F(UhdDeviceTest, TuneReportsRfAndDsp) {
  configure("{}");
  auto r = dev_->tune(msg<v1::Tune>("freq: 433.92e6"), std::nullopt);
  ASSERT_EQ(r.results_size(), 1);
  auto t = r.results(0);
  EXPECT_EQ(t.channel(), 0u);
  EXPECT_DOUBLE_EQ(t.requested(), 433.92e6);
  EXPECT_DOUBLE_EQ(t.actual_rf(), 434e6);
  EXPECT_DOUBLE_EQ(t.actual_dsp(), 80e3);
  EXPECT_DOUBLE_EQ(t.centre(), 433.92e6);

  r = dev_->tune(msg<v1::Tune>("channels: [0, 1], freq: 1e9, lo_offset: 2e6, "
                               "args: {mode_n: integer}"),
                 DeviceTime{12345, false});
  ASSERT_EQ(r.results_size(), 2);
  EXPECT_DOUBLE_EQ(r.results(1).actual_rf(), 1.002e9);
  EXPECT_DOUBLE_EQ(r.results(1).actual_dsp(), 2e6);
  EXPECT_DOUBLE_EQ(r.results(1).centre(), 1e9);
  EXPECT_TRUE(
      st_->called("set_freq rx1 1000000000 rf=1002000000 args=mode_n=integer "
                  "@12345"));

  r = dev_->tune(msg<v1::Tune>("direction: TX, freq: 433.92e6"), std::nullopt);
  t = r.results(0);
  EXPECT_DOUBLE_EQ(t.actual_rf(), 434e6);
  EXPECT_DOUBLE_EQ(t.actual_dsp(), -80e3);
  EXPECT_DOUBLE_EQ(t.centre(), 433.92e6);

  EXPECT_EQ(code_of([&] {
              dev_->tune(msg<v1::Tune>("channels: [2], freq: 1e9"),
                         std::nullopt);
            }),
            v1::Error::INVALID_ARGUMENT);
}

TEST_F(UhdDeviceTest, StreamCommandsMapOneToOne) {
  configure("{}");
  using M = v1::StreamCommand;
  auto cmd = [&](const std::string &yaml, const sdrstreamd::At &at) {
    dev_->stream_command(msg<M>(yaml), at);
    std::lock_guard lock(st_->m);
    return st_->stream_cmds.back();
  };
  auto c = cmd("mode: START_CONTINUOUS", std::nullopt);
  EXPECT_EQ(c.stream_mode, uhd::stream_cmd_t::STREAM_MODE_START_CONTINUOUS);
  EXPECT_TRUE(c.stream_now);
  c = cmd("mode: STOP", std::nullopt);
  EXPECT_EQ(c.stream_mode, uhd::stream_cmd_t::STREAM_MODE_STOP_CONTINUOUS);
  c = cmd("mode: NUM_SAMPS_AND_MORE, num_samples: 100",
          DeviceTime{2000000000, false});
  EXPECT_EQ(c.stream_mode, uhd::stream_cmd_t::STREAM_MODE_NUM_SAMPS_AND_MORE);
  EXPECT_EQ(c.num_samps, 100u);
  EXPECT_FALSE(c.stream_now);
  EXPECT_EQ(fake_ns(c.time_spec), 2000000000);
  c = cmd("mode: NUM_SAMPS_AND_DONE, num_samples: 50", std::nullopt);
  EXPECT_EQ(c.stream_mode, uhd::stream_cmd_t::STREAM_MODE_NUM_SAMPS_AND_DONE);
  EXPECT_TRUE(c.stream_now);
  c = cmd("mode: FINISH", std::nullopt);
  EXPECT_EQ(c.stream_mode, uhd::stream_cmd_t::STREAM_MODE_STOP_CONTINUOUS);
  st_->last_pps_ns = 3000000000;
  c = cmd("mode: START_CONTINUOUS", DeviceTime{0, true});
  EXPECT_EQ(fake_ns(c.time_spec), 4000000000);

  for (const auto *bad : {"mode: MODE_UNSPECIFIED", "mode: NUM_SAMPS_AND_DONE",
                          "mode: NUM_SAMPS_AND_MORE"}) {
    EXPECT_EQ(code_of([&] { cmd(bad, std::nullopt); }),
              v1::Error::INVALID_ARGUMENT)
        << bad;
  }
  EXPECT_EQ(code_of([&] { cmd("direction: TX, mode: STOP", std::nullopt); }),
            v1::Error::UNSUPPORTED);
}

TEST_F(UhdDeviceTest, FinishIssuesNothingOnRfnocRadios) {
  st_->rfnoc = true;
  open();
  configure("{}");
  dev_->stream_command(
      msg<v1::StreamCommand>("mode: NUM_SAMPS_AND_MORE, num_samples: 10"),
      std::nullopt);
  dev_->stream_command(msg<v1::StreamCommand>("mode: FINISH"), std::nullopt);
  EXPECT_EQ(count_prefix(st_->snapshot(), "stream_cmd"), 1u);
  dev_->stream_command(msg<v1::StreamCommand>("mode: STOP"), std::nullopt);
  EXPECT_EQ(count_prefix(st_->snapshot(), "stream_cmd o"), 1u);
}

TEST_F(UhdDeviceTest, NoReceiveStreamerWithoutRxChannels) {
  st_->rx_channels = 0;
  open();
  configure("{}");
  EXPECT_EQ(code_of([&] {
              dev_->stream_command(msg<v1::StreamCommand>("mode: STOP"),
                                   std::nullopt);
            }),
            v1::Error::FAILED_PRECONDITION);
  EXPECT_FALSE(st_->called("get_rx_stream"));
  EXPECT_TRUE(dev_->capabilities().sensors());
  EXPECT_EQ(dev_->info().channels_size(), 2);
}

TEST_F(UhdDeviceTest, TwoChannelStartsAreTimed) {
  open("channels: [{channel: 0}, {channel: 1}]");
  configure("{}");
  EXPECT_TRUE(st_->called("get_rx_stream sc16/sc16 2"));
  const auto before = st_->device_now();
  dev_->stream_command(msg<v1::StreamCommand>("mode: NUM_SAMPS_AND_MORE, "
                                              "num_samples: 1000"),
                       std::nullopt);
  dev_->stream_command(msg<v1::StreamCommand>("mode: NUM_SAMPS_AND_DONE, "
                                              "num_samples: 500"),
                       std::nullopt);
  dev_->stream_command(msg<v1::StreamCommand>("mode: STOP"), std::nullopt);
  dev_->stream_command(msg<v1::StreamCommand>("mode: START_CONTINUOUS"),
                       DeviceTime{before + 500000000, false});
  std::vector<uhd::stream_cmd_t> cmds;
  {
    std::lock_guard lock(st_->m);
    cmds = st_->stream_cmds;
  }
  ASSERT_EQ(cmds.size(), 4u);
  EXPECT_FALSE(cmds[0].stream_now);
  const auto t0 = fake_ns(cmds[0].time_spec);
  EXPECT_GE(t0, before + UhdDevice::kMultiChannelLeadNs);
  EXPECT_LT(t0, before + 2 * UhdDevice::kMultiChannelLeadNs);
  EXPECT_FALSE(cmds[1].stream_now);
  EXPECT_EQ(fake_ns(cmds[1].time_spec), t0 + 1000000);
  EXPECT_TRUE(cmds[2].stream_now);
  EXPECT_EQ(fake_ns(cmds[3].time_spec), before + 500000000);
}

TEST_F(UhdDeviceTest, SetChannelsReleasesTheOldStreamerFirst) {
  configure("{}");
  dev_->stream_command(msg<v1::StreamCommand>("mode: START_CONTINUOUS"),
                       std::nullopt);
  auto r = dev_->set_channels(msg<v1::SetChannels>("channels: [0, 1]"));
  EXPECT_FALSE(st_->reopen_violation);
  EXPECT_EQ(st_->live_rx, 1);
  EXPECT_EQ(r.max_packet_samples(), 2000u);
  ASSERT_EQ(r.channels_size(), 2);
  EXPECT_EQ(std::vector<std::string>(r.side_effects().begin(),
                                     r.side_effects().end()),
            (std::vector<std::string>{"rx_streamer_closed", "rx_restarted"}));
  const auto calls = st_->snapshot();
  const auto stop = index_prefix(calls, "stream_cmd o n=0 now");
  const auto make = index_prefix(calls, "get_rx_stream sc16/sc16 2");
  ASSERT_GE(stop, 0);
  EXPECT_GT(make, stop);
  const auto restart = index_prefix(calls, "stream_cmd a n=0 at=", make);
  EXPECT_GT(restart, make);
  EXPECT_EQ(dev_->rx_path()->streamer().channels,
            (std::vector<uint32_t>{0, 1}));

  r = dev_->set_channels(msg<v1::SetChannels>("direction: TX, channels: [1]"));
  EXPECT_EQ(r.max_packet_samples(), 2000u);
  EXPECT_EQ(r.side_effects_size(), 0);
  r = dev_->set_channels(msg<v1::SetChannels>("direction: TX, channels: [0]"));
  EXPECT_EQ(r.side_effects(0), "tx_streamer_closed");
  EXPECT_EQ(st_->live_tx, 1);
  EXPECT_EQ(code_of([&] { dev_->set_channels({}); }),
            v1::Error::INVALID_ARGUMENT);
  EXPECT_EQ(code_of([&] {
              dev_->set_channels(msg<v1::SetChannels>("channels: [3]"));
            }),
            v1::Error::INVALID_ARGUMENT);
  EXPECT_EQ(code_of([&] {
              dev_->set_channels(
                  msg<v1::SetChannels>("direction: TX, channels: [3]"));
            }),
            v1::Error::INVALID_ARGUMENT);
}

TEST_F(UhdDeviceTest, B2xxStreamerSetupRewritesTheDeviceTime) {
  st_->mboard = "B210";
  open();
  configure("{}");
  const auto r = dev_->set_channels(msg<v1::SetChannels>("channels: [0]"));
  EXPECT_EQ(std::vector<std::string>(r.side_effects().begin(),
                                     r.side_effects().end()),
            (std::vector<std::string>{"rx_streamer_closed",
                                      "device_time_rewritten"}));
}

TEST_F(UhdDeviceTest, TimeReadAndSet) {
  const auto t = dev_->get_time("");
  EXPECT_LE(t.host_before_ns(), t.host_after_ns());
  EXPECT_NEAR(static_cast<double>(t.device_time_ns()),
              static_cast<double>(t.host_before_ns() + st_->offset_ns), 1e8);
  EXPECT_GT(dev_->get_time("now").device_time_ns(), 0);
  st_->last_pps_ns = 41000000000;
  EXPECT_EQ(dev_->get_time("PPS").device_time_ns(), 41000000000);
  EXPECT_EQ(code_of([&] { dev_->get_time("gps"); }), v1::Error::UNSUPPORTED);

  dev_->set_time(msg<v1::SetTime>("time_ns: 5000000000"));
  EXPECT_NEAR(static_cast<double>(dev_->get_time("").device_time_ns()), 5e9,
              1e8);
  dev_->set_time(msg<v1::SetTime>("time_ns: -1500000000, what: now"));
  EXPECT_NEAR(static_cast<double>(dev_->get_time("").device_time_ns()), -1.5e9,
              1e8);
  dev_->set_time(msg<v1::SetTime>("time_ns: 7000000000, at_next_pps: true"));
  dev_->set_time(msg<v1::SetTime>("time_ns: 8000000000, what: PPS"));
  EXPECT_TRUE(st_->called("set_time_next_pps 7000000000"));
  EXPECT_TRUE(st_->called("set_time_next_pps 8000000000"));
  EXPECT_EQ(code_of([&] { dev_->set_time(msg<v1::SetTime>("what: gps")); }),
            v1::Error::UNSUPPORTED);

  const auto before = count_prefix(st_->snapshot(), "get_time_now");
  dev_->readback_time();
  EXPECT_EQ(count_prefix(st_->snapshot(), "get_time_now"), before + 1);
}

TEST_F(UhdDeviceTest, PropertyAccess) {
  auto da = [&](const std::string &yaml,
                const sdrstreamd::At &at = std::nullopt) {
    return dev_->driver_access(access("kind: PROPERTY, " + yaml), at);
  };
  auto r = da("op: LIST, name: /mboards/0");
  EXPECT_EQ(std::vector<std::string>(r.names().begin(), r.names().end()),
            (std::vector<std::string>{"dboards", "eeprom", "name", "tick_rate",
                                      "time"}));
  EXPECT_EQ(da("op: LIST").names(0), "mboards");
  EXPECT_TRUE(da("op: EXISTS, name: /mboards/0/name").exists());
  EXPECT_FALSE(da("op: EXISTS, name: /mboards/9").exists());
  EXPECT_EQ(da("name: /mboards/0/name").value().s(), "X310");
  EXPECT_DOUBLE_EQ(da("name: /mboards/0/tick_rate").value().d(), 32e6);
  EXPECT_EQ(da("name: /mboards/0/eeprom/revision").value().i(), 3);
  EXPECT_FALSE(da(std::string("name: ") + St::kSelfTest).value().b());

  EXPECT_TRUE(
      da(std::string("op: SET, value: {b: true}, name: ") + St::kSelfTest)
          .value()
          .b());
  for (const auto *v : {"{s: 'false'}", "{i: 0}", "{u: 0}", "{s: '0'}"}) {
    da(std::string("op: SET, value: ") + v + ", name: " + St::kSelfTest);
  }
  EXPECT_FALSE(std::get<bool>(st_->tree.at(St::kSelfTest)));
  da(std::string("op: SET, value: {s: '1'}, name: ") + St::kSelfTest);
  EXPECT_TRUE(std::get<bool>(st_->tree.at(St::kSelfTest)));
  for (const auto *v :
       {"{i: 5}", "{u: 6}", "{d: 7}", "{b: true}", "{s: '0x9'}"}) {
    da(std::string("op: SET, name: /mboards/0/eeprom/revision, value: ") + v);
  }
  EXPECT_EQ(std::get<int>(st_->tree.at("/mboards/0/eeprom/revision")), 9);
  for (const auto *v :
       {"{d: 1e6}", "{i: 2000000}", "{u: 3000000}", "{s: '4e6'}"}) {
    da(std::string("op: SET, name: /mboards/0/tick_rate, value: ") + v);
  }
  EXPECT_DOUBLE_EQ(std::get<double>(st_->tree.at("/mboards/0/tick_rate")), 4e6);
  EXPECT_EQ(da("op: SET, name: /mboards/0/name, value: {d: 1.5}").value().s(),
            "1.5");
  da("op: SET, name: /mboards/0/name, value: {s: N310}", DeviceTime{99, false});
  EXPECT_TRUE(st_->called("tree_set /mboards/0/name N310 @99"));

  const std::pair<const char *, const char *> invalid[] = {
      {St::kSelfTest, "{s: maybe}"},
      {St::kSelfTest, "{d: 1}"},
      {"/mboards/0/eeprom/revision", "{d: 1.5}"},
      {"/mboards/0/eeprom/revision", "{u: 9999999999}"},
      {"/mboards/0/eeprom/revision", "{i: 9999999999}"},
      {"/mboards/0/eeprom/revision", "{s: '12x'}"},
      {"/mboards/0/eeprom/revision", "{s: nope}"},
      {"/mboards/0/eeprom/revision", "{}"},
      {"/mboards/0/tick_rate", "{s: fast}"},
      {"/mboards/0/tick_rate", "{s: '1e6x'}"},
      {"/mboards/0/tick_rate", "{b: true}"},
      {"/mboards/0/name", "{c: {re: 1}}"},
  };
  for (const auto &[path, v] : invalid) {
    EXPECT_EQ(code_of([&] {
                da(std::string("op: SET, name: ") + path + ", value: " + v);
              }),
              v1::Error::INVALID_ARGUMENT)
        << path << " " << v;
  }
  EXPECT_EQ(code_of([&] { da(std::string("name: ") + St::kTimeNow); }),
            v1::Error::INVALID_ARGUMENT);
  EXPECT_EQ(code_of([&] { da("name: /nope"); }), v1::Error::NOT_FOUND);
  EXPECT_EQ(code_of([&] { da("op: LIST, name: /nope"); }),
            v1::Error::NOT_FOUND);
}

TEST_F(UhdDeviceTest, GpioSensorsAndUnsupportedKinds) {
  auto da = [&](const std::string &yaml,
                const sdrstreamd::At &at = std::nullopt) {
    return dev_->driver_access(access(yaml), at);
  };
  EXPECT_EQ(da("kind: GPIO, op: LIST").names(0), "FP0");
  EXPECT_TRUE(da("kind: GPIO, op: EXISTS, name: FP0").exists());
  EXPECT_FALSE(da("kind: GPIO, op: EXISTS, name: FP1/OUT").exists());
  EXPECT_EQ(da("kind: GPIO, op: SET, name: FP0/OUT, value: {u: 255}, "
               "mask: 15")
                .value()
                .u(),
            0x0fu);
  EXPECT_EQ(da("kind: GPIO, op: SET, name: FP0/OUT, value: {u: 48}",
               DeviceTime{77, false})
                .value()
                .u(),
            0x30u);
  EXPECT_TRUE(st_->called("set_gpio_attr FP0/OUT 48 4294967295 @77"));
  EXPECT_EQ(da("kind: GPIO, name: FP0/OUT").value().u(), 0x30u);
  for (const auto *bad : {"name: FP0", "name: FP0/", "op: SET, name: FP0"}) {
    EXPECT_EQ(code_of([&] { da(std::string("kind: GPIO, ") + bad); }),
              v1::Error::INVALID_ARGUMENT)
        << bad;
  }
  EXPECT_EQ(code_of([&] { da("kind: GPIO, name: FP1/OUT"); }),
            v1::Error::NOT_FOUND);

  EXPECT_EQ(da("kind: SENSOR, op: LIST").names_size(), 4);
  EXPECT_TRUE(da("kind: SENSOR, name: ref_locked").value().b());
  EXPECT_DOUBLE_EQ(da("kind: SENSOR, name: temp").value().d(), 42.5);
  EXPECT_EQ(da("kind: SENSOR, name: count").value().i(), 7);
  EXPECT_EQ(da("kind: SENSOR, name: label").value().s(), "fake");
  EXPECT_TRUE(da("kind: SENSOR, op: EXISTS, name: temp").exists());
  EXPECT_EQ(da("kind: SENSOR, op: LIST, channel: 1").names(0), "lo_locked");
  EXPECT_TRUE(da("kind: SENSOR, channel: 0, name: lo_locked").value().b());
  EXPECT_FALSE(da("kind: SENSOR, channel: 1, direction: TX, name: lo_locked")
                   .value()
                   .b());
  EXPECT_EQ(code_of([&] { da("kind: SENSOR, op: SET, name: temp"); }),
            v1::Error::INVALID_ARGUMENT);
  EXPECT_EQ(code_of([&] { da("kind: SENSOR, name: nope"); }),
            v1::Error::NOT_FOUND);
  EXPECT_EQ(code_of([&] { da("kind: SENSOR, channel: 5, name: lo_locked"); }),
            v1::Error::INVALID_ARGUMENT);

  EXPECT_EQ(code_of([&] { da("kind: SETTING, name: x"); }),
            v1::Error::UNSUPPORTED);
  EXPECT_EQ(code_of([&] { da("kind: REGISTER, name: x"); }),
            v1::Error::UNSUPPORTED);
  EXPECT_EQ(code_of([&] { da("name: x"); }), v1::Error::INVALID_ARGUMENT);
}

// The UHD backend behind a Core, with a fake radio, read through ZeroMQ.
class UhdRxTest : public ::testing::Test {
protected:
  void SetUp() override {
    sdrstreamd::CoreOptions o;
    o.status_interval = std::chrono::milliseconds(0);
    o.backends.add(v1::UHD, [st = st_](const v1::RadioOpen &open) {
      return std::make_unique<UhdDevice>(open, std::make_unique<FakeUsrp>(st));
    });
    core_ = std::make_unique<sdrstreamd::Core>(std::move(o));
    s_ = core_->open_session("test", c_.sink());
  }
  void TearDown() override { core_.reset(); }

  v1::Reply call(const std::string &yaml) {
    auto req = R(yaml);
    req.set_id(++next_id_);
    core_->submit(s_, req);
    return c_.reply(req.id());
  }

  void open(const std::string &fields) {
    const auto r =
        call("radio_open: {radio_id: r, backend: UHD, " + fields + "}");
    ASSERT_TRUE(r.has_configure()) << r.DebugString();
  }

  v1::StreamCreateReply create(const std::string &fields) {
    auto r = call("stream_create: {stream_id: s, radio_id: r, " + fields + "}");
    EXPECT_TRUE(r.has_stream_create()) << r.DebugString();
    EXPECT_TRUE(call("stream_start: {stream_id: s}").has_ok());
    return r.stream_create();
  }

  int64_t now() {
    return call("get_time: {radio_id: r}").time().device_time_ns();
  }

  std::shared_ptr<St> st_ = std::make_shared<St>();
  Collector c_;
  std::unique_ptr<sdrstreamd::Core> core_;
  sdrstreamd::SessionPtr s_;
  uint64_t next_id_ = 0;
};

int64_t index_of(const wire::Tag &rx_time) {
  return sim::sampleIndexAt(wire::time_ns(rx_time.value), kRate);
}

std::string error_kind(const wire::Tag &t) {
  return t.value.dict().items().at("kind").s();
}

size_t tone_mismatches(const std::string &buf, size_t count, int64_t n0,
                       size_t channel = 0, size_t stride = 1) {
  size_t bad = 0;
  for (size_t i = 0; i < count; ++i) {
    const auto want = sim::toneSample(channel, n0 + static_cast<int64_t>(i),
                                      kRate, St::kTone);
    bad += std::abs(wire_sample(v1::CS16, buf, i, stride, channel) - want) >
           tolerance(v1::CS16) * 1.5;
  }
  return bad;
}

TEST_F(UhdRxTest, ContinuousStreamCarriesTheDeviceTime) {
  open("channels: [{channel: 0, freq: 100e6, rate: 1e6}]");
  const auto cr = create("zmq: {socket: PUSH, tags: true}");
  EXPECT_EQ(cr.max_packet_samples(), 2000u);
  RxCollector rx(cr.endpoints(0), 4);
  ASSERT_TRUE(rx.wait_items(6000));
  const auto times = rx.tags("rx_time");
  ASSERT_EQ(times.size(), 1u);
  EXPECT_EQ(times[0].offset, 0u);
  const auto freq = rx.tags("rx_freq");
  ASSERT_FALSE(freq.empty());
  EXPECT_DOUBLE_EQ(freq[0].value.d(), 100e6);
  const auto data = rx.contiguous(0, 6000);
  ASSERT_TRUE(data);
  EXPECT_EQ(tone_mismatches(*data, 6000, index_of(times[0])), 0u);
  EXPECT_TRUE(rx.tags("rx_error").empty());
}

TEST_F(UhdRxTest, TimedAndChainedBursts) {
  open("rx_mode: MANUAL, channels: [{channel: 0, rate: 1e6}]");
  const auto cr = create("zmq: {socket: PUSH, tags: true}");
  RxCollector rx(cr.endpoints(0), 4);
  const auto at = now() + 50000000;
  auto r = call("at: {clock: DEVICE, abs_ns: " + std::to_string(at) +
                "}\nstream_command: {radio_id: r, mode: NUM_SAMPS_AND_MORE, "
                "num_samples: 3000}");
  EXPECT_EQ(r.execution().mode(), v1::Execution::DEVICE_TIMED);
  call("stream_command: {radio_id: r, mode: NUM_SAMPS_AND_DONE, "
       "num_samples: 2000}");
  ASSERT_TRUE(rx.wait_items(5000));
  ASSERT_TRUE(rx.wait_tag("rx_eob"));
  const auto times = rx.tags("rx_time");
  ASSERT_EQ(times.size(), 1u);
  EXPECT_EQ(index_of(times[0]), sim::sampleIndexAt(at, kRate));
  EXPECT_EQ(rx.tags("rx_eob")[0].offset, 4999u);
  const auto data = rx.contiguous(0, 5000);
  ASSERT_TRUE(data);
  EXPECT_EQ(tone_mismatches(*data, 5000, index_of(times[0])), 0u);

  call("stream_command: {radio_id: r, mode: NUM_SAMPS_AND_MORE, "
       "num_samples: 1000}");
  call("stream_command: {radio_id: r, mode: FINISH}");
  ASSERT_TRUE(rx.wait_tag("rx_eob", 2));
  EXPECT_EQ(rx.tags("rx_eob")[1].offset, 5999u);
  EXPECT_TRUE(rx.tags("rx_error").empty());
}

TEST_F(UhdRxTest, ErrorsBecomeRxErrorTags) {
  open("rx_mode: MANUAL, channels: [{channel: 0, rate: 1e6}]");
  const auto cr = create("zmq: {socket: PUSH, tags: true}");
  RxCollector rx(cr.endpoints(0), 4);
  call("stream_command: {radio_id: r, mode: NUM_SAMPS_AND_MORE, "
       "num_samples: 2000}");
  ASSERT_TRUE(rx.wait_tag("rx_error"));
  EXPECT_EQ(error_kind(rx.tags("rx_error")[0]), "broken_chain");
  EXPECT_TRUE(c_.notice([](const v1::Notice &n) {
    return n.burst_error().kind() == v1::BurstError::BROKEN_CHAIN;
  }));

  const auto past = now() - 1000000;
  call("at: {clock: DEVICE, abs_ns: " + std::to_string(past) +
       "}\nstream_command: {radio_id: r, mode: NUM_SAMPS_AND_DONE, "
       "num_samples: 100}");
  ASSERT_TRUE(rx.wait_tag("rx_error", 2));
  const auto late = rx.tags("rx_error")[1];
  EXPECT_EQ(error_kind(late), "late");
  EXPECT_EQ(wire::time_ns(late.value.dict().items().at("time")), past);

  {
    std::lock_guard lock(st_->m);
    st_->inject = {uhd::rx_metadata_t::ERROR_CODE_OVERFLOW,
                   uhd::rx_metadata_t::ERROR_CODE_BAD_PACKET};
  }
  call("stream_command: {radio_id: r, mode: START_CONTINUOUS}");
  ASSERT_TRUE(rx.wait_tag("rx_error", 4));
  const auto errors = rx.tags("rx_error");
  EXPECT_EQ(error_kind(errors[2]), "overflow");
  EXPECT_EQ(error_kind(errors[3]), "other");
  EXPECT_TRUE(c_.notice([](const v1::Notice &n) {
    return n.burst_error().kind() == v1::BurstError::OTHER;
  }));
  ASSERT_TRUE(rx.wait(
      [](const auto &msgs) { return !msgs.empty() && msgs.back().n > 0; }));
  call("stream_command: {radio_id: r, mode: STOP}");
}

TEST_F(UhdRxTest, DeviceBarrierReadsTheTimeAfterTheCommand) {
  open("rx_mode: MANUAL, channels: [{channel: 0, rate: 1e6}]");
  const auto at = now() + 200000000;
  call("at: {clock: DEVICE, abs_ns: " + std::to_string(at) +
       "}\nstream_command: {radio_id: r, mode: NUM_SAMPS_AND_DONE, "
       "num_samples: 10}");
  const auto b = call("barrier: {radio_id: r, level: DEVICE}");
  ASSERT_TRUE(b.has_barrier()) << b.DebugString();
  EXPECT_EQ(b.barrier().reached(), v1::Barrier::DEVICE);
  EXPECT_LT(b.barrier().device_time_ns(), at);
  const auto calls = st_->snapshot();
  const auto cmd = index_prefix(calls, "stream_cmd d n=10 at=");
  ASSERT_GE(cmd, 0);
  EXPECT_GT(index_prefix(calls, "get_time_now", cmd), cmd);
}

TEST_F(UhdRxTest, PropertyRestoredAtSequenceEndAndSessionEnd) {
  open("channels: [{channel: 0}]");
  const std::string path = St::kSelfTest;
  auto r = call("sequence: {steps: [{driver_access: {radio_id: r, kind: "
                "PROPERTY, op: SET, name: '" +
                path +
                "', value: {b: true}, restore: SEQUENCE_END}}, {driver_access: "
                "{radio_id: r, kind: PROPERTY, name: '" +
                path + "'}}]}");
  ASSERT_TRUE(r.has_sequence()) << r.DebugString();
  EXPECT_TRUE(r.sequence().steps(1).driver_access().value().b());
  EXPECT_FALSE(std::get<bool>(st_->tree.at(path)));
  EXPECT_TRUE(st_->called("tree_set " + path + " 1"));
  EXPECT_TRUE(st_->called("tree_set " + path + " 0"));

  r = call("driver_access: {radio_id: r, kind: PROPERTY, op: SET, name: "
           "/mboards/0/eeprom/revision, value: {i: 8}, restore: SESSION_END}");
  ASSERT_TRUE(r.has_driver_access()) << r.DebugString();
  EXPECT_EQ(std::get<int>(st_->tree.at("/mboards/0/eeprom/revision")), 8);
  core_->end_session(s_);
  EXPECT_EQ(std::get<int>(st_->tree.at("/mboards/0/eeprom/revision")), 3);
}

TEST_F(UhdRxTest, TwoChannelAutoStartIsAligned) {
  open("channels: [{channel: 0, rate: 1e6}, {channel: 1, rate: 1e6}]");
  const auto cr =
      create("channels: [0, 1], layout: INTERLEAVED, zmq: {socket: PUSH, "
             "tags: true}");
  RxCollector rx(cr.endpoints(0), cr.item_size());
  ASSERT_TRUE(rx.wait_items(4000));
  const auto times = rx.tags("rx_time");
  ASSERT_EQ(times.size(), 1u);
  const auto n0 = index_of(times[0]);
  const auto data = rx.contiguous(0, 4000);
  ASSERT_TRUE(data);
  EXPECT_EQ(tone_mismatches(*data, 4000, n0, 0, 2), 0u);
  EXPECT_EQ(tone_mismatches(*data, 4000, n0, 1, 2), 0u);
  std::lock_guard lock(st_->m);
  EXPECT_FALSE(st_->reopen_violation);
  EXPECT_TRUE(std::none_of(
      st_->stream_cmds.begin(), st_->stream_cmds.end(), [](const auto &c) {
        return c.stream_now &&
               c.stream_mode != uhd::stream_cmd_t::STREAM_MODE_STOP_CONTINUOUS;
      }));
}

// The design's synchronized two-channel start with a self-test skew check,
// through the property tree.
TEST_F(UhdRxTest, SynchronizedTwoChannelSelfTest) {
  constexpr int64_t kLead = 50000000;
  constexpr size_t kBurst = 4096;
  st_->skew = 3;
  const std::string path = St::kSelfTest;
  open("rx_mode: MANUAL, channels: [{channel: 0, rate: 1e6}, {channel: 1, "
       "rate: 1e6}]");
  auto r = call("driver_access: {radio_id: r, kind: PROPERTY, op: EXISTS, "
                "name: '" +
                path + "'}");
  ASSERT_TRUE(r.driver_access().exists());
  r = call("set_channels: {radio_id: r, channels: [0, 1]}");
  ASSERT_TRUE(r.has_set_channels()) << r.DebugString();
  EXPECT_FALSE(st_->reopen_violation);
  const auto cr = create("channels: [0, 1], layout: INTERLEAVED, zmq: "
                         "{socket: PUSH, tags: true}");
  RxCollector rx(cr.endpoints(0), cr.item_size());

  const auto seq = call(
      "sequence: {steps: [\n"
      " {driver_access: {radio_id: r, kind: PROPERTY, op: SET, name: '" +
      path +
      "', value: {b: true}, restore: SEQUENCE_END}},\n"
      " {get_time: {radio_id: r}},\n"
      " {at: {clock: DEVICE, rel_ns: " +
      std::to_string(kLead) +
      "}, stream_command: {radio_id: r, mode: NUM_SAMPS_AND_DONE, "
      "num_samples: " +
      std::to_string(kBurst) +
      "}},\n"
      " {barrier: {radio_id: r, level: DEVICE}},\n"
      " {at: {clock: DEVICE, rel_ns: 150000000}, get_time: {radio_id: r}}]}");
  ASSERT_TRUE(seq.has_sequence()) << seq.DebugString();
  ASSERT_EQ(seq.sequence().steps_size(), 5);
  const auto t_a = seq.sequence().steps(1).time().device_time_ns();
  EXPECT_EQ(seq.sequence().steps(2).execution().mode(),
            v1::Execution::DEVICE_TIMED);
  const auto &b = seq.sequence().steps(3).barrier();
  EXPECT_EQ(b.reached(), v1::Barrier::DEVICE);
  EXPECT_LT(b.device_time_ns(), t_a + kLead);

  ASSERT_TRUE(rx.wait_items(kBurst));
  ASSERT_TRUE(rx.wait_tag("rx_eob"));
  EXPECT_EQ(rx.tags("rx_eob")[0].offset, kBurst - 1);
  const auto times = rx.tags("rx_time");
  ASSERT_EQ(times.size(), 1u);
  EXPECT_GE(wire::time_ns(times[0].value), t_a + kLead);
  const auto n0 = index_of(times[0]);
  const auto data = rx.contiguous(0, kBurst);
  ASSERT_TRUE(data);
  size_t bad = 0;
  for (size_t i = 0; i < kBurst; ++i) {
    bad += std::abs(wire_sample(v1::CS16, *data, i, 2, 0) -
                    sim::selfTestSample(n0 + static_cast<int64_t>(i))) >
           tolerance(v1::CS16) * 1.5;
  }
  EXPECT_EQ(bad, 0u);

  int best = 0;
  double best_score = -1e300;
  for (int lag = -8; lag <= 8; ++lag) {
    double score = 0;
    for (size_t i = 16; i + 16 < kBurst; ++i) {
      score += wire_sample(v1::CS16, *data, i, 2, 0).real() *
               wire_sample(v1::CS16, *data, i + lag, 2, 1).real();
    }
    if (score > best_score) {
      best_score = score;
      best = lag;
    }
  }
  EXPECT_EQ(best, st_->skew);
  EXPECT_FALSE(
      call("driver_access: {radio_id: r, kind: PROPERTY, name: '" + path + "'}")
          .driver_access()
          .value()
          .b());
}

} // namespace
