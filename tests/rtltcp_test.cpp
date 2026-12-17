#include "fake_device.hpp"
#include "rtltcp_util.hpp"
#include "rx_util.hpp"
#include "sdrstreamd/core.hpp"
#include "sdrstreamd/soapy_device.hpp"
#include "sim_signal.hpp"
#include "test_util.hpp"

#include <gtest/gtest.h>

#include <memory>

using namespace sdrstream::test;
namespace sim = sdrstream::sim;
namespace wire = sdrstream::wire;
using sdrstreamd::SessionPtr;

namespace {

constexpr double kRate = 1e6;
constexpr double kTone = 100e3;
constexpr size_t kHeader = 12;
const std::string kOneChannel =
    "channels: [{channel: 0, freq: 100e6, rate: 1e6}]";
const std::string kRef = "wire_format: CU8, zmq: {socket: PUSH, tags: true}";

// Sample position (in items) of rtl's first count CU8 samples within ref,
// or -1.
int64_t locate(const std::string &rtl, const std::string &ref, size_t count) {
  const auto needle = rtl.substr(0, count * 2);
  for (size_t pos = ref.find(needle); pos != std::string::npos;
       pos = ref.find(needle, pos + 1)) {
    if (pos % 2 == 0) {
      return static_cast<int64_t>(pos / 2);
    }
  }
  return -1;
}

// A Soapy radio whose configure calls wait on a gate while armed.
class GatedDevice : public sdrstreamd::Device {
public:
  GatedDevice(std::unique_ptr<sdrstreamd::Device> inner,
              std::shared_ptr<Gate> gate,
              std::shared_ptr<std::atomic<bool>> armed)
      : inner_(std::move(inner)), gate_(std::move(gate)),
        armed_(std::move(armed)) {}

  v1::RadioInfoReply info() override { return inner_->info(); }
  v1::Capabilities capabilities() override { return inner_->capabilities(); }
  v1::ConfigureReply configure(const v1::RadioConfigure &cfg,
                               const sdrstreamd::At &at) override {
    if (armed_->exchange(false)) {
      gate_->wait();
    }
    return inner_->configure(cfg, at);
  }
  v1::TuneReply tune(const v1::Tune &t, const sdrstreamd::At &at) override {
    return inner_->tune(t, at);
  }
  void stream_command(const v1::StreamCommand &cmd,
                      const sdrstreamd::At &at) override {
    inner_->stream_command(cmd, at);
  }
  v1::SetChannelsReply set_channels(const v1::SetChannels &cmd) override {
    return inner_->set_channels(cmd);
  }
  v1::TimeReply get_time(const std::string &what) override {
    return inner_->get_time(what);
  }
  void set_time(const v1::SetTime &cmd) override { inner_->set_time(cmd); }
  v1::TimeReply readback_time() override { return inner_->readback_time(); }
  v1::DriverAccessReply driver_access(const v1::DriverAccess &cmd,
                                      const sdrstreamd::At &at) override {
    return inner_->driver_access(cmd, at);
  }
  sdrstreamd::RxPath *rx_path() override { return inner_->rx_path(); }
  void close() override { inner_->close(); }

private:
  std::unique_ptr<sdrstreamd::Device> inner_;
  std::shared_ptr<Gate> gate_;
  std::shared_ptr<std::atomic<bool>> armed_;
};

sdrstreamd::BackendRegistry
gated_backends(const std::shared_ptr<Gate> &gate,
               const std::shared_ptr<std::atomic<bool>> &armed) {
  sdrstreamd::BackendRegistry reg;
  reg.add(v1::SOAPY, [gate, armed](const v1::RadioOpen &open) {
    return std::make_unique<GatedDevice>(sdrstreamd::open_soapy(open), gate,
                                         armed);
  });
  return reg;
}

class RtlTcpTest : public ::testing::Test {
protected:
  void SetUp() override { make_core(std::chrono::milliseconds(0)); }
  void TearDown() override { core_.reset(); }

  void make_core(
      std::chrono::milliseconds status_interval,
      sdrstreamd::BackendRegistry backends = sdrstreamd::default_backends()) {
    core_.reset();
    sdrstreamd::CoreOptions o;
    o.status_interval = status_interval;
    o.backends = std::move(backends);
    core_ = std::make_unique<sdrstreamd::Core>(std::move(o));
    s_ = core_->open_session("test", c_.sink());
  }

  v1::Reply call(const std::string &yaml) {
    auto req = R(yaml);
    req.set_id(++next_id_);
    core_->submit(s_, req);
    return c_.reply(req.id());
  }

  void open(const std::string &fields = kOneChannel,
            const std::string &extra_args = "") {
    const auto *info = ::testing::UnitTest::GetInstance()->current_test_info();
    const auto r =
        call("radio_open: {radio_id: r, driver_args: "
             "'driver=sdrstream_sim,serial=rtl-" +
             std::string(info->name()) + extra_args + "', " + fields + "}");
    ASSERT_TRUE(r.has_configure()) << r.DebugString();
  }

  v1::StreamCreateReply create(const std::string &id,
                               const std::string &fields) {
    auto r = call("stream_create: {stream_id: " + id + ", radio_id: r, " +
                  fields + "}");
    EXPECT_TRUE(r.has_stream_create()) << r.DebugString();
    return r.stream_create();
  }

  uint16_t create_rtl(const std::string &id = "rtl",
                      const std::string &extra = "allow_control: true") {
    const auto cr =
        create(id, "rtltcp: {listen: '127.0.0.1:0'" +
                       (extra.empty() ? std::string() : ", " + extra) + "}");
    EXPECT_EQ(cr.item_size(), 2u);
    EXPECT_EQ(cr.endpoints_size(), 1);
    return cr.endpoints_size() ? endpoint_port(cr.endpoints(0)) : 0;
  }

  void start(const std::string &id) {
    EXPECT_TRUE(call("stream_start: {stream_id: " + id + "}").has_ok());
  }

  std::string setting(const std::string &name) {
    const auto r =
        call("driver_access: {radio_id: r, kind: SETTING, name: " + name + "}");
    return r.driver_access().value().s();
  }

  v1::ChannelState state() {
    const auto r = call("radio_info: {radio_id: r}");
    for (const auto &st : r.radio_info().state()) {
      if (st.channel() == 0 && st.direction() == v1::RX) {
        return st;
      }
    }
    ADD_FAILURE() << "no channel state";
    return {};
  }

  // Waits for the notice of the client's command result.
  bool command_notice(const RtlTcpTestClient &client, const std::string &text,
                      std::chrono::milliseconds timeout = kWait) {
    return c_
        .notice(
            [&](const v1::Notice &n) {
              return n.has_rtltcp_client() &&
                     n.rtltcp_client().peer() == client.peer() &&
                     n.rtltcp_client().command() == text;
            },
            timeout)
        .has_value();
  }

  v1::StreamStats stats(const std::string &id) {
    const auto st = core_->status();
    for (const auto &ss : st.streams()) {
      if (ss.stream_id() == id) {
        return ss.stats();
      }
    }
    ADD_FAILURE() << "no stream " << id;
    return {};
  }

  Collector c_;
  std::unique_ptr<sdrstreamd::Core> core_;
  SessionPtr s_;
  uint64_t next_id_ = 0;
};

TEST_F(RtlTcpTest, HeaderAndSamplesMatchTheSimulator) {
  open();
  const auto ref = create("ref", kRef);
  RxCollector rx(ref.endpoints(0), 2);
  const auto port = create_rtl("rtl", "");
  start("ref");
  start("rtl");
  RtlTcpTestClient client(port);
  EXPECT_TRUE(c_.notice([&](const v1::Notice &n) {
    return n.stream_id() == "rtl" && n.has_rtltcp_client() &&
           n.rtltcp_client().connected() &&
           n.rtltcp_client().peer() == client.peer() &&
           n.rtltcp_client().command().empty();
  }));
  ASSERT_TRUE(client.wait_bytes(kHeader + 2 * 20000));
  const auto data = client.data();
  EXPECT_EQ(data.substr(0, kHeader),
            std::string("RTL0\0\0\0\x05\0\0\0\x1d", kHeader));
  const auto samples = data.substr(kHeader, 2 * 20000);

  ASSERT_TRUE(rx.wait_items(150000));
  const auto times = rx.tags("rx_time");
  ASSERT_FALSE(times.empty());
  const auto first = rx.messages().front().offset;
  const auto ref_data = rx.contiguous(first, 150000);
  ASSERT_TRUE(ref_data);
  const auto pos = locate(samples, *ref_data, 1000);
  ASSERT_GE(pos, 0);
  ASSERT_LE(static_cast<size_t>(pos) + 20000, 150000u);
  EXPECT_EQ(samples, ref_data->substr(static_cast<size_t>(pos) * 2, 40000));
  const auto n0 = sim::sampleIndexAt(wire::time_ns(times[0].value), kRate) +
                  (static_cast<int64_t>(first) - times[0].offset) + pos;
  size_t bad = 0;
  for (size_t i = 0; i < 20000; ++i) {
    const auto want =
        sim::toneSample(0, n0 + static_cast<int64_t>(i), kRate, kTone);
    bad += std::abs(wire_sample(v1::CU8, samples, i) - want) >
           tolerance(v1::CU8) * 1.5;
  }
  EXPECT_EQ(bad, 0u);

  const auto st = stats("rtl");
  EXPECT_EQ(st.clients(), 1u);
  EXPECT_GE(st.items(), 20000u);
  EXPECT_GE(st.bytes(), kHeader + 40000);
}

TEST_F(RtlTcpTest, TwoClientsAndASlowOne) {
  open();
  const auto ref = create("ref", kRef);
  RxCollector rx(ref.endpoints(0), 2);
  const auto port = create_rtl("rtl", "");
  start("ref");
  start("rtl");
  RtlTcpTestClient fast(port);
  RtlTcpTestClient slow(port, 4096, true);
  ASSERT_TRUE(c_.notice([&](const v1::Notice &n) {
    return n.has_rtltcp_client() && n.rtltcp_client().peer() == slow.peer();
  }));
  EXPECT_EQ(stats("rtl").clients(), 2u);
  const auto deadline = std::chrono::steady_clock::now() + kWait;
  while (stats("rtl").dropped_messages() == 0 &&
         std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  EXPECT_GT(stats("rtl").dropped_messages(), 0u);
  const auto have = fast.data().size();
  ASSERT_TRUE(fast.wait_bytes(have + 2 * 100000));
  const auto samples = fast.data().substr(kHeader);
  const auto n = samples.size() / 2;

  const auto first = rx.messages().front().offset;
  ASSERT_TRUE(rx.wait_items(n + 200000));
  const auto ref_data = rx.contiguous(first, n + 200000);
  ASSERT_TRUE(ref_data);
  const auto pos = locate(samples, *ref_data, 1000);
  ASSERT_GE(pos, 0);
  EXPECT_TRUE(ref_data->compare(static_cast<size_t>(pos) * 2, n * 2, samples, 0,
                                n * 2) == 0);

  slow.resume();
  ASSERT_TRUE(slow.wait_bytes(kHeader + 1000));
  EXPECT_EQ(slow.data().substr(0, 4), "RTL0");
}

TEST_F(RtlTcpTest, CommandsDriveTheRadio) {
  open();
  const auto ref = create("ref", kRef);
  RxCollector rx(ref.endpoints(0), 2);
  const auto port = create_rtl();
  start("ref");
  start("rtl");
  RtlTcpTestClient client(port);
  ASSERT_TRUE(client.wait_bytes(kHeader));

  client.command(0x01, 433920000);
  ASSERT_TRUE(command_notice(client, "set_freq 433920000 applied"));
  EXPECT_DOUBLE_EQ(state().freq(), 433.92e6);
  ASSERT_TRUE(rx.wait([](const auto &msgs) {
    for (const auto &m : msgs) {
      for (const auto &t : m.tags) {
        if (t.key == "rx_freq" && t.value.d() == 433.92e6) {
          return true;
        }
      }
    }
    return false;
  }));

  client.command(0x02, 2000000);
  ASSERT_TRUE(command_notice(client, "set_sample_rate 2000000 applied"));
  EXPECT_DOUBLE_EQ(state().rate(), 2e6);
  ASSERT_TRUE(rx.wait([](const auto &msgs) {
    for (const auto &m : msgs) {
      for (const auto &t : m.tags) {
        if (t.key == "rx_rate" && t.value.d() == 2e6) {
          return true;
        }
      }
    }
    return false;
  }));

  client.command(0x03, 0);
  ASSERT_TRUE(command_notice(client, "set_gain_mode 0 applied"));
  EXPECT_TRUE(state().agc());
  client.command(0x03, 1);
  ASSERT_TRUE(command_notice(client, "set_gain_mode 1 applied"));
  EXPECT_FALSE(state().agc());

  client.command(0x04, 200);
  ASSERT_TRUE(command_notice(client, "set_gain 200 applied"));
  EXPECT_DOUBLE_EQ(state().gain(), 20.0);
  client.command(0x0d, 10);
  ASSERT_TRUE(command_notice(client, "set_gain_by_index 10 applied"));
  EXPECT_DOUBLE_EQ(state().gain(), 16.5);
  client.command(0x0d, 40);
  ASSERT_TRUE(command_notice(
      client, "set_gain_by_index 40 ignored: gain index out of range"));

  client.command(0x05, static_cast<uint32_t>(-3));
  ASSERT_TRUE(command_notice(client, "set_freq_correction 4294967293 applied"));

  client.command(0x06, (1u << 16) | 30u);
  ASSERT_TRUE(command_notice(
      client, "set_if_gain 65566 ignored: channel has no IF gain element"));
  client.command(0x07, 1);
  ASSERT_TRUE(command_notice(client, "set_test_mode 1 ignored: not supported"));
  client.command(0x08, 1);
  ASSERT_TRUE(command_notice(client, "set_agc_mode 1 applied"));
  EXPECT_EQ(setting("digital_agc"), "true");
  client.command(0x09, 2);
  ASSERT_TRUE(command_notice(client, "set_direct_sampling 2 applied"));
  EXPECT_EQ(setting("direct_samp"), "2");
  client.command(0x0a, 1);
  ASSERT_TRUE(command_notice(client, "set_offset_tuning 1 applied"));
  EXPECT_EQ(setting("offset_tune"), "true");
  client.command(0x0b, 28800000);
  ASSERT_TRUE(
      command_notice(client, "set_rtl_xtal 28800000 ignored: not supported"));
  client.command(0x0c, 28800000);
  ASSERT_TRUE(
      command_notice(client, "set_tuner_xtal 28800000 ignored: not supported"));
  client.command(0x0e, 1);
  ASSERT_TRUE(command_notice(client, "set_bias_tee 1 applied"));
  EXPECT_EQ(setting("biastee"), "true");
  client.command(0x77, 5);
  ASSERT_TRUE(
      command_notice(client, "command 0x77 5 ignored: unknown command"));
}

TEST_F(RtlTcpTest, BlogV4) {
  open("channels: [{channel: 0, freq: 1090e6, rate: 2.4e6}]",
       ",rx_channels=1,tx_channels=0,driver_key=RTLSDR,hardware_key=R828D,"
       "manufacturer=RTLSDRBlog,product=Blog V4,freq_range=24e6:1764e6,"
       "tune_range=0:1766e6");
  const auto info = call("radio_info: {radio_id: r}").radio_info();
  EXPECT_EQ(info.hardware_info().at("model"), "RTL-SDR Blog V4");
  ASSERT_EQ(info.channels_size(), 1);
  ASSERT_EQ(info.channels(0).freq_ranges_size(), 1);
  EXPECT_DOUBLE_EQ(info.channels(0).freq_ranges(0).min(), 500e3);
  EXPECT_DOUBLE_EQ(info.channels(0).freq_ranges(0).max(), 1766e6);

  const auto tuned = call("tune: {radio_id: r, freq: 7.1e6}");
  ASSERT_EQ(tuned.tune().results_size(), 1) << tuned.DebugString();
  EXPECT_DOUBLE_EQ(tuned.tune().results(0).centre(), 7.1e6);
  EXPECT_DOUBLE_EQ(state().freq(), 7.1e6);

  const auto port = create_rtl();
  start("rtl");
  RtlTcpTestClient client(port);
  ASSERT_TRUE(client.wait_bytes(kHeader));
  EXPECT_EQ(client.data().substr(0, kHeader),
            std::string("RTL0\0\0\0\x06\0\0\0\x1d", kHeader));
  client.command(0x01, 14200000);
  ASSERT_TRUE(command_notice(client, "set_freq 14200000 applied"));
  EXPECT_DOUBLE_EQ(state().freq(), 14.2e6);
  client.command(0x0e, 1);
  ASSERT_TRUE(command_notice(client, "set_bias_tee 1 applied"));
  EXPECT_EQ(setting("biastee"), "true");
  client.command(0x0e, 0);
  ASSERT_TRUE(command_notice(client, "set_bias_tee 0 applied"));
  EXPECT_EQ(setting("biastee"), "false");
}

TEST_F(RtlTcpTest, CommandsQueueBehindSessionCommands) {
  auto gate = std::make_shared<Gate>();
  auto armed = std::make_shared<std::atomic<bool>>(false);
  make_core(std::chrono::milliseconds(0), gated_backends(gate, armed));
  open();
  const auto port = create_rtl();
  start("rtl");
  RtlTcpTestClient client(port);
  ASSERT_TRUE(client.wait_bytes(kHeader));

  *armed = true;
  auto req = R("radio_configure: {radio_id: r, channels: [{channel: 0, freq: "
               "200e6}]}");
  req.set_id(++next_id_);
  core_->submit(s_, req);
  ASSERT_TRUE(gate->wait_blocked());
  client.command(0x01, 300000000);
  EXPECT_FALSE(command_notice(client, "set_freq 300000000 applied",
                              std::chrono::milliseconds(200)));
  gate->open();
  EXPECT_TRUE(c_.reply(req.id()).has_configure());
  ASSERT_TRUE(command_notice(client, "set_freq 300000000 applied"));
  EXPECT_DOUBLE_EQ(state().freq(), 300e6);
}

TEST_F(RtlTcpTest, CreateAndStartPipelined) {
  open();
  std::vector<uint64_t> ids;
  for (const auto *yaml :
       {"stream_create: {stream_id: rtl, radio_id: r, rtltcp: {listen: "
        "'127.0.0.1:0'}}",
        "stream_start: {stream_id: rtl}", "stream_stop: {stream_id: rtl}",
        "stream_delete: {stream_id: rtl}", "stream_start: {stream_id: rtl}"}) {
    auto req = R(yaml);
    req.set_id(++next_id_);
    ids.push_back(req.id());
    core_->submit(s_, req);
  }
  EXPECT_TRUE(c_.reply(ids[0]).has_stream_create());
  EXPECT_TRUE(c_.reply(ids[1]).has_ok());
  EXPECT_TRUE(c_.reply(ids[2]).has_ok());
  EXPECT_TRUE(c_.reply(ids[3]).has_ok());
  EXPECT_EQ(c_.reply(ids[4]).error().code(), v1::Error::NOT_FOUND);
}

TEST_F(RtlTcpTest, ControlDisabledIgnoresCommands) {
  open();
  const auto port = create_rtl("rtl", "allow_control: false, tuner_type: 1");
  start("rtl");
  RtlTcpTestClient client(port);
  ASSERT_TRUE(client.wait_bytes(kHeader));
  EXPECT_EQ(client.data().substr(0, kHeader),
            std::string("RTL0\0\0\0\x01\0\0\0\x1d", kHeader));
  client.command(0x01, 433920000);
  ASSERT_TRUE(
      command_notice(client, "set_freq 433920000 ignored: control disabled"));
  EXPECT_DOUBLE_EQ(state().freq(), 100e6);
}

TEST_F(RtlTcpTest, StopDisconnectsAndStartListensAgain) {
  open();
  const auto port = create_rtl();
  EXPECT_THROW(RtlTcpTestClient early(port), std::runtime_error);
  start("rtl");
  {
    RtlTcpTestClient client(port);
    ASSERT_TRUE(client.wait_bytes(kHeader + 1000));
    EXPECT_TRUE(call("stream_stop: {stream_id: rtl}").has_ok());
    EXPECT_TRUE(client.wait_closed());
    EXPECT_TRUE(c_.notice([&](const v1::Notice &n) {
      return n.has_rtltcp_client() &&
             n.rtltcp_client().peer() == client.peer() &&
             !n.rtltcp_client().connected();
    }));
  }
  EXPECT_THROW(RtlTcpTestClient refused(port), std::runtime_error);
  EXPECT_EQ(stats("rtl").clients(), 0u);
  start("rtl");
  RtlTcpTestClient again(port);
  ASSERT_TRUE(again.wait_bytes(kHeader + 1000));
  EXPECT_TRUE(call("stream_delete: {stream_id: rtl}").has_ok());
  EXPECT_TRUE(again.wait_closed());
}

TEST_F(RtlTcpTest, SessionEndClosesClients) {
  open("lifetime: PERSISTENT, " + kOneChannel);
  const auto port = create_rtl();
  start("rtl");
  RtlTcpTestClient client(port);
  ASSERT_TRUE(client.wait_bytes(kHeader + 1000));
  core_->end_session(s_);
  EXPECT_TRUE(client.wait_closed());
  EXPECT_EQ(core_->status().streams_size(), 0);
  EXPECT_EQ(core_->status().radios_size(), 1);
}

TEST_F(RtlTcpTest, StatsNoticesCountClients) {
  make_core(std::chrono::milliseconds(50));
  open();
  const auto port = create_rtl();
  start("rtl");
  RtlTcpTestClient client(port);
  client.command(0x07, 0);
  ASSERT_TRUE(c_.notice([](const v1::Notice &n) {
    return n.stream_id() == "rtl" && n.has_stats() &&
           n.stats().clients() == 1 && n.stats().items() > 0;
  }));
}

TEST_F(RtlTcpTest, InvalidStreams) {
  open("channels: [{channel: 0, rate: 1e6}, {channel: 1, rate: 1e6}]");
  const auto bad = [&](const std::string &fields) {
    return call("stream_create: {stream_id: x, radio_id: r, " + fields + "}")
        .error()
        .code();
  };
  EXPECT_EQ(bad("channels: [0, 1], rtltcp: {listen: '127.0.0.1:0'}"),
            v1::Error::INVALID_ARGUMENT);
  EXPECT_EQ(bad("wire_format: CS16, rtltcp: {listen: '127.0.0.1:0'}"),
            v1::Error::INVALID_ARGUMENT);
  EXPECT_EQ(bad("rtltcp: {listen: '127.0.0.1:port'}"),
            v1::Error::INVALID_ARGUMENT);
  EXPECT_EQ(bad("rtltcp: {listen: '192.0.2.1:0'}"),
            v1::Error::INVALID_ARGUMENT);

  const auto cr =
      create("one", "channels: [1], wire_format: CU8, rtltcp: {listen: "
                    "'127.0.0.1:0'}");
  const auto port = endpoint_port(cr.endpoints(0));
  create("two", "rtltcp: {listen: '127.0.0.1:" + std::to_string(port) + "'}");
  start("one");
  EXPECT_EQ(call("stream_start: {stream_id: two}").error().code(),
            v1::Error::FAILED_PRECONDITION);
  const auto st = core_->status();
  for (const auto &ss : st.streams()) {
    EXPECT_EQ(ss.endpoints(0), "tcp://127.0.0.1:" + std::to_string(port));
  }
}

TEST_F(RtlTcpTest, EmptyListenIsTheConventionalPort) {
  open();
  const auto cr = create("default", "rtltcp: {}");
  ASSERT_EQ(cr.endpoints_size(), 1);
  EXPECT_EQ(cr.endpoints(0), "tcp://0.0.0.0:1234");
}

} // namespace
