#include "fake_usrp.hpp"
#include "sdrstream/stream_writer.hpp"
#include "sdrstreamd/core.hpp"
#include "sdrstreamd/uhd_device.hpp"
#include "sim_signal.hpp"
#include "test_util.hpp"

#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <sstream>
#include <thread>
#include <unistd.h>

using namespace sdrstream::test;
namespace fs = std::filesystem;
namespace sim = sdrstream::sim;
namespace wire = sdrstream::wire;
using sdrstream::BurstMeta;
using sdrstream::StreamWriter;
using sdrstream::StreamWriterConfig;

namespace {

using namespace std::chrono_literals;
constexpr double kRate = 1e6;
// Ahead of the device time, so that a loaded host still meets a timed
// start.
constexpr int64_t kLeadNs = 400000000;
const std::string kTx =
    "{channel: 0, direction: TX, freq: 915e6, rate: 1e6, gain: 0}";
const std::string kTx1 =
    "{channel: 1, direction: TX, freq: 915e6, rate: 1e6, gain: 0}";

// n CS16 samples counting from base.
std::string ramp(size_t n, int base) {
  std::string out(n * 4, '\0');
  auto *p = reinterpret_cast<int16_t *>(out.data());
  for (size_t i = 0; i < 2 * n; ++i) {
    p[i] = static_cast<int16_t>(base + static_cast<int>(i));
  }
  return out;
}

std::string slurp(const fs::path &p) {
  std::ifstream in(p, std::ios::binary);
  std::ostringstream s;
  s << in.rdbuf();
  return s.str();
}

std::string local(std::string ep) {
  const auto at = ep.find("0.0.0.0");
  if (at != std::string::npos) {
    ep.replace(at, 7, "127.0.0.1");
  }
  return ep;
}

bool is_error(const v1::Notice &n, v1::BurstError::Kind kind,
              const std::string &stream) {
  return n.stream_id() == stream && n.has_burst_error() &&
         n.burst_error().kind() == kind &&
         n.burst_error().direction() == v1::TX;
}

// A Core with a session, for the simulator or the fake USRP.
class TxCoreTest : public ::testing::Test {
protected:
  void SetUp() override {
    const auto *info = ::testing::UnitTest::GetInstance()->current_test_info();
    name_ = info->name();
    dir_ = fs::temp_directory_path() /
           ("sdrstream-tx-" + name_ + "-" + std::to_string(getpid()));
    fs::remove_all(dir_);
    fs::create_directories(dir_);
    make_core(std::chrono::milliseconds(0));
  }
  void TearDown() override {
    core_.reset();
    fs::remove_all(dir_);
  }

  virtual void add_backends(sdrstreamd::CoreOptions &) {}

  void make_core(std::chrono::milliseconds status_interval) {
    core_.reset();
    sdrstreamd::CoreOptions o;
    o.status_interval = status_interval;
    add_backends(o);
    core_ = std::make_unique<sdrstreamd::Core>(std::move(o));
    s_ = core_->open_session("test", c_.sink());
  }

  v1::Reply call(const std::string &yaml) {
    auto req = R(yaml);
    req.set_id(++next_id_);
    core_->submit(s_, req);
    return c_.reply(req.id());
  }

  v1::Error::Code error(const std::string &yaml) {
    return call(yaml).error().code();
  }

  v1::StreamCreateReply create(const std::string &id,
                               const std::string &fields) {
    auto r = call("stream_create: {stream_id: " + id +
                  ", radio_id: r, direction: TX, " + fields + "}");
    EXPECT_TRUE(r.has_stream_create()) << r.DebugString();
    return r.stream_create();
  }

  void start(const std::string &id) {
    const auto r = call("stream_start: {stream_id: " + id + "}");
    EXPECT_TRUE(r.has_ok()) << r.DebugString();
  }

  int64_t now() {
    return call("get_time: {radio_id: r}").time().device_time_ns();
  }

  std::unique_ptr<StreamWriter> writer(const v1::StreamCreateReply &cr,
                                       size_t channels = 1,
                                       v1::ChannelLayout layout = v1::SEPARATE,
                                       v1::SampleFormat format = v1::CS16,
                                       bool tags = true) {
    StreamWriterConfig c;
    c.tags = tags;
    for (const auto &ep : cr.endpoints()) {
      c.endpoints.push_back(local(ep));
    }
    c.channels = channels;
    c.layout = layout;
    c.wire_format = format;
    c.items_per_message = 3000;
    return std::make_unique<StreamWriter>(c);
  }

  // Send one buffer per channel as a burst.
  static void send(StreamWriter &w, const std::vector<std::string> &data,
                   const BurstMeta &meta, size_t item = 4) {
    std::vector<const void *> ptrs;
    for (const auto &d : data) {
      ptrs.push_back(d.data());
    }
    const size_t n = data[0].size() / item;
    ASSERT_EQ(w.send(ptrs, n, meta, kWait), n);
  }

  static BurstMeta burst(std::optional<int64_t> at = std::nullopt) {
    BurstMeta m;
    m.sob = true;
    m.eob = true;
    m.time_ns = at;
    return m;
  }

  // The nth burst acknowledgement of a stream.
  std::optional<v1::Notice> ack(const std::string &stream, size_t nth = 1) {
    const auto is_ack = [stream](const v1::Notice &n) {
      return n.stream_id() == stream && n.has_burst_ack();
    };
    const auto deadline = std::chrono::steady_clock::now() + kWait;
    while (c_.count_notices(is_ack) < nth) {
      if (std::chrono::steady_clock::now() > deadline) {
        return std::nullopt;
      }
      std::this_thread::sleep_for(10ms);
    }
    size_t seen = 0;
    return c_.notice(
        [&](const v1::Notice &n) { return is_ack(n) && ++seen == nth; });
  }

  v1::StreamStats stats(const std::string &id) {
    const auto status = core_->status();
    for (const auto &s : status.streams()) {
      if (s.stream_id() == id) {
        return s.stats();
      }
    }
    return {};
  }

  std::string name_;
  fs::path dir_;
  Collector c_;
  std::unique_ptr<sdrstreamd::Core> core_;
  sdrstreamd::SessionPtr s_;
  uint64_t next_id_ = 0;
  int serial_ = 0;
};

class TxTest : public TxCoreTest {
protected:
  fs::path capture() const { return dir_ / "capture"; }

  void open(const std::string &channels = kTx, const std::string &args = "") {
    const auto r = call(
        "radio_open: {radio_id: r, driver_args: 'driver=sdrstream_sim,serial=" +
        name_ + "-" + std::to_string(++serial_) + ",tx_buffer=400000" + args +
        "', settings: {tx_capture_path: '" + capture().string() +
        "'}, channels: [" + channels + "]}");
    ASSERT_TRUE(r.has_configure()) << r.DebugString();
  }

  std::string setting(const std::string &key) {
    return call("driver_access: {radio_id: r, kind: SETTING, op: GET, name: " +
                key + "}")
        .driver_access()
        .value()
        .s();
  }
};

TEST_F(TxTest, TimedBurstIsTransmittedExactlyAtItsTime) {
  open();
  const auto cr = create("a", "zmq: {tags: true}");
  EXPECT_EQ(cr.item_size(), 4u);
  EXPECT_EQ(cr.max_packet_samples(), 2040u);
  start("a");
  auto w = writer(cr);
  const auto data = ramp(50000, 0);
  const int64_t at = now() + kLeadNs;
  send(*w, {data}, burst(at));
  const auto a = ack("a");
  ASSERT_TRUE(a);
  const int64_t first = sim::sampleTime(sim::sampleIndexAt(at, kRate), kRate);
  EXPECT_EQ(a->device_time_ns(),
            sim::sampleTime(sim::sampleIndexAt(at, kRate) + 50000, kRate));
  EXPECT_EQ(a->radio_id(), "r");
  EXPECT_EQ(slurp(capture()), data);
  EXPECT_EQ(setting("tx_bursts"), std::to_string(first) + ":50000");
  const auto st = stats("a");
  EXPECT_EQ(st.items(), 50000u);
  EXPECT_EQ(st.bytes(), 200000u);
  EXPECT_EQ(st.bursts(), 1u);
  EXPECT_EQ(st.underflows(), 0u);
  EXPECT_EQ(st.late(), 0u);
  const auto status = core_->status();
  ASSERT_EQ(status.radios_size(), 1);
  EXPECT_EQ(status.radios(0).tx_channels(0), 0u);
}

TEST_F(TxTest, WireFormatsAreConvertedToTheHostFormat) {
  open();
  const auto cr = create("f", "wire_format: CF32, zmq: {tags: true}");
  EXPECT_EQ(cr.item_size(), 8u);
  start("f");
  auto w = writer(cr, 1, v1::SEPARATE, v1::CF32);
  std::string data(1000 * 8, '\0');
  auto *f = reinterpret_cast<float *>(data.data());
  for (size_t i = 0; i < 2000; ++i) {
    f[i] = static_cast<float>(i % 200) / 200.0f - 0.5f;
  }
  send(*w, {data}, burst(now() + kLeadNs), 8);
  ASSERT_TRUE(ack("f"));
  std::string want(1000 * 4, '\0');
  wire::convert(v1::CF32, data.data(), v1::CS16, want.data(), 1000);
  EXPECT_EQ(slurp(capture()), want);
}

TEST_F(TxTest, BurstsSplitAtTheirTagsAndLateOnesAreDropped) {
  open();
  const auto cr = create("b", "zmq: {tags: true}");
  start("b");
  auto w = writer(cr);
  // A late burst, then two timed bursts in one send and one message.
  const auto late = ramp(1000, 0);
  send(*w, {late}, burst(std::max<int64_t>(now() - 100000000, 1000)));
  const auto l = c_.notice(
      [](const auto &n) { return is_error(n, v1::BurstError::LATE, "b"); });
  ASSERT_TRUE(l);
  EXPECT_TRUE(l->has_device_time_ns());
  const int64_t at = now() + kLeadNs;
  const int64_t second = at + 100000000;
  auto both = ramp(3000, 7);
  BurstMeta meta = burst(at);
  meta.eob = false;
  v1::Value yes;
  yes.set_b(true);
  meta.tags.push_back({999, std::string(wire::TX_EOB), yes});
  meta.tags.push_back({1000, std::string(wire::TX_SOB), yes});
  meta.tags.push_back(
      {1000, std::string(wire::TX_TIME), wire::time_value(second)});
  meta.tags.push_back({2999, std::string(wire::TX_EOB), yes});
  v1::Value bad;
  bad.set_s("noon");
  meta.tags.push_back({1500, std::string(wire::TX_TIME), bad});
  send(*w, {both}, meta);
  ASSERT_TRUE(ack("b", 2));
  EXPECT_EQ(slurp(capture()), both);
  const auto bursts = setting("tx_bursts");
  const auto first = sim::sampleTime(sim::sampleIndexAt(at, kRate), kRate);
  const auto next = sim::sampleTime(sim::sampleIndexAt(second, kRate), kRate);
  EXPECT_EQ(bursts,
            std::to_string(first) + ":1000;" + std::to_string(next) + ":2000");
  const auto st = stats("b");
  EXPECT_EQ(st.late(), 1u);
  EXPECT_EQ(st.bursts(), 2u);
  // The late burst reached the device before it was found late.
  EXPECT_EQ(st.items(), 4000u);
}

TEST_F(TxTest, StarvedStreamUnderflowsAndStopEndsIt) {
  open();
  const auto cr = create("u", "zmq: {tags: false}");
  start("u");
  auto w = writer(cr, 1, v1::SEPARATE, v1::CS16, false);
  const auto data = ramp(5000, 0);
  const void *ptrs[] = {data.data()};
  ASSERT_EQ(w->send(ptrs, 5000, {}, kWait), 5000u);
  const auto u = c_.notice([](const auto &n) {
    return is_error(n, v1::BurstError::UNDERFLOW, "u");
  });
  ASSERT_TRUE(u);
  EXPECT_EQ(u->burst_error().channels(0), 0u);
  EXPECT_GE(stats("u").underflows(), 1u);
  EXPECT_EQ(slurp(capture()), data);
  EXPECT_TRUE(call("stream_stop: {stream_id: u}").has_ok());
  EXPECT_TRUE(call("stream_stop: {stream_id: u}").has_ok());
  EXPECT_TRUE(c_.notice([](const v1::Notice &n) {
    return n.stream_id() == "u" &&
           n.stream_state().state() == v1::StreamStateChange::STOPPED;
  }));
}

TEST_F(TxTest, StopDropsWhatIsQueued) {
  open();
  const auto cr = create("q", "zmq: {tags: true}");
  start("q");
  auto w = writer(cr);
  // Far ahead, so the writer holds the first chunk while the rest queue.
  const auto data = ramp(200000, 0);
  send(*w, {data}, burst(now() + 5 * kLeadNs));
  EXPECT_TRUE(call("stream_stop: {stream_id: q}").has_ok());
  const auto st = stats("q");
  EXPECT_LT(st.items(), 200000u);
  EXPECT_GT(st.dropped_messages(), 0u);
  EXPECT_TRUE(call("stream_delete: {stream_id: q}").has_ok());
  EXPECT_EQ(core_->status().streams_size(), 0);
}

TEST_F(TxTest, TwoChannelsSeparateAndInterleaved) {
  open(kTx + ", " + kTx1);
  const auto sep = create("s", "channels: [0, 1], zmq: {tags: true}");
  ASSERT_EQ(sep.endpoints_size(), 2);
  start("s");
  auto ws = writer(sep, 2);
  const auto a = ramp(4000, 0);
  const auto b = ramp(4000, 20000);
  send(*ws, {a, b}, burst(now() + kLeadNs));
  ASSERT_TRUE(ack("s"));
  EXPECT_TRUE(call("stream_delete: {stream_id: s}").has_ok());

  const auto il =
      create("i", "channels: [0, 1], layout: INTERLEAVED, zmq: {tags: true}");
  ASSERT_EQ(il.endpoints_size(), 1);
  EXPECT_EQ(il.item_size(), 8u);
  start("i");
  StreamWriterConfig c;
  c.endpoints = {local(il.endpoints(0))};
  c.channels = 2;
  c.layout = v1::INTERLEAVED;
  c.wire_format = v1::CS16;
  StreamWriter wi(c);
  const auto x = ramp(3000, 100);
  const auto y = ramp(3000, 9000);
  send(wi, {x, y}, burst(now() + kLeadNs));
  ASSERT_TRUE(ack("i"));
  EXPECT_EQ(slurp(capture()), a + x);
  EXPECT_EQ(slurp(capture().string() + ".1"), b + y);
}

TEST_F(TxTest, SubscribesToAPublisher) {
  open();
  const auto ep = "ipc://" + (dir_ / "pub").string();
  StreamWriterConfig c;
  c.endpoints = {ep};
  c.socket = v1::ZmqTransport::PUB;
  c.connect = false;
  c.wire_format = v1::CS16;
  StreamWriter w(c);
  const auto cr = create(
      "p", "zmq: {socket: SUB, connect: true, tags: true, endpoints: ['" + ep +
               "'], hwm: 100}");
  EXPECT_EQ(cr.endpoints(0), ep);
  start("p");
  // A subscriber misses what is published before it joins: probe until a
  // burst gets through.
  const auto probe = ramp(100, 0);
  bool joined = false;
  for (int i = 0; i < 100 && !joined; ++i) {
    send(w, {probe}, burst());
    joined = c_.notice(
                   [](const v1::Notice &n) {
                     return n.stream_id() == "p" && n.has_burst_ack();
                   },
                   100ms)
                 .has_value();
  }
  ASSERT_TRUE(joined);
  const auto before = slurp(capture()).size();
  const auto data = ramp(2000, 3);
  const auto acks = c_.count_notices([](const v1::Notice &n) {
    return n.stream_id() == "p" && n.has_burst_ack();
  });
  send(w, {data}, burst(now() + kLeadNs));
  ASSERT_TRUE(ack("p", acks + 1));
  const auto got = slurp(capture());
  ASSERT_GE(got.size(), before + data.size());
  EXPECT_EQ(got.substr(got.size() - data.size()), data);
}

TEST_F(TxTest, StreamErrors) {
  open(kTx + ", " + kTx1);
  EXPECT_EQ(error("stream_create: {stream_id: x, radio_id: r, direction: TX, "
                  "rtltcp: {}}"),
            v1::Error::INVALID_ARGUMENT);
  EXPECT_EQ(error("stream_create: {stream_id: x, radio_id: r, direction: TX, "
                  "zmq: {socket: PUB}}"),
            v1::Error::INVALID_ARGUMENT);
  EXPECT_EQ(error("stream_create: {stream_id: x, radio_id: r, direction: TX, "
                  "channels: [7]}"),
            v1::Error::INVALID_ARGUMENT);
  EXPECT_EQ(error("stream_create: {stream_id: x, radio_id: r, direction: TX, "
                  "channels: [0, 0]}"),
            v1::Error::INVALID_ARGUMENT);
  EXPECT_EQ(error("stream_create: {stream_id: x, radio_id: r, direction: TX, "
                  "zmq: {endpoints: ['tcp://*:0']}}"),
            v1::Error::INVALID_ARGUMENT);
  EXPECT_EQ(error("stream_create: {stream_id: x, radio_id: r, direction: TX, "
                  "channels: [0], zmq: {connect: true}}"),
            v1::Error::INVALID_ARGUMENT);
  EXPECT_EQ(error("stream_create: {stream_id: x, radio_id: r, direction: TX, "
                  "channels: [0], zmq: {endpoints: ['bogus://x']}}"),
            v1::Error::INVALID_ARGUMENT);
  EXPECT_EQ(error("stream_create: {stream_id: x, radio_id: r, direction: TX, "
                  "zmq: {compression: {codec: ZSTD}}}"),
            v1::Error::UNSUPPORTED);
  EXPECT_EQ(error("stream_create: {stream_id: x, radio_id: r, direction: TX, "
                  "zmq: {compression: {level: 3}}}"),
            v1::Error::INVALID_ARGUMENT);
  // Without channels, a stream takes the open streamer's channels.
  const auto zero =
      create("zero", "zmq: {tags: true, compression: {codec: NONE}}");
  EXPECT_EQ(zero.endpoints_size(), 1);
  EXPECT_EQ(zero.compression().codec(), v1::Compression::NONE);
  EXPECT_EQ(error("stream_create: {stream_id: zero, radio_id: r, direction: "
                  "TX}"),
            v1::Error::ALREADY_EXISTS);
  create("one", "channels: [1]");
  start("one");
  start("one");
  EXPECT_EQ(error("stream_start: {stream_id: zero}"),
            v1::Error::FAILED_PRECONDITION);
  EXPECT_EQ(error("stream_create: {stream_id: x, radio_id: r, direction: TX, "
                  "channels: [0]}"),
            v1::Error::FAILED_PRECONDITION);
  EXPECT_EQ(error("set_channels: {radio_id: r, direction: TX, channels: [0]}"),
            v1::Error::FAILED_PRECONDITION);
  // Receive streams and their streamer are not affected.
  EXPECT_TRUE(
      call("set_channels: {radio_id: r, channels: [0, 1]}").has_set_channels());
  EXPECT_TRUE(call("stream_stop: {stream_id: one}").has_ok());
  start("zero");
  const auto status = core_->status();
  ASSERT_EQ(status.radios_size(), 1);
  ASSERT_EQ(status.radios(0).tx_channels_size(), 1);
  EXPECT_EQ(status.radios(0).tx_channels(0), 0u);
  // Reformatting the radio reopens its transmit streamer.
  EXPECT_TRUE(
      call("radio_configure: {radio_id: r, format: CF32}").has_configure());
  EXPECT_TRUE(call("radio_close: {radio_id: r}").has_ok());
  EXPECT_EQ(core_->status().streams_size(), 0);
}

TEST_F(TxTest, RadioIsLostWhenWritesFail) {
  const auto presence = dir_ / "present";
  std::ofstream(presence) << "";
  open(kTx, ",presence=" + presence.string());
  const auto cr = create("l", "zmq: {tags: true}");
  start("l");
  auto w = writer(cr);
  fs::remove(presence);
  const auto data = ramp(10, 0);
  for (int i = 0; i < sdrstreamd::TxPath::kLostAfter; ++i) {
    send(*w, {data}, burst());
  }
  EXPECT_TRUE(c_.notice([](const v1::Notice &n) {
    return n.radio_id() == "r" && n.has_radio_lost();
  }));
  EXPECT_TRUE(c_.notice(
      [](const auto &n) { return is_error(n, v1::BurstError::OTHER, "l"); }));
  EXPECT_TRUE(c_.notice([](const v1::Notice &n) {
    return n.stream_id() == "l" &&
           n.stream_state().state() == v1::StreamStateChange::DELETED;
  }));
}

TEST_F(TxTest, PeriodicStatsCoverTransmitStreams) {
  make_core(std::chrono::milliseconds(50));
  open();
  const auto cr = create("st", "zmq: {tags: true}");
  start("st");
  auto w = writer(cr);
  send(*w, {ramp(2000, 0)}, burst(now() + kLeadNs));
  ASSERT_TRUE(ack("st"));
  EXPECT_TRUE(c_.notice([](const v1::Notice &n) {
    return n.stream_id() == "st" && n.has_stats() && n.stats().bursts() == 1 &&
           n.stats().items() == 2000;
  }));
}

TEST_F(TxTest, SessionEndReleasesTransmitStreams) {
  open();
  create("e", "zmq: {tags: true}");
  start("e");
  core_->end_session(s_);
  EXPECT_EQ(core_->status().streams_size(), 0);
  EXPECT_EQ(core_->status().radios_size(), 0);
}

// The UHD backend's transmit path against the fake USRP.
class UhdTxTest : public TxCoreTest {
protected:
  void add_backends(sdrstreamd::CoreOptions &o) override {
    o.backends.add(v1::UHD, [st = st_](const v1::RadioOpen &open) {
      return std::make_unique<sdrstreamd::UhdDevice>(
          open, std::make_unique<FakeUsrp>(st));
    });
  }

  void open(const std::string &channels = kTx) {
    const auto r = call("radio_open: {radio_id: r, backend: UHD, channels: [" +
                        channels + "]}");
    ASSERT_TRUE(r.has_configure()) << r.DebugString();
  }

  std::string sent(size_t channel) {
    std::lock_guard lock(st_->m);
    return st_->tx_data[channel];
  }

  std::vector<std::pair<int64_t, uint64_t>> bursts() {
    std::lock_guard lock(st_->m);
    return st_->tx_bursts;
  }

  std::shared_ptr<FakeUsrpState> st_ = std::make_shared<FakeUsrpState>();
};

TEST_F(UhdTxTest, TimedBurstLateBurstAndUnderflow) {
  open();
  const auto cr = create("a", "zmq: {tags: true}");
  EXPECT_EQ(cr.max_packet_samples(), 2000u);
  EXPECT_TRUE(st_->called("get_tx_stream 1"));
  start("a");
  auto w = writer(cr);
  const auto data = ramp(20000, 0);
  const int64_t at = now() + kLeadNs;
  send(*w, {data}, burst(at));
  const auto a = ack("a");
  ASSERT_TRUE(a);
  EXPECT_EQ(sent(0), data);
  const auto first = sim::sampleTime(sim::sampleIndexAt(at, kRate), kRate);
  const auto b = bursts();
  ASSERT_EQ(b.size(), 1u);
  EXPECT_EQ(b[0], std::make_pair(first, uint64_t{20000}));
  EXPECT_EQ(a->device_time_ns(),
            sim::sampleTime(sim::sampleIndexAt(at, kRate) + 20000, kRate));

  send(*w, {ramp(100, 0)}, burst(std::max<int64_t>(now() - 50000000, 1000)));
  EXPECT_TRUE(c_.notice(
      [](const auto &n) { return is_error(n, v1::BurstError::LATE, "a"); }));
  EXPECT_EQ(sent(0).size(), data.size());

  BurstMeta open_ended;
  open_ended.sob = true;
  send(*w, {ramp(1000, 0)}, open_ended);
  EXPECT_TRUE(c_.notice([](const auto &n) {
    return is_error(n, v1::BurstError::UNDERFLOW, "a");
  }));
  const auto st = stats("a");
  EXPECT_EQ(st.late(), 1u);
  EXPECT_GE(st.underflows(), 1u);
}

TEST_F(UhdTxTest, UntimedMultiChannelBurstsStartAhead) {
  open(kTx + ", " + kTx1);
  const auto cr = create("m", "channels: [0, 1], zmq: {tags: true}");
  start("m");
  auto w = writer(cr, 2);
  const int64_t before = now();
  send(*w, {ramp(500, 0), ramp(500, 1)}, burst());
  ASSERT_TRUE(ack("m"));
  ASSERT_EQ(bursts().size(), 1u);
  EXPECT_GE(bursts()[0].first,
            before + sdrstreamd::UhdDevice::kMultiChannelLeadNs);
  EXPECT_EQ(sent(1), ramp(500, 1));
}

TEST_F(UhdTxTest, FailedSendsLoseTheRadio) {
  open();
  const auto cr = create("f", "zmq: {tags: true}");
  start("f");
  auto w = writer(cr);
  {
    std::lock_guard lock(st_->m);
    st_->tx_fail = true;
  }
  for (int i = 0; i < sdrstreamd::TxPath::kLostAfter; ++i) {
    send(*w, {ramp(10, 0)}, burst());
  }
  EXPECT_TRUE(c_.notice([](const v1::Notice &n) {
    return n.radio_id() == "r" && n.has_radio_lost();
  }));
}

TEST_F(UhdTxTest, ReformatReopensTheTransmitStreamer) {
  open();
  create("a", "zmq: {tags: true}");
  EXPECT_TRUE(
      call("radio_configure: {radio_id: r, format: CF32}").has_configure());
  const auto calls = st_->snapshot();
  EXPECT_EQ(std::count_if(calls.begin(), calls.end(),
                          [](const std::string &c) {
                            return c.rfind("get_tx_stream", 0) == 0;
                          }),
            2);
}

} // namespace
