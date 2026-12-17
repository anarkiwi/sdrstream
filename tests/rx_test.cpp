#include "options.hpp"
#include "rx_util.hpp"
#include "sdrstream/dsp/squelch.hpp"
#include "sdrstreamd/core.hpp"
#include "sdrstreamd/rx_stream.hpp"
#include "sim_signal.hpp"
#include "test_util.hpp"

#include <gtest/gtest.h>

#include <cstring>
#include <deque>
#include <functional>
#include <map>
#include <random>
#include <set>

using namespace sdrstream::test;
using namespace std::chrono_literals;
namespace sim = sdrstream::sim;
namespace wire = sdrstream::wire;
using sdrstreamd::SessionPtr;

namespace {

constexpr double kRate = 1e6;
constexpr double kTone = 100e3;
const std::string kOneChannel =
    "channels: [{channel: 0, freq: 100e6, rate: 1e6}]";
const std::string kTwoChannels = "channels: [{channel: 0, freq: 100e6, rate: "
                                 "1e6}, {channel: 1, freq: 100e6, rate: 1e6}]";

using Expect = std::function<std::complex<double>(size_t)>;

// Items of buf (count items of stride lanes) whose lane differs from expect.
size_t mismatches(const std::string &buf, v1::SampleFormat format, size_t count,
                  const Expect &expect, size_t stride = 1, size_t lane = 0) {
  size_t bad = 0;
  for (size_t i = 0; i < count; ++i) {
    const auto got = wire_sample(format, buf, i, stride, lane);
    bad += std::abs(got - expect(i)) > tolerance(format) * 1.5;
  }
  return bad;
}

Expect tone(size_t channel, int64_t n0, int64_t lag = 0, double hz = kTone) {
  return [=](size_t i) {
    return sim::toneSample(channel, n0 + static_cast<int64_t>(i) - lag, kRate,
                           hz);
  };
}

int64_t index_of(const wire::Tag &rx_time) {
  return sim::sampleIndexAt(wire::time_ns(rx_time.value), kRate);
}

std::vector<uint64_t> offsets(const std::vector<wire::Tag> &tags) {
  std::vector<uint64_t> out;
  for (const auto &t : tags) {
    out.push_back(t.offset);
  }
  return out;
}

std::string error_kind(const wire::Tag &t) {
  return t.value.dict().items().at("kind").s();
}

class RxTest : public ::testing::Test {
protected:
  void SetUp() override { make_core(std::chrono::milliseconds(0)); }
  void TearDown() override { core_.reset(); }

  void make_core(std::chrono::milliseconds status_interval) {
    core_.reset();
    sdrstreamd::CoreOptions o;
    o.status_interval = status_interval;
    core_ = std::make_unique<sdrstreamd::Core>(std::move(o));
    s_ = core_->open_session("test", c_.sink());
  }

  v1::Reply call(const std::string &yaml) { return call(s_, c_, yaml); }
  v1::Reply call(const SessionPtr &s, Collector &c, const std::string &yaml) {
    auto req = R(yaml);
    req.set_id(++next_id_);
    core_->submit(s, req);
    return c.reply(req.id());
  }

  std::string sim_args(const std::string &extra = "") {
    const auto *info = ::testing::UnitTest::GetInstance()->current_test_info();
    return "driver=sdrstream_sim,serial=rx-" + std::string(info->name()) + "-" +
           std::to_string(++serial_) + extra;
  }

  v1::Reply open(const std::string &fields = kOneChannel,
                 const std::string &id = "r", const std::string &args = "") {
    auto r = call("radio_open: {radio_id: " + id + ", driver_args: '" +
                  sim_args(args) + "', " + fields + "}");
    EXPECT_TRUE(r.has_configure()) << r.DebugString();
    return r;
  }

  v1::StreamCreateReply create(const std::string &id, const std::string &fields,
                               const std::string &radio = "r") {
    auto r = call("stream_create: {stream_id: " + id + ", radio_id: " + radio +
                  ", " + fields + "}");
    EXPECT_TRUE(r.has_stream_create()) << r.DebugString();
    return r.stream_create();
  }

  void start(const std::string &id) {
    EXPECT_TRUE(call("stream_start: {stream_id: " + id + "}").has_ok());
  }

  v1::Error::Code error(const std::string &yaml) {
    return call(yaml).error().code();
  }

  Collector &collector() { return extra_.emplace_back(); }

  Collector c_;
  std::deque<Collector> extra_;
  std::unique_ptr<sdrstreamd::Core> core_;
  SessionPtr s_;
  uint64_t next_id_ = 0;
  int serial_ = 0;
};

TEST_F(RxTest, ContinuousStreamMatchesTheSimulator) {
  open();
  const auto cr =
      create("s", "wire_format: CS16, zmq: {socket: PUSH, tags: true}");
  EXPECT_EQ(cr.item_size(), 4u);
  EXPECT_EQ(cr.max_packet_samples(), 2040u);
  ASSERT_EQ(cr.endpoints_size(), 1);
  EXPECT_EQ(cr.endpoints(0).rfind("tcp://", 0), 0u);
  EXPECT_TRUE(c_.notice([](const v1::Notice &n) {
    return n.stream_id() == "s" &&
           n.stream_state().state() == v1::StreamStateChange::CREATED;
  }));
  RxCollector rx(cr.endpoints(0), 4);
  start("s");
  ASSERT_TRUE(rx.wait_items(20000));
  EXPECT_TRUE(call("stream_stop: {stream_id: s}").has_ok());

  const auto times = rx.tags("rx_time");
  ASSERT_EQ(times.size(), 1u);
  EXPECT_EQ(times[0].offset, 0u);
  const auto rates = rx.tags("rx_rate");
  ASSERT_EQ(rates.size(), 1u);
  EXPECT_DOUBLE_EQ(rates[0].value.d(), kRate);
  const auto freqs = rx.tags("rx_freq");
  ASSERT_EQ(freqs.size(), 1u);
  EXPECT_DOUBLE_EQ(freqs[0].value.d(), 100e6);
  const auto data = rx.contiguous(0, 20000);
  ASSERT_TRUE(data);
  EXPECT_EQ(mismatches(*data, v1::CS16, 20000, tone(0, index_of(times[0]))),
            0u);

  const auto st = core_->status();
  ASSERT_EQ(st.streams_size(), 1);
  EXPECT_EQ(st.streams(0).state(), v1::StreamStateChange::STOPPED);
  EXPECT_GE(st.streams(0).stats().items(), 20000u);
  EXPECT_EQ(st.streams(0).stats().bytes(), st.streams(0).stats().items() * 4);
  ASSERT_EQ(st.radios_size(), 1);
  EXPECT_EQ(st.radios(0).rx_channels_size(), 1);
}

TEST_F(RxTest, EveryWireFormatAndSeveralStreamsOnOneChannel) {
  open();
  const std::vector<std::pair<std::string, v1::SampleFormat>> formats = {
      {"CF32", v1::CF32},
      {"CS16", v1::CS16},
      {"CS8", v1::CS8},
      {"CU8", v1::CU8}};
  std::vector<std::unique_ptr<RxCollector>> rx;
  for (const auto &[name, f] : formats) {
    const auto per = f == v1::CS16 ? ", items_per_message: 1000" : "";
    const auto cr =
        create(name, "wire_format: " + name +
                         ", zmq: {socket: PUSH, tags: true" + per + "}");
    EXPECT_EQ(cr.item_size(), sdrstream::wire::sample_size(f));
    rx.push_back(
        std::make_unique<RxCollector>(cr.endpoints(0), cr.item_size()));
  }
  const auto raw =
      create("raw", "wire_format: CU8, zmq: {socket: PUB, endpoints: ['tcp://"
                    "127.0.0.1:0']}");
  RxCollector raw_rx(raw.endpoints(0), 2, false, ZMQ_SUB);
  for (const auto &[name, f] : formats) {
    start(name);
  }
  start("raw");
  for (size_t k = 0; k < formats.size(); ++k) {
    SCOPED_TRACE(formats[k].first);
    auto &c = *rx[k];
    ASSERT_TRUE(c.wait_items(10000));
    const auto times = c.tags("rx_time");
    ASSERT_GE(times.size(), 1u);
    const auto first = c.messages().front().offset;
    EXPECT_EQ(times[0].offset, first);
    EXPECT_EQ(c.tags("rx_freq").front().offset, first);
    const auto data = c.contiguous(first, 8000);
    ASSERT_TRUE(data);
    EXPECT_EQ(
        mismatches(*data, formats[k].second, 8000, tone(0, index_of(times[0]))),
        0u);
  }
  for (const auto &m : rx[1]->messages()) {
    EXPECT_EQ(m.n, 1000u);
  }
  ASSERT_TRUE(raw_rx.wait_items(4000));
  const auto m = raw_rx.messages().front();
  EXPECT_TRUE(m.tags.empty());
  for (size_t i = 0; i < m.n; ++i) {
    EXPECT_LT(std::abs(wire_sample(v1::CU8, m.items, i)), 0.53);
  }
}

v1::Compression zstd_compression(int level = 0) {
  v1::Compression c;
  c.set_codec(v1::Compression::ZSTD);
  c.set_level(level);
  return c;
}

TEST_F(RxTest, CompressedStreamCarriesTheSameSamplesAndTags) {
  open("rx_mode: MANUAL, " + kOneChannel);
  const auto plain =
      create("plain", "wire_format: CS16, zmq: {socket: PUSH, tags: true}");
  EXPECT_EQ(plain.compression().codec(), v1::Compression::NONE);
  const auto packed = create("packed", "wire_format: CS16, zmq: {socket: "
                                       "PUSH, tags: true, compression: "
                                       "{codec: ZSTD}}");
  EXPECT_EQ(packed.compression().codec(), v1::Compression::ZSTD);
  EXPECT_EQ(packed.compression().level(), wire::ZSTD_DEFAULT_LEVEL);
  EXPECT_EQ(packed.item_size(), plain.item_size());
  const auto untagged =
      create("untagged", "wire_format: CU8, zmq: {socket: PUSH, compression: "
                         "{codec: ZSTD, level: 5}}");
  EXPECT_EQ(untagged.compression().level(), 5);
  RxCollector a(plain.endpoints(0), 4);
  RxCollector b(packed.endpoints(0), 4, true, ZMQ_PULL, zstd_compression());
  RxCollector u(untagged.endpoints(0), 2, false, ZMQ_PULL, zstd_compression());
  for (const auto *id : {"plain", "packed", "untagged"}) {
    start(id);
  }
  ASSERT_TRUE(call("tags: [{key: first, value: {u: 7}}]\n"
                   "stream_command: {radio_id: r, mode: NUM_SAMPS_AND_DONE, "
                   "num_samples: 20000}")
                  .has_ok());
  for (auto *rx : {&a, &b, &u}) {
    ASSERT_TRUE(rx->wait_items(20000));
  }
  // A marker after the burst goes out in a message without items.
  const auto bar = call("barrier: {radio_id: r, mark_streams: true}");
  ASSERT_TRUE(bar.has_barrier()) << bar.DebugString();
  ASSERT_TRUE(a.wait_tag("sdrstream_marker"));
  ASSERT_TRUE(b.wait_tag("sdrstream_marker"));
  ASSERT_TRUE(b.wait([](const auto &msgs) { return msgs.back().n == 0; }));

  const auto da = a.contiguous(0, 20000);
  const auto db = b.contiguous(0, 20000);
  ASSERT_TRUE(da && db);
  EXPECT_TRUE(*da == *db);
  const auto times = b.tags("rx_time");
  ASSERT_EQ(times.size(), 1u);
  EXPECT_EQ(mismatches(*db, v1::CS16, 20000, tone(0, index_of(times[0]))), 0u);
  const auto ta = a.tags();
  const auto tb = b.tags();
  ASSERT_EQ(ta.size(), tb.size());
  for (size_t i = 0; i < ta.size(); ++i) {
    EXPECT_EQ(ta[i].offset, tb[i].offset);
    EXPECT_EQ(ta[i].key, tb[i].key);
    EXPECT_EQ(ta[i].value.DebugString(), tb[i].value.DebugString());
  }
  EXPECT_EQ(b.tags("first").size(), 1u);
  EXPECT_EQ(b.tags("sdrstream_marker").front().value.u(),
            bar.barrier().marker_id());
  const auto du = u.contiguous(0, 20000);
  ASSERT_TRUE(du);
  EXPECT_EQ(mismatches(*du, v1::CU8, 20000, tone(0, index_of(times[0]))), 0u);

  // The counts follow each send, so may lag what the reader has.
  std::map<std::string, v1::StreamStats> stats;
  const auto read_stats = [&] {
    const auto status = core_->status();
    for (const auto &st : status.streams()) {
      stats[st.stream_id()] = st.stats();
    }
    return stats["plain"].wire_bytes() == a.wire_bytes() &&
           stats["packed"].wire_bytes() == b.wire_bytes();
  };
  const auto deadline = std::chrono::steady_clock::now() + 5s;
  while (!read_stats() && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(10ms);
  }
  // Uncompressed, the wire carries the items and the tag headers.
  EXPECT_EQ(stats["plain"].bytes(), 20000u * 4);
  EXPECT_GT(stats["plain"].wire_bytes(), stats["plain"].bytes());
  EXPECT_EQ(stats["plain"].wire_bytes(), a.wire_bytes());
  EXPECT_EQ(stats["packed"].bytes(), stats["plain"].bytes());
  EXPECT_LT(stats["packed"].wire_bytes(), stats["packed"].bytes());
  EXPECT_EQ(stats["packed"].wire_bytes(), b.wire_bytes());
  EXPECT_EQ(stats["untagged"].bytes(), 20000u * 2);
  EXPECT_LT(stats["untagged"].wire_bytes(), stats["untagged"].bytes());
}

TEST_F(RxTest, InvalidCompressionIsRejected) {
  open();
  EXPECT_EQ(error("stream_create: {stream_id: x, radio_id: r, zmq: "
                  "{compression: {codec: ZSTD, level: 1000}}}"),
            v1::Error::INVALID_ARGUMENT);
  EXPECT_EQ(error("stream_create: {stream_id: x, radio_id: r, zmq: "
                  "{compression: {level: 3}}}"),
            v1::Error::INVALID_ARGUMENT);
  EXPECT_EQ(core_->status().streams_size(), 0);
  const auto rtl = create("rtl", "rtltcp: {listen: '127.0.0.1:0'}");
  EXPECT_FALSE(rtl.has_compression());
}

const std::string kAdsb =
    "settings: {signal: adsb, adsb_interval_us: '2000'}, ";

using cf = std::complex<float>;

std::vector<cf> as_cf32(const std::string &bytes) {
  std::vector<cf> out(bytes.size() / sizeof(cf));
  std::memcpy(out.data(), bytes.data(), out.size() * sizeof(cf));
  return out;
}

// What the squelch library makes of samples, with its edges as absolute
// offsets from first.
struct Gated {
  std::vector<cf> samples;
  std::vector<std::pair<uint64_t, std::string>> edges;
};

Gated gate_like_gr(std::vector<cf> samples, double threshold_db, double alpha,
                   unsigned ramp, uint64_t first = 0) {
  sdrstream::dsp::PowerSquelch squelch(
      {.threshold_db = threshold_db, .alpha = alpha, .ramp = ramp});
  std::vector<sdrstream::dsp::Edge> edges;
  std::vector<void *> ptrs{samples.data()};
  squelch.process(v1::CF32, ptrs, samples.size(), std::nullopt, edges);
  Gated g{std::move(samples), {}};
  for (const auto &e : edges) {
    g.edges.emplace_back(first + e.index, e.kind == sdrstream::dsp::Edge::SOB
                                              ? "squelch_sob"
                                              : "squelch_eob");
  }
  return g;
}

std::vector<std::pair<uint64_t, std::string>> squelch_tags(RxCollector &rx) {
  std::vector<std::pair<uint64_t, std::string>> out;
  for (const auto &t : rx.tags()) {
    if (t.key == "squelch_sob" || t.key == "squelch_eob") {
      EXPECT_TRUE(t.value.has_nil()) << t.key;
      out.emplace_back(t.offset, t.key);
    }
  }
  return out;
}

TEST_F(RxTest, SquelchedStreamIsThePlainStreamGated) {
  constexpr size_t kItems = 40000;
  open("rx_mode: MANUAL, " + kAdsb + kOneChannel);
  const auto plain =
      create("plain", "wire_format: CF32, zmq: {socket: PUSH, tags: true}");
  EXPECT_FALSE(plain.has_squelch());
  const auto sq = create("sq", "wire_format: CF32, zmq: {socket: PUSH, tags: "
                               "true, squelch: {threshold_db: -20, alpha: "
                               "0.2, tags: true}}");
  ASSERT_TRUE(sq.has_squelch());
  EXPECT_DOUBLE_EQ(sq.squelch().alpha(), 0.2);
  const auto ramped =
      create("ramped", "wire_format: CF32, zmq: {socket: PUSH, tags: true, "
                       "squelch: {threshold_db: -20, alpha: 0.2, ramp: 4, "
                       "tags: true}}");
  const auto untagged =
      create("untagged", "wire_format: CF32, zmq: {socket: PUSH, tags: true, "
                         "squelch: {threshold_db: -20, alpha: 0.2}}");
  RxCollector a(plain.endpoints(0), 8);
  RxCollector b(sq.endpoints(0), 8);
  RxCollector r(ramped.endpoints(0), 8);
  RxCollector u(untagged.endpoints(0), 8);
  for (const auto *id : {"plain", "sq", "ramped", "untagged"}) {
    start(id);
  }
  ASSERT_TRUE(call("stream_command: {radio_id: r, mode: NUM_SAMPS_AND_DONE, "
                   "num_samples: " +
                   std::to_string(kItems) + "}")
                  .has_ok());
  for (auto *rx : {&a, &b, &r, &u}) {
    ASSERT_TRUE(rx->wait_items(kItems));
  }
  const auto da = a.contiguous(0, kItems);
  const auto db = b.contiguous(0, kItems);
  const auto dr = r.contiguous(0, kItems);
  const auto du = u.contiguous(0, kItems);
  ASSERT_TRUE(da && db && dr && du);
  const auto in = as_cf32(*da);
  const auto out = as_cf32(*db);

  // Closed samples are zero, open ones untouched, and the ADS-B frames are
  // a small part of the stream.
  size_t open_items = 0;
  for (size_t i = 0; i < kItems; ++i) {
    EXPECT_TRUE(out[i] == cf(0) || out[i] == in[i]) << i;
    open_items += out[i] != cf(0);
  }
  EXPECT_GT(open_items, 1000u);
  EXPECT_LT(open_items, kItems / 5);
  const auto tags = squelch_tags(b);
  EXPECT_GE(tags.size(), 2u * 18);
  for (const auto &[offset, key] : tags) {
    if (key == "squelch_sob") {
      EXPECT_NE(out[offset - 1], cf(0)) << offset;
    } else {
      EXPECT_EQ(out[offset], cf(0)) << offset;
      EXPECT_NE(in[offset], cf(0)) << offset;
    }
  }

  const auto want = gate_like_gr(in, -20, 0.2, 0);
  EXPECT_TRUE(out == want.samples);
  EXPECT_EQ(tags, want.edges);
  const auto want_ramped = gate_like_gr(in, -20, 0.2, 4);
  EXPECT_TRUE(as_cf32(*dr) == want_ramped.samples);
  EXPECT_EQ(squelch_tags(r), want_ramped.edges);
  EXPECT_TRUE(*du == *db);
  EXPECT_TRUE(squelch_tags(u).empty());
  // The other tags are as on the plain stream.
  EXPECT_EQ(offsets(b.tags("rx_time")), offsets(a.tags("rx_time")));
  EXPECT_EQ(offsets(b.tags("rx_eob")), offsets(a.tags("rx_eob")));
}

TEST_F(RxTest, SquelchGatesEveryChannelBeforeCompression) {
  constexpr size_t kItems = 40000;
  open("rx_mode: MANUAL, settings: {signal: adsb, adsb_interval_us: '2000', "
       "pair_skew: '1'}, " +
       kTwoChannels);
  const std::string common =
      "channels: [0, 1], layout: INTERLEAVED, wire_format: CS16, zmq: "
      "{socket: PUSH, tags: true, compression: {codec: ZSTD}";
  const auto plain = create("plain", common + "}");
  const auto sq0 = create(
      "sq0", common + ", squelch: {threshold_db: -20, tau: 5e-6, tags: true, "
                      "trigger_channel: 0}}");
  const auto sq1 = create(
      "sq1", common + ", squelch: {threshold_db: -20, tau: 5e-6, tags: true, "
                      "trigger_channel: 1}}");
  const auto max = create(
      "max", common + ", squelch: {threshold_db: -20, tau: 5e-6, tags: true}}");
  EXPECT_DOUBLE_EQ(sq0.squelch().alpha(),
                   sdrstream::dsp::alpha_from_tau(5e-6, kRate));
  EXPECT_DOUBLE_EQ(sq0.squelch().tau(), 5e-6);
  EXPECT_EQ(sq1.squelch().trigger_channel(), 1u);
  EXPECT_FALSE(max.squelch().has_trigger_channel());
  std::map<std::string, std::unique_ptr<RxCollector>> rx;
  for (const auto *id : {"plain", "sq0", "sq1", "max"}) {
    const auto &ep = std::string(id) == "plain" ? plain.endpoints(0)
                     : std::string(id) == "sq0" ? sq0.endpoints(0)
                     : std::string(id) == "sq1" ? sq1.endpoints(0)
                                                : max.endpoints(0);
    rx[id] = std::make_unique<RxCollector>(ep, 8, true, ZMQ_PULL,
                                           zstd_compression());
    start(id);
  }
  ASSERT_TRUE(call("stream_command: {radio_id: r, mode: NUM_SAMPS_AND_DONE, "
                   "num_samples: " +
                   std::to_string(kItems) + "}")
                  .has_ok());
  for (auto &[id, c] : rx) {
    ASSERT_TRUE(c->wait_items(kItems)) << id;
  }
  const auto in = rx["plain"]->contiguous(0, kItems);
  ASSERT_TRUE(in);
  std::map<std::string, size_t> nonzero;
  for (const auto *id : {"sq0", "sq1", "max"}) {
    const auto out = rx[id]->contiguous(0, kItems);
    ASSERT_TRUE(out) << id;
    // Both lanes of an item are gated together.
    const auto *o = reinterpret_cast<const uint32_t *>(out->data());
    const auto *p = reinterpret_cast<const uint32_t *>(in->data());
    for (size_t i = 0; i < kItems; ++i) {
      const bool closed = o[2 * i] == 0 && o[2 * i + 1] == 0;
      ASSERT_TRUE(closed ||
                  (o[2 * i] == p[2 * i] && o[2 * i + 1] == p[2 * i + 1]))
          << id << " " << i;
      nonzero[id] += !closed;
    }
  }
  // Channel 1 lags channel 0 by a sample, so its squelch does too; the
  // loudest of them opens with channel 0 and closes with channel 1.
  // Frames repeat every kFrameItems; the first and last may be cut by the
  // burst's edges, and the streams' edges of a frame differ by a sample,
  // so only frames between two points midway between frames are compared.
  constexpr uint64_t kFrameItems = 2000;
  const auto all0 = squelch_tags(*rx["sq0"]);
  const auto first_frame =
      std::find_if(all0.begin(), all0.end(), [&](const auto &t) {
        return t.second == "squelch_sob" && t.first >= kFrameItems / 2;
      });
  ASSERT_NE(first_frame, all0.end());
  const uint64_t lo = first_frame->first - kFrameItems / 2;
  const uint64_t hi =
      lo + (kItems - kFrameItems - lo) / kFrameItems * kFrameItems;
  const auto whole = [&](RxCollector &c) {
    auto tags = squelch_tags(c);
    std::erase_if(tags,
                  [&](const auto &t) { return t.first < lo || t.first >= hi; });
    return tags;
  };
  const auto t0 = whole(*rx["sq0"]);
  const auto t1 = whole(*rx["sq1"]);
  const auto tm = whole(*rx["max"]);
  ASSERT_EQ(t0.size(), t1.size());
  ASSERT_EQ(t0.size(), tm.size());
  ASSERT_GE(t0.size(), 2u * 16);
  for (size_t i = 0; i < t0.size(); ++i) {
    EXPECT_EQ(t1[i].first, t0[i].first + 1) << i;
    EXPECT_EQ(t1[i].second, t0[i].second) << i;
    EXPECT_GE(tm[i].first, t0[i].first) << i;
    EXPECT_LE(tm[i].first, t1[i].first) << i;
  }

  std::map<std::string, v1::StreamStats> stats;
  const auto deadline = std::chrono::steady_clock::now() + 5s;
  for (;;) {
    const auto status = core_->status();
    for (const auto &st : status.streams()) {
      stats[st.stream_id()] = st.stats();
    }
    const bool done = std::all_of(rx.begin(), rx.end(), [&](const auto &e) {
      return stats[e.first].wire_bytes() == e.second->wire_bytes();
    });
    if (done || std::chrono::steady_clock::now() > deadline) {
      break;
    }
    std::this_thread::sleep_for(10ms);
  }
  EXPECT_EQ(stats["plain"].squelch_opens(), 0u);
  EXPECT_EQ(stats["plain"].squelch_open_items(), 0u);
  for (const auto *id : {"sq0", "sq1", "max"}) {
    const auto &st = stats[id];
    EXPECT_EQ(st.items(), kItems) << id;
    EXPECT_EQ(st.bytes(), stats["plain"].bytes()) << id;
    // Mostly closed, the stream compresses to a fraction of the plain one.
    EXPECT_LT(st.wire_bytes() * 4, stats["plain"].wire_bytes()) << id;
    const auto all = squelch_tags(*rx[id]);
    const auto sobs = static_cast<uint64_t>(
        std::count_if(all.begin(), all.end(),
                      [](const auto &t) { return t.second == "squelch_sob"; }));
    EXPECT_GE(st.squelch_opens(), sobs) << id;
    EXPECT_LE(st.squelch_opens(), sobs + 1) << id;
    EXPECT_GE(st.squelch_open_items(), nonzero[id]) << id;
    EXPECT_LE(st.squelch_open_items(), nonzero[id] + 8) << id;
  }
}

TEST_F(RxTest, RestartClosesAnOpenSquelch) {
  open("rx_mode: MANUAL, " + kOneChannel);
  const auto cr =
      create("s", "wire_format: CF32, zmq: {socket: PUSH, tags: true, squelch: "
                  "{threshold_db: -20, alpha: 0.5, ramp: 2, tags: true}}");
  RxCollector rx(cr.endpoints(0), 8);
  const auto burst = [&](size_t n) {
    ASSERT_TRUE(call("stream_command: {radio_id: r, mode: NUM_SAMPS_AND_DONE, "
                     "num_samples: " +
                     std::to_string(n) + "}")
                    .has_ok());
  };
  start("s");
  burst(5000);
  ASSERT_TRUE(rx.wait_items(5000));
  // The tone keeps it open; a restart closes it and it opens again.
  ASSERT_TRUE(call("stream_stop: {stream_id: s}").has_ok());
  start("s");
  burst(5000);
  ASSERT_TRUE(rx.wait_items(10000));
  const auto tags = squelch_tags(rx);
  ASSERT_EQ(tags.size(), 3u);
  EXPECT_EQ(tags[0], std::make_pair(uint64_t{3}, std::string("squelch_sob")));
  const auto msgs = rx.messages();
  uint64_t second = 0;
  for (const auto &m : msgs) {
    if (m.n > 0 && m.offset >= 5000) {
      second = m.offset;
      break;
    }
  }
  ASSERT_GE(second, 5000u);
  EXPECT_EQ(tags[1], std::make_pair(second, std::string("squelch_eob")));
  EXPECT_EQ(tags[2], std::make_pair(second + 3, std::string("squelch_sob")));
  const auto data = rx.contiguous(second, 3);
  ASSERT_TRUE(data);
  EXPECT_EQ(as_cf32(*data)[0], cf(0));
}

TEST_F(RxTest, SquelchFollowsTheRate) {
  open(kAdsb + kOneChannel);
  const auto plain =
      create("plain", "wire_format: CF32, zmq: {socket: PUSH, tags: true}");
  // Alpha from tau and a hold in seconds, both recomputed at each rate.
  const auto sq = create(
      "sq", "wire_format: CF32, zmq: {socket: PUSH, tags: true, squelch: "
            "{threshold_db: -20, tau: 1e-5, hold: 2e-5, tags: true}}");
  EXPECT_DOUBLE_EQ(sq.squelch().alpha(),
                   sdrstream::dsp::alpha_from_tau(1e-5, kRate));
  EXPECT_DOUBLE_EQ(sq.squelch().hold(), 2e-5);
  RxCollector a(plain.endpoints(0), 8);
  RxCollector b(sq.endpoints(0), 8);
  start("plain");
  start("sq");
  ASSERT_TRUE(b.wait_items(20000));
  const auto r = call("at: {clock: DEVICE, rel_ns: 20000000}\n"
                      "radio_configure: {radio_id: r, channels: [{channel: 0, "
                      "rate: 2e6}]}");
  ASSERT_TRUE(r.has_configure()) << r.DebugString();
  ASSERT_TRUE(b.wait([](const auto &msgs) {
    std::optional<uint64_t> k;
    uint64_t end = 0;
    for (const auto &m : msgs) {
      for (const auto &t : m.tags) {
        if (t.key == "rx_rate" && t.value.d() == 2e6 && !k) {
          k = t.offset;
        }
      }
      end = m.offset + m.n;
    }
    return k && end > *k + 40000;
  }));
  ASSERT_TRUE(call("stream_stop: {stream_id: sq}").has_ok());
  const auto msgs = b.messages();
  const auto first = msgs.front().offset;
  const auto last = msgs.back().offset + msgs.back().n;
  ASSERT_TRUE(a.wait_items(last));
  const auto in = a.contiguous(first, last - first);
  const auto out = b.contiguous(first, last - first);
  ASSERT_TRUE(in && out);
  const auto rates = b.tags("rx_rate");
  const auto faster =
      std::find_if(rates.begin(), rates.end(),
                   [](const auto &t) { return t.value.d() == 2e6; });
  ASSERT_NE(faster, rates.end());
  const uint64_t k = faster->offset;
  EXPECT_DOUBLE_EQ(rates.front().value.d(), kRate);

  auto samples = as_cf32(*in);
  sdrstream::dsp::PowerSquelch squelch(
      {.threshold_db = -20,
       .alpha = sdrstream::dsp::alpha_from_tau(1e-5, kRate),
       .hold = 20});
  std::vector<sdrstream::dsp::Edge> edges;
  std::vector<std::pair<uint64_t, std::string>> want;
  const auto run = [&](size_t from, size_t to) {
    edges.clear();
    std::vector<void *> ptrs{samples.data() + from};
    squelch.process(v1::CF32, ptrs, to - from, std::nullopt, edges);
    for (const auto &e : edges) {
      want.emplace_back(first + from + e.index,
                        e.kind == sdrstream::dsp::Edge::SOB ? "squelch_sob"
                                                            : "squelch_eob");
    }
  };
  run(0, k - first);
  squelch.set_alpha(sdrstream::dsp::alpha_from_tau(1e-5, 2e6));
  squelch.set_hold(40);
  run(k - first, samples.size());
  EXPECT_TRUE(as_cf32(*out) == samples);
  // Messages sent as the stream stopped may arrive after those compared.
  auto got = squelch_tags(b);
  std::erase_if(got, [&](const auto &t) { return t.first >= last; });
  EXPECT_EQ(got, want);
  EXPECT_GT(want.size(), 20u);
}

// An extended squelch run over samples by the library: analysed whole,
// flushed, then gated, with its edges as absolute offsets from first.
Gated gate_ahead(std::vector<cf> samples,
                 const sdrstream::dsp::SquelchConfig &c, uint64_t first = 0) {
  sdrstream::dsp::PowerSquelch squelch(c);
  std::vector<void *> ptrs{samples.data()};
  squelch.analyse(v1::CF32, ptrs, samples.size(), std::nullopt);
  squelch.flush();
  std::vector<sdrstream::dsp::Edge> edges;
  squelch.gate(v1::CF32, ptrs, samples.size(), edges);
  Gated g{std::move(samples), {}};
  for (const auto &e : edges) {
    g.edges.emplace_back(first + e.index, e.kind == sdrstream::dsp::Edge::SOB
                                              ? "squelch_sob"
                                              : "squelch_eob");
  }
  return g;
}

// Every message's items follow the previous message's, none repeated.
void expect_contiguous(RxCollector &rx) {
  std::optional<uint64_t> end;
  for (const auto &m : rx.messages()) {
    if (m.n == 0) {
      continue;
    }
    if (end) {
      EXPECT_EQ(m.offset, *end);
    }
    end = m.offset + m.n;
  }
}

const std::string kAhead =
    "reference: NOISE_FLOOR, threshold_db: 10, tau: 1e-6, hold: 8e-6, pre: "
    "1e-5, min_open: 1.25e-4, noise_window: 0.01, tags: true";

TEST_F(RxTest, SquelchAheadKeepsOffsetsAndTags) {
  constexpr size_t kItems = 40000;
  open("rx_mode: MANUAL, " + kAdsb + kOneChannel);
  const auto plain =
      create("plain", "wire_format: CF32, zmq: {socket: PUSH, tags: true}");
  const auto sq = create("sq", "wire_format: CF32, zmq: {socket: PUSH, tags: "
                               "true, squelch: {" +
                                   kAhead + "}}");
  const auto packed =
      create("packed", "wire_format: CF32, zmq: {socket: PUSH, tags: true, "
                       "items_per_message: 777, squelch: {" +
                           kAhead + "}}");
  ASSERT_TRUE(sq.has_squelch());
  EXPECT_EQ(sq.squelch().reference(), v1::Squelch::NOISE_FLOOR);
  EXPECT_DOUBLE_EQ(sq.squelch().noise_window(), 0.01);
  EXPECT_DOUBLE_EQ(sq.squelch().pre(), 1e-5);
  EXPECT_DOUBLE_EQ(sq.squelch().min_open(), 1.25e-4);
  RxCollector a(plain.endpoints(0), 8);
  RxCollector b(sq.endpoints(0), 8);
  RxCollector p(packed.endpoints(0), 8);
  for (const auto *id : {"plain", "sq", "packed"}) {
    start(id);
  }
  ASSERT_TRUE(call("stream_command: {radio_id: r, mode: NUM_SAMPS_AND_DONE, "
                   "num_samples: " +
                   std::to_string(kItems) + "}")
                  .has_ok());
  // The burst's end makes the stream idle, which sends the held items.
  for (auto *rx : {&a, &b, &p}) {
    ASSERT_TRUE(rx->wait_items(kItems));
  }
  const auto da = a.contiguous(0, kItems);
  const auto db = b.contiguous(0, kItems);
  const auto dp = p.contiguous(0, kItems);
  ASSERT_TRUE(da && db && dp);
  for (auto *rx : {&b, &p}) {
    expect_contiguous(*rx);
  }
  const auto in = as_cf32(*da);
  const auto want =
      gate_ahead(in, {.threshold_db = 10,
                      .alpha = sdrstream::dsp::alpha_from_tau(1e-6, kRate),
                      .hold = 8,
                      .reference = sdrstream::dsp::Reference::NOISE_FLOOR,
                      .noise_block = 50,
                      .noise_blocks = 200,
                      .pre = 10,
                      .min_open = 125});
  EXPECT_TRUE(as_cf32(*db) == want.samples);
  EXPECT_TRUE(*dp == *db);
  EXPECT_EQ(squelch_tags(b), want.edges);
  EXPECT_EQ(squelch_tags(p), want.edges);
  // Open while the floor is learnt (and through a frame under way when it
  // is), then for each frame alone, from pre items ahead of it.
  ASSERT_GE(want.edges.size(), 2u * 10);
  EXPECT_EQ(want.edges[0],
            std::make_pair(uint64_t{0}, std::string("squelch_sob")));
  EXPECT_EQ(want.edges[1].second, "squelch_eob");
  EXPECT_GE(want.edges[1].first, 10000u);
  EXPECT_LE(want.edges[1].first, 10000u + 125u + 120u);
  for (size_t i = 2; i + 1 < want.edges.size(); i += 2) {
    const auto open = want.edges[i].first;
    // At least pre and min_open; the hold follows the frame's last pulse.
    EXPECT_GE(want.edges[i + 1].first - open, 10u + 125u) << open;
    EXPECT_LE(want.edges[i + 1].first - open, 10u + 120u + 8u + 5u) << open;
    EXPECT_EQ(in[open + 9], cf(want.samples[open + 9])) << open;
    EXPECT_LT(std::abs(in[open + 9]), 0.05f) << open;
  }
  // Other tags are where they are on the plain stream.
  for (auto *rx : {&b, &p}) {
    EXPECT_EQ(offsets(rx->tags("rx_time")), offsets(a.tags("rx_time")));
    EXPECT_EQ(offsets(rx->tags("rx_rate")), offsets(a.tags("rx_rate")));
    EXPECT_EQ(offsets(rx->tags("rx_eob")), offsets(a.tags("rx_eob")));
  }

  std::optional<v1::StreamStats> stats;
  const auto deadline = std::chrono::steady_clock::now() + 5s;
  while (std::chrono::steady_clock::now() < deadline) {
    const auto status = core_->status();
    for (const auto &st : status.streams()) {
      if (st.stream_id() == "sq" && st.stats().items() == kItems) {
        stats = st.stats();
      }
    }
    if (stats) {
      break;
    }
    std::this_thread::sleep_for(10ms);
  }
  ASSERT_TRUE(stats);
  ASSERT_TRUE(stats->has_squelch_noise_floor_db());
  EXPECT_LT(stats->squelch_noise_floor_db(), -35.0);
  EXPECT_GT(stats->squelch_noise_floor_db(), -50.0);
  // A frame under way at the burst's end has a squelch_sob without its
  // squelch_eob.
  EXPECT_EQ(stats->squelch_opens(),
            static_cast<uint64_t>(std::count_if(
                want.edges.begin(), want.edges.end(),
                [](const auto &e) { return e.second == "squelch_sob"; })));
  const auto status = core_->status();
  for (const auto &st : status.streams()) {
    if (st.stream_id() == "plain") {
      EXPECT_FALSE(st.stats().has_squelch_noise_floor_db());
    }
  }
}

TEST_F(RxTest, SquelchAheadSendsHeldItemsOnStop) {
  open(kAdsb + kOneChannel);
  const auto plain =
      create("plain", "wire_format: CF32, zmq: {socket: PUSH, tags: true}");
  const auto sq = create(
      "sq", "wire_format: CF32, zmq: {socket: PUSH, tags: true, squelch: "
            "{threshold_db: -20, alpha: 0.5, pre: 1e-3, tags: true}}");
  RxCollector a(plain.endpoints(0), 8);
  RxCollector b(sq.endpoints(0), 8);
  start("plain");
  start("sq");
  ASSERT_TRUE(b.wait_items(20000));
  ASSERT_TRUE(call("stream_stop: {stream_id: sq}").has_ok());
  // The held items follow the stop: the stream ends where a chunk did.
  std::vector<RxMessage> msgs;
  uint64_t end = 0;
  std::set<uint64_t> ends;
  const auto deadline = std::chrono::steady_clock::now() + 10s;
  while (!ends.count(end) && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(20ms);
    msgs = b.messages();
    ASSERT_FALSE(msgs.empty());
    end = msgs.back().offset + msgs.back().n;
    for (const auto &m : a.messages()) {
      ends.insert(m.offset + m.n);
    }
  }
  EXPECT_TRUE(ends.count(end)) << end;
  expect_contiguous(b);
  const auto first = msgs.front().offset;
  const auto in = a.contiguous(first, end - first);
  const auto out = b.contiguous(first, end - first);
  ASSERT_TRUE(in && out);
  const auto want = gate_ahead(
      as_cf32(*in), {.threshold_db = -20, .alpha = 0.5, .pre = 1000}, first);
  EXPECT_TRUE(as_cf32(*out) == want.samples);
  EXPECT_EQ(squelch_tags(b), want.edges);
  EXPECT_GE(want.edges.size(), 10u);
}

TEST_F(RxTest, SquelchAheadFollowsTheRate) {
  open(kAdsb + kOneChannel);
  const auto plain =
      create("plain", "wire_format: CF32, zmq: {socket: PUSH, tags: true}");
  const auto sq = create(
      "sq", "wire_format: CF32, zmq: {socket: PUSH, tags: true, squelch: "
            "{reference: NOISE_FLOOR, threshold_db: 10, tau: 1e-5, hold: "
            "2e-5, pre: 1e-5, min_open: 5e-5, noise_window: 0.01, tags: "
            "true}}");
  RxCollector a(plain.endpoints(0), 8);
  RxCollector b(sq.endpoints(0), 8);
  start("plain");
  start("sq");
  ASSERT_TRUE(b.wait_items(20000));
  const auto r = call("at: {clock: DEVICE, rel_ns: 20000000}\n"
                      "radio_configure: {radio_id: r, channels: [{channel: 0, "
                      "rate: 2e6}]}");
  ASSERT_TRUE(r.has_configure()) << r.DebugString();
  ASSERT_TRUE(b.wait([](const auto &msgs) {
    std::optional<uint64_t> k;
    uint64_t end = 0;
    for (const auto &m : msgs) {
      for (const auto &t : m.tags) {
        if (t.key == "rx_rate" && t.value.d() == 2e6 && !k) {
          k = t.offset;
        }
      }
      end = m.offset + m.n;
    }
    return k && end > *k + 40000;
  }));
  ASSERT_TRUE(call("stream_stop: {stream_id: sq}").has_ok());
  const auto msgs = b.messages();
  const auto first = msgs.front().offset;
  const auto last = msgs.back().offset + msgs.back().n;
  ASSERT_TRUE(a.wait_items(last));
  const auto in = a.contiguous(first, last - first);
  const auto out = b.contiguous(first, last - first);
  ASSERT_TRUE(in && out);
  const auto rates = b.tags("rx_rate");
  const auto faster =
      std::find_if(rates.begin(), rates.end(),
                   [](const auto &t) { return t.value.d() == 2e6; });
  ASSERT_NE(faster, rates.end());
  const uint64_t k = faster->offset;

  // At each rate: pre, min_open, hold, alpha and the noise block in items;
  // the same number of blocks, so the history carries over.
  auto samples = as_cf32(*in);
  sdrstream::dsp::PowerSquelch squelch(
      {.threshold_db = 10,
       .alpha = sdrstream::dsp::alpha_from_tau(1e-5, kRate),
       .hold = 20,
       .reference = sdrstream::dsp::Reference::NOISE_FLOOR,
       .noise_block = 50,
       .noise_blocks = 200,
       .pre = 10,
       .min_open = 50});
  std::vector<void *> ptrs{samples.data()};
  std::vector<void *> rest{samples.data() + (k - first)};
  squelch.analyse(v1::CF32, ptrs, k - first, std::nullopt);
  squelch.set_alpha(sdrstream::dsp::alpha_from_tau(1e-5, 2e6));
  squelch.set_hold(40);
  squelch.set_pre(20);
  squelch.set_min_open(100);
  squelch.set_noise_window(100, 200);
  squelch.analyse(v1::CF32, rest, samples.size() - (k - first), std::nullopt);
  squelch.flush();
  std::vector<sdrstream::dsp::Edge> edges;
  squelch.gate(v1::CF32, ptrs, samples.size(), edges);
  std::vector<std::pair<uint64_t, std::string>> want;
  for (const auto &e : edges) {
    want.emplace_back(first + e.index, e.kind == sdrstream::dsp::Edge::SOB
                                           ? "squelch_sob"
                                           : "squelch_eob");
  }
  // Messages sent as the stream stopped (with the held items) may arrive
  // after those compared, so the last pre items are left out.
  const size_t compared = samples.size() - 20;
  const auto got_samples = as_cf32(*out);
  EXPECT_TRUE(std::equal(got_samples.begin(),
                         got_samples.begin() + static_cast<long>(compared),
                         samples.begin()));
  auto got = squelch_tags(b);
  std::erase_if(got,
                [&](const auto &t) { return t.first >= first + compared; });
  std::erase_if(want,
                [&](const auto &t) { return t.first >= first + compared; });
  EXPECT_EQ(got, want);
  EXPECT_GT(want.size(), 20u);
  expect_contiguous(b);
}

TEST(SquelchConfig, SecondsAsItemsAtTheRate) {
  v1::Squelch sq;
  sdrstream::yaml_text_to_message(
      "{reference: NOISE_FLOOR, threshold_db: 9, tau: 1e-6, hold: 8e-6, "
      "pre: 1e-9, min_open: 1.25e-4}",
      sq);
  auto c = sdrstreamd::squelch_config(sq, 2.4e6);
  EXPECT_EQ(c.threshold_db, 9.0);
  EXPECT_DOUBLE_EQ(c.alpha, sdrstream::dsp::alpha_from_tau(1e-6, 2.4e6));
  EXPECT_EQ(c.hold, 19u);
  EXPECT_EQ(c.pre, 1u);
  EXPECT_EQ(c.min_open, 300u);
  EXPECT_EQ(c.reference, sdrstream::dsp::Reference::NOISE_FLOOR);
  EXPECT_EQ(c.noise_block, 120u);
  EXPECT_EQ(c.noise_blocks, 10000u);
  // At low rates a block is at least 16 items; the window still covers
  // noise_window.
  sq.set_noise_window(2.0);
  c = sdrstreamd::squelch_config(sq, 48e3);
  EXPECT_EQ(c.noise_block, 16u);
  EXPECT_EQ(c.noise_blocks, 6000u);
  sq.set_pre(0);
  sq.set_alpha(0.25);
  c = sdrstreamd::squelch_config(sq, 1e6);
  EXPECT_EQ(c.pre, 0u);
  EXPECT_EQ(c.alpha, 0.25);
}

// The adsb preset at 2.4 Msps rarely opens on complex Gaussian noise once
// the floor is known, and a threshold a little lower opens far more.
TEST(SquelchPreset, AdsbRarelyOpensOnNoise) {
  constexpr double kAdsbRate = 2.4e6;
  const auto preset = sdrstream::ctl::squelch_preset("adsb");
  const auto open_fraction = [&](double threshold_db) {
    auto sq = sdrstreamd::resolve_squelch(preset, {0}, kAdsbRate);
    sq.set_threshold_db(threshold_db);
    sq.set_alpha(0);
    const auto c = sdrstreamd::squelch_config(sq, kAdsbRate);
    sdrstream::dsp::PowerSquelch squelch(c);
    const size_t warm = size_t{c.noise_block} * c.noise_blocks;
    const size_t items = warm + static_cast<size_t>(kAdsbRate);
    std::mt19937 rng(1090);
    std::normal_distribution<float> noise(0.0f, 0.01f);
    std::vector<cf> chunk(1u << 16);
    std::vector<sdrstream::dsp::Edge> edges;
    std::vector<void *> ptrs{chunk.data()};
    for (size_t done = 0; done < items; done += chunk.size()) {
      for (auto &v : chunk) {
        v = cf(noise(rng), noise(rng));
      }
      squelch.analyse(v1::CF32, ptrs, chunk.size(), std::nullopt);
      squelch.gate(v1::CF32, ptrs, squelch.ready(), edges);
    }
    EXPECT_NEAR(*squelch.noise_floor_db(), 10 * std::log10(2e-4), 0.2);
    return static_cast<double>(squelch.passed() - warm) /
           static_cast<double>(items - warm);
  };
  EXPECT_LT(open_fraction(preset.threshold_db()), 0.005);
  EXPECT_GT(open_fraction(preset.threshold_db() - 2), 0.02);
}

TEST_F(RxTest, InvalidSquelchIsRejected) {
  open(kTwoChannels);
  const auto bad = [&](const std::string &squelch) {
    return error("stream_create: {stream_id: x, radio_id: r, channels: [0], "
                 "zmq: {squelch: {" +
                 squelch + "}}}");
  };
  EXPECT_EQ(bad("threshold_db: .nan, alpha: 0.1"), v1::Error::INVALID_ARGUMENT);
  EXPECT_EQ(bad("threshold_db: .inf, alpha: 0.1"), v1::Error::INVALID_ARGUMENT);
  EXPECT_EQ(bad("alpha: 1.5"), v1::Error::INVALID_ARGUMENT);
  EXPECT_EQ(bad("alpha: -0.5"), v1::Error::INVALID_ARGUMENT);
  EXPECT_EQ(bad("alpha: 0"), v1::Error::INVALID_ARGUMENT);
  EXPECT_EQ(bad("tau: -1"), v1::Error::INVALID_ARGUMENT);
  EXPECT_EQ(bad("alpha: 0.1, hold: -1"), v1::Error::INVALID_ARGUMENT);
  EXPECT_EQ(bad("alpha: 0.1, ramp: 2000000"), v1::Error::INVALID_ARGUMENT);
  EXPECT_EQ(bad("alpha: 0.1, trigger_channel: 1"), v1::Error::INVALID_ARGUMENT);
  for (const auto *field :
       {"pre: -1", "pre: .nan", "pre: 1.5", "pre: 1e-5, ramp: 2",
        "min_open: -1", "min_open: .inf", "noise_window: -1",
        "noise_window: .nan", "noise_window: 11"}) {
    EXPECT_EQ(bad(std::string("alpha: 0.1, ") + field),
              v1::Error::INVALID_ARGUMENT)
        << field;
  }
  EXPECT_EQ(error("stream_create: {stream_id: x, radio_id: r, direction: TX, "
                  "zmq: {squelch: {alpha: 0.1}}}"),
            v1::Error::UNSUPPORTED);
  EXPECT_EQ(core_->status().streams_size(), 0);
  const auto ok = create("ok", "channels: [0, 1], zmq: {squelch: {alpha: 1, "
                               "trigger_channel: 1}}");
  EXPECT_EQ(ok.squelch().trigger_channel(), 1u);
  EXPECT_DOUBLE_EQ(ok.squelch().alpha(), 1.0);
  EXPECT_EQ(ok.squelch().reference(), v1::Squelch::ABSOLUTE);
  EXPECT_EQ(ok.squelch().noise_window(), 0.0);

  // Without a rate, what is in seconds cannot be applied.
  const auto code = [](const std::string &yaml, double rate) {
    v1::Squelch sq;
    sdrstream::yaml_text_to_message(yaml, sq);
    try {
      sdrstreamd::resolve_squelch(sq, {0}, rate);
    } catch (const sdrstreamd::CommandError &e) {
      return e.code();
    }
    return v1::Error::CODE_UNSPECIFIED;
  };
  for (const auto *yaml :
       {"{alpha: 0.1, reference: NOISE_FLOOR}", "{alpha: 0.1, pre: 1e-5}",
        "{alpha: 0.1, min_open: 1e-5}", "{tau: 1e-5}"}) {
    EXPECT_EQ(code(yaml, 0), v1::Error::FAILED_PRECONDITION) << yaml;
    EXPECT_EQ(code(yaml, 1e6), v1::Error::CODE_UNSPECIFIED) << yaml;
  }
  v1::Squelch odd;
  odd.set_alpha(0.1);
  odd.set_reference(static_cast<v1::Squelch::Reference>(7));
  EXPECT_THROW(sdrstreamd::check_squelch(odd, {0}), sdrstreamd::CommandError);
  v1::Squelch noise;
  noise.set_alpha(0.1);
  noise.set_reference(v1::Squelch::NOISE_FLOOR);
  EXPECT_DOUBLE_EQ(sdrstreamd::resolve_squelch(noise, {0}, 1e6).noise_window(),
                   0.5);
}

TEST_F(RxTest, DeviceTimedTuneTagsTheSampleWhereItTookEffect) {
  open("settings: {tone_freq: '100.2e6'}, " + kOneChannel);
  const auto cr = create("s", "zmq: {socket: PUSH, tags: true}");
  EXPECT_EQ(cr.item_size(), 4u);
  RxCollector rx(cr.endpoints(0), 4);
  start("s");
  ASSERT_TRUE(rx.wait_items(5000));
  const auto t = call("at: {clock: DEVICE, rel_ns: 50000000}\n"
                      "tags: [{key: tuned, value: {s: here}}]\n"
                      "tune: {radio_id: r, freq: 100.1e6}");
  ASSERT_TRUE(t.has_tune()) << t.DebugString();
  EXPECT_EQ(t.execution().mode(), v1::Execution::DEVICE_TIMED);
  const int64_t at = t.execution().device_time_ns();
  ASSERT_TRUE(rx.wait([](const std::vector<RxMessage> &msgs) {
    std::optional<uint64_t> k;
    uint64_t end = 0;
    for (const auto &m : msgs) {
      for (const auto &tag : m.tags) {
        if (tag.key == "rx_freq" && tag.value.d() == 100.1e6) {
          k = tag.offset;
        }
      }
      end = m.offset + m.n;
    }
    return k && end > *k + 500;
  }));
  const auto freqs = rx.tags("rx_freq");
  ASSERT_EQ(freqs.size(), 2u);
  const auto k = freqs[1].offset;
  const auto tuned = rx.tags("tuned");
  ASSERT_EQ(tuned.size(), 1u);
  EXPECT_EQ(tuned[0].offset, k);
  EXPECT_EQ(tuned[0].value.s(), "here");
  const auto times = rx.tags("rx_time");
  ASSERT_EQ(times.size(), 1u);
  const auto n0 = index_of(times[0]);
  EXPECT_EQ(n0 + static_cast<int64_t>(k), sim::sampleIndexAt(at, kRate));
  const auto before = rx.contiguous(k - 300, 300);
  const auto after = rx.contiguous(k, 300);
  ASSERT_TRUE(before && after);
  EXPECT_EQ(mismatches(*before, v1::CS16, 300,
                       tone(0, n0 + static_cast<int64_t>(k) - 300, 0, 200e3)),
            0u);
  EXPECT_EQ(mismatches(*after, v1::CS16, 300,
                       tone(0, n0 + static_cast<int64_t>(k), 0, 100e3)),
            0u);
}

TEST_F(RxTest, TagsWhileStreamingRideOnTheNextItem) {
  open();
  const auto cr = create("s", "zmq: {socket: PUSH, tags: true}");
  RxCollector rx(cr.endpoints(0), 4);
  start("s");
  ASSERT_TRUE(rx.wait_items(3000));
  ASSERT_TRUE(call("tags: [{key: req, value: {s: x}}]\n"
                   "tune: {radio_id: r, freq: 101e6}")
                  .has_tune());
  const auto b = call("barrier: {radio_id: r, mark_streams: true}");
  ASSERT_TRUE(rx.wait_tag("sdrstream_marker"));
  ASSERT_TRUE(rx.wait_tag("req"));
  for (const auto *key : {"req", "sdrstream_marker"}) {
    SCOPED_TRACE(key);
    const auto m = rx.message_with(key);
    ASSERT_TRUE(m);
    EXPECT_GT(m->n, 0u);
    EXPECT_EQ(rx.tags(key).size(), 1u);
    EXPECT_EQ(rx.tags(key)[0].offset, m->offset);
  }
  EXPECT_EQ(rx.tags("sdrstream_marker")[0].value.u(), b.barrier().marker_id());
  const auto freqs = rx.tags("rx_freq");
  ASSERT_EQ(freqs.size(), 2u);
  EXPECT_EQ(freqs[1].offset, rx.tags("req")[0].offset);
  EXPECT_DOUBLE_EQ(freqs[1].value.d(), 101e6);
  EXPECT_EQ(rx.tags_outside_items(), 0u);
  for (const auto &m : rx.messages()) {
    EXPECT_GT(m.n, 0u);
  }
}

TEST_F(RxTest, ManualBurstsEndWithEobAndCarryRequestTags) {
  open("rx_mode: MANUAL, " + kOneChannel);
  const auto cr = create("s", "zmq: {socket: PUSH, tags: true}");
  RxCollector rx(cr.endpoints(0), 4);
  start("s");
  auto r = call("tags: [{key: first, value: {u: 7}}]\n"
                "stream_command: {radio_id: r, mode: NUM_SAMPS_AND_DONE, "
                "num_samples: 5000}");
  ASSERT_TRUE(r.has_ok()) << r.DebugString();
  ASSERT_TRUE(rx.wait_items(5000));
  call("stream_command: {radio_id: r, mode: NUM_SAMPS_AND_DONE, num_samples: "
       "3000}");
  ASSERT_TRUE(rx.wait_items(8000));
  const auto times = rx.tags("rx_time");
  EXPECT_EQ(offsets(times), (std::vector<uint64_t>{0, 5000}));
  EXPECT_EQ(offsets(rx.tags("rx_eob")), (std::vector<uint64_t>{4999, 7999}));
  const auto first = rx.tags("first");
  ASSERT_EQ(first.size(), 1u);
  EXPECT_EQ(first[0].offset, 0u);
  EXPECT_EQ(first[0].value.u(), 7u);
  EXPECT_GT(rx.message_with("first")->n, 0u);
  EXPECT_EQ(rx.tags_outside_items(), 0u);
  ASSERT_EQ(times.size(), 2u);
  EXPECT_GE(index_of(times[1]) - index_of(times[0]), 5000);
  for (size_t b = 0; b < 2; ++b) {
    const auto data = rx.contiguous(times[b].offset, 3000);
    ASSERT_TRUE(data);
    EXPECT_EQ(mismatches(*data, v1::CS16, 3000, tone(0, index_of(times[b]))),
              0u);
  }
}

TEST_F(RxTest, ChainedBurstsAreContiguous) {
  open("rx_mode: MANUAL, " + kOneChannel);
  const auto cr = create("s", "zmq: {socket: PUSH, tags: true}");
  RxCollector rx(cr.endpoints(0), 4);
  start("s");
  const auto now = call("get_time: {radio_id: r}").time().device_time_ns();
  const auto at = now + 50000000;
  auto r = call("at: {clock: DEVICE, abs_ns: " + std::to_string(at) +
                "}\nstream_command: {radio_id: r, mode: NUM_SAMPS_AND_MORE, "
                "num_samples: 3000}");
  EXPECT_EQ(r.execution().mode(), v1::Execution::DEVICE_TIMED);
  call("stream_command: {radio_id: r, mode: NUM_SAMPS_AND_MORE, num_samples: "
       "3000}");
  call("stream_command: {radio_id: r, mode: NUM_SAMPS_AND_DONE, num_samples: "
       "2000}");
  ASSERT_TRUE(rx.wait_items(8000));
  ASSERT_TRUE(rx.wait_tag("rx_eob"));
  const auto times = rx.tags("rx_time");
  ASSERT_EQ(times.size(), 1u);
  EXPECT_EQ(index_of(times[0]), sim::sampleIndexAt(at, kRate));
  EXPECT_EQ(offsets(rx.tags("rx_eob")), std::vector<uint64_t>{7999});
  EXPECT_TRUE(rx.tags("rx_error").empty());
  const auto data = rx.contiguous(0, 8000);
  ASSERT_TRUE(data);
  EXPECT_EQ(mismatches(*data, v1::CS16, 8000, tone(0, index_of(times[0]))), 0u);
}

TEST_F(RxTest, BrokenChainLateAndDrainToMarker) {
  open("rx_mode: MANUAL, " + kOneChannel);
  const auto cr = create("s", "zmq: {socket: PUSH, tags: true}");
  RxCollector rx(cr.endpoints(0), 4);
  start("s");
  call("stream_command: {radio_id: r, mode: NUM_SAMPS_AND_MORE, num_samples: "
       "2000}");
  ASSERT_TRUE(rx.wait_tag("rx_error"));
  auto errors = rx.tags("rx_error");
  ASSERT_EQ(errors.size(), 1u);
  EXPECT_EQ(error_kind(errors[0]), "broken_chain");
  EXPECT_EQ(errors[0].offset, 2000u);
  EXPECT_EQ(rx.items(), 2000u);
  EXPECT_TRUE(c_.notice([](const v1::Notice &n) {
    return n.burst_error().kind() == v1::BurstError::BROKEN_CHAIN &&
           n.radio_id() == "r";
  }));

  const auto now = call("get_time: {radio_id: r}").time().device_time_ns();
  const auto past = now - 1000000;
  call("at: {clock: DEVICE, abs_ns: " + std::to_string(past) +
       "}\nstream_command: {radio_id: r, mode: NUM_SAMPS_AND_DONE, "
       "num_samples: 1000}");
  ASSERT_TRUE(rx.wait_tag("rx_error", 2));
  errors = rx.tags("rx_error");
  ASSERT_EQ(errors.size(), 2u);
  EXPECT_EQ(error_kind(errors[1]), "late");
  EXPECT_EQ(errors[1].offset, 2000u);
  EXPECT_EQ(wire::time_ns(errors[1].value.dict().items().at("time")), past);
  EXPECT_TRUE(c_.notice([](const v1::Notice &n) {
    return n.burst_error().kind() == v1::BurstError::LATE;
  }));

  call("stream_command: {radio_id: r, mode: STOP}");
  const auto b = call("barrier: {radio_id: r, level: DEVICE, mark_streams: "
                      "true}");
  ASSERT_TRUE(b.has_barrier()) << b.DebugString();
  EXPECT_EQ(b.barrier().reached(), v1::Barrier::DEVICE);
  const auto marker = b.barrier().marker_id();
  EXPECT_GT(marker, 0u);
  ASSERT_TRUE(rx.wait_tag("sdrstream_marker"));
  const auto marks = rx.tags("sdrstream_marker");
  ASSERT_EQ(marks.size(), 1u);
  EXPECT_EQ(marks[0].value.u(), marker);
  EXPECT_EQ(marks[0].offset, 2000u);
  EXPECT_EQ(rx.message_with("sdrstream_marker")->n, 0u);
  for (const auto &m : rx.messages()) {
    if (!m.tags.empty() && m.tags[0].key == "rx_error") {
      EXPECT_EQ(m.n, 0u);
    }
  }

  call("at: {clock: DEVICE, rel_ns: 30000000}\nstream_command: {radio_id: "
       "r, mode: NUM_SAMPS_AND_DONE, num_samples: 1000}");
  ASSERT_TRUE(rx.wait_items(3000));
  ASSERT_TRUE(rx.wait_tag("rx_eob"));
  EXPECT_EQ(offsets(rx.tags("rx_time")), (std::vector<uint64_t>{0, 2000}));
  EXPECT_EQ(offsets(rx.tags("rx_eob")), std::vector<uint64_t>{2999});
  EXPECT_EQ(rx.tags_outside_items(), 0u);
}

TEST_F(RxTest, OverflowTagsAnErrorAndTheTimeAfterTheGap) {
  open("settings: {overflow_every: '4'}, " + kOneChannel);
  const auto cr = create("s", "zmq: {socket: PUSH, tags: true}");
  RxCollector rx(cr.endpoints(0), 4);
  start("s");
  ASSERT_TRUE(rx.wait_tag("rx_error", 2));
  const auto errors = rx.tags("rx_error");
  const auto times = rx.tags("rx_time");
  ASSERT_GE(times.size(), 2u);
  EXPECT_EQ(error_kind(errors[0]), "overflow");
  const auto k = errors[0].offset;
  EXPECT_GT(k, 0u);
  EXPECT_EQ(times[1].offset, k);
  const auto carrier = rx.message_with("rx_error");
  ASSERT_TRUE(carrier);
  EXPECT_GT(carrier->n, 0u);
  EXPECT_EQ(carrier->offset, k);
  EXPECT_TRUE(std::any_of(
      carrier->tags.begin(), carrier->tags.end(),
      [&](const wire::Tag &t) { return t.key == "rx_time" && t.offset == k; }));
  EXPECT_EQ(rx.tags_outside_items(), 0u);
  const auto n0 = index_of(times[0]);
  EXPECT_EQ(
      sim::sampleIndexAt(
          wire::time_ns(errors[0].value.dict().items().at("time")), kRate),
      n0 + static_cast<int64_t>(k));
  EXPECT_EQ(index_of(times[1]), n0 + static_cast<int64_t>(k) + 2040);
  const auto data = rx.contiguous(k, 1000);
  ASSERT_TRUE(data);
  EXPECT_EQ(mismatches(*data, v1::CS16, 1000, tone(0, index_of(times[1]))), 0u);
  EXPECT_TRUE(c_.notice([](const v1::Notice &n) {
    return n.burst_error().kind() == v1::BurstError::OVERFLOW;
  }));
  EXPECT_GE(core_->status().streams(0).stats().overflows(), 1u);
}

TEST_F(RxTest, TwoChannelsInterleavedAndSeparateAreAligned) {
  open("settings: {pair_skew: '1'}, " + kOneChannel);
  const auto il = create("il", "channels: [0, 1], layout: INTERLEAVED, zmq: "
                               "{socket: PUSH, tags: true}");
  EXPECT_EQ(il.item_size(), 8u);
  EXPECT_TRUE(c_.notice([](const v1::Notice &n) {
    return n.has_streamer_reopened() &&
           n.streamer_reopened().channels_size() == 2;
  }));
  const auto sep = create("sep", "channels: [0, 1], layout: SEPARATE, zmq: "
                                 "{socket: PUSH, tags: true}");
  ASSERT_EQ(sep.endpoints_size(), 2);
  EXPECT_EQ(sep.item_size(), 4u);
  EXPECT_EQ(core_->status().radios(0).rx_channels_size(), 2);
  RxCollector rx_il(il.endpoints(0), 8);
  RxCollector rx0(sep.endpoints(0), 4);
  RxCollector rx1(sep.endpoints(1), 4);
  start("il");
  start("sep");
  ASSERT_TRUE(rx_il.wait_items(10000));
  ASSERT_TRUE(rx0.wait_items(10000));
  ASSERT_TRUE(rx1.wait_items(10000));

  const auto t_il = rx_il.tags("rx_time");
  ASSERT_EQ(t_il.size(), 1u);
  const auto n0 = index_of(t_il[0]);
  const auto data = rx_il.contiguous(0, 8000);
  ASSERT_TRUE(data);
  EXPECT_EQ(mismatches(*data, v1::CS16, 8000, tone(0, n0), 2, 0), 0u);
  EXPECT_EQ(mismatches(*data, v1::CS16, 8000, tone(1, n0, 1), 2, 1), 0u);
  EXPECT_GT(mismatches(*data, v1::CS16, 8000, tone(1, n0, 0), 2, 1), 7000u);

  const auto t0 = rx0.tags("rx_time");
  const auto t1 = rx1.tags("rx_time");
  ASSERT_EQ(t0.size(), 1u);
  ASSERT_EQ(t1.size(), 1u);
  EXPECT_EQ(t0[0].offset, t1[0].offset);
  EXPECT_EQ(wire::time_ns(t0[0].value), wire::time_ns(t1[0].value));
  EXPECT_EQ(offsets(rx0.tags()), offsets(rx1.tags()));
  const auto first = t0[0].offset;
  const auto m = index_of(t0[0]);
  const auto d0 = rx0.contiguous(first, 8000);
  const auto d1 = rx1.contiguous(first, 8000);
  ASSERT_TRUE(d0 && d1);
  EXPECT_EQ(mismatches(*d0, v1::CS16, 8000, tone(0, m)), 0u);
  EXPECT_EQ(mismatches(*d1, v1::CS16, 8000, tone(1, m, 1)), 0u);
}

TEST_F(RxTest, StreamErrorsAndStreamerChanges) {
  open("rx_mode: MANUAL, " + kOneChannel);
  EXPECT_EQ(error("stream_create: {stream_id: x, radio_id: r, channels: [1]}"),
            v1::Error::FAILED_PRECONDITION);
  create("s", "channels: [0]");
  EXPECT_EQ(error("stream_create: {stream_id: s, radio_id: r}"),
            v1::Error::ALREADY_EXISTS);
  EXPECT_EQ(error("stream_create: {stream_id: '', radio_id: r}"),
            v1::Error::INVALID_ARGUMENT);
  EXPECT_EQ(error("stream_create: {stream_id: x, radio_id: r, channels: [0, "
                  "0]}"),
            v1::Error::INVALID_ARGUMENT);
  EXPECT_EQ(error("stream_create: {stream_id: x, radio_id: r, zmq: "
                  "{endpoints: ['tcp://*:0', 'tcp://*:0']}}"),
            v1::Error::INVALID_ARGUMENT);
  EXPECT_EQ(error("stream_create: {stream_id: x, radio_id: r, zmq: {socket: "
                  "SUB}}"),
            v1::Error::INVALID_ARGUMENT);
  EXPECT_EQ(error("stream_create: {stream_id: x, radio_id: r, zmq: "
                  "{endpoints: ['bogus://x']}}"),
            v1::Error::INVALID_ARGUMENT);
  EXPECT_EQ(error("stream_start: {stream_id: nope}"), v1::Error::NOT_FOUND);
  EXPECT_EQ(error("set_channels: {radio_id: r, channels: [1]}"),
            v1::Error::FAILED_PRECONDITION);
  EXPECT_TRUE(
      call("set_channels: {radio_id: r, channels: [0, 1]}").has_set_channels());
  const auto conn =
      create("c", "channels: [0], zmq: {connect: true, endpoints: "
                  "['tcp://127.0.0.1:1']}");
  EXPECT_EQ(conn.endpoints(0), "tcp://127.0.0.1:1");
  EXPECT_EQ(conn.item_size(), 4u);
  const auto cfg = call("radio_configure: {radio_id: r, format: CF32}");
  ASSERT_TRUE(cfg.has_configure()) << cfg.DebugString();
  EXPECT_EQ(cfg.configure().restarted_streams_size(), 2);
  start("s");
  start("s");
  EXPECT_TRUE(call("stream_stop: {stream_id: s}").has_ok());
  EXPECT_TRUE(call("stream_stop: {stream_id: s}").has_ok());
  EXPECT_TRUE(call("stream_delete: {stream_id: c}").has_ok());
  EXPECT_TRUE(c_.notice([](const v1::Notice &n) {
    return n.stream_id() == "c" &&
           n.stream_state().state() == v1::StreamStateChange::DELETED;
  }));
  start("s");
  EXPECT_TRUE(call("radio_close: {radio_id: r}").has_ok());
  EXPECT_TRUE(c_.notice([](const v1::Notice &n) {
    return n.stream_id() == "s" &&
           n.stream_state().state() == v1::StreamStateChange::DELETED;
  }));
  EXPECT_EQ(core_->status().streams_size(), 0);
}

TEST_F(RxTest, SessionEndReleasesStreamsAndRadio) {
  open(kOneChannel + ", lifetime: PERSISTENT", "keep");
  auto &c2 = collector();
  auto s2 = core_->open_session("two", c2.sink());
  ASSERT_TRUE(call(s2, c2,
                   "radio_open: {radio_id: r2, driver_args: '" + sim_args() +
                       "', " + kOneChannel + "}")
                  .has_configure());
  for (const auto *yaml :
       {"stream_create: {stream_id: a, radio_id: r2}",
        "stream_create: {stream_id: b, radio_id: r2, lifetime: PERSISTENT}",
        "stream_create: {stream_id: c, radio_id: keep}",
        "stream_create: {stream_id: d, radio_id: keep, lifetime: "
        "PERSISTENT}"}) {
    ASSERT_TRUE(call(s2, c2, yaml).has_stream_create());
  }
  ASSERT_TRUE(call(s2, c2, "stream_start: {stream_id: a}").has_ok());
  ASSERT_TRUE(call(s2, c2, "stream_start: {stream_id: d}").has_ok());
  EXPECT_EQ(core_->status().streams_size(), 4);
  core_->end_session(s2);
  const auto st = core_->status();
  ASSERT_EQ(st.streams_size(), 1);
  EXPECT_EQ(st.streams(0).stream_id(), "d");
  EXPECT_EQ(st.streams(0).lifetime(), v1::PERSISTENT);
  EXPECT_EQ(st.streams(0).state(), v1::StreamStateChange::STARTED);
  ASSERT_EQ(st.radios_size(), 1);
  EXPECT_EQ(st.radios(0).radio_id(), "keep");
  EXPECT_TRUE(call("stream_delete: {stream_id: d}").has_ok());
  EXPECT_EQ(core_->status().streams_size(), 0);
}

TEST_F(RxTest, PeriodicStreamStats) {
  make_core(std::chrono::milliseconds(50));
  open();
  const auto cr = create("s", "zmq: {socket: PUSH}");
  RxCollector rx(cr.endpoints(0), 4, false);
  start("s");
  ASSERT_TRUE(rx.wait_items(1000));
  EXPECT_TRUE(c_.notice([](const v1::Notice &n) {
    return n.stream_id() == "s" && n.stats().items() > 0 &&
           n.stats().items_per_second() > 0;
  }));
  const auto st = core_->status();
  ASSERT_EQ(st.streams_size(), 1);
  EXPECT_EQ(st.streams(0).radio_id(), "r");
  EXPECT_EQ(st.streams(0).direction(), v1::RX);
  EXPECT_EQ(st.streams(0).endpoints(0), cr.endpoints(0));
  EXPECT_EQ(st.streams(0).state(), v1::StreamStateChange::STARTED);
  EXPECT_GT(st.streams(0).stats().items(), 0u);
}

// The design's synchronized two-channel start with a self-test skew check,
// with the simulator's self_test setting in place of a property.
TEST_F(RxTest, SynchronizedTwoChannelSelfTest) {
  constexpr int64_t kLead = 50000000;
  constexpr size_t kBurst = 4096;
  open("rx_mode: MANUAL, " + kTwoChannels, "r",
       ",pair_skew_random=true,skew_seed=11");
  auto r = call("driver_access: {radio_id: r, kind: SETTING, op: EXISTS, "
                "name: self_test}");
  ASSERT_TRUE(r.driver_access().exists());
  r = call("set_channels: {radio_id: r, channels: [0, 1]}");
  ASSERT_TRUE(r.has_set_channels()) << r.DebugString();
  const auto cr = create("bist", "channels: [0, 1], layout: INTERLEAVED, "
                                 "zmq: {socket: PUSH, tags: true}");
  RxCollector rx(cr.endpoints(0), cr.item_size());
  start("bist");

  const auto seq = call(
      "sequence: {steps: [\n"
      " {driver_access: {radio_id: r, kind: SETTING, op: SET, name: "
      "self_test, value: {b: true}, restore: SEQUENCE_END}},\n"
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
  const auto t_b = b.device_time_ns();
  EXPECT_LT(t_b, t_a + kLead);

  ASSERT_TRUE(rx.wait_items(kBurst));
  ASSERT_TRUE(rx.wait_tag("rx_eob"));
  EXPECT_EQ(offsets(rx.tags("rx_eob")), std::vector<uint64_t>{kBurst - 1});
  const auto times = rx.tags("rx_time");
  ASSERT_EQ(times.size(), 1u);
  const auto n0 = index_of(times[0]);
  EXPECT_GE(wire::time_ns(times[0].value), t_a + kLead);
  const auto data = rx.contiguous(0, kBurst);
  ASSERT_TRUE(data);
  EXPECT_EQ(mismatches(
                *data, v1::CS16, kBurst,
                [&](size_t i) {
                  return sim::selfTestSample(n0 + static_cast<int64_t>(i));
                },
                2, 0),
            0u);

  int best = 0;
  double best_score = -1e300;
  for (int lag = -4; lag <= 4; ++lag) {
    double score = 0;
    for (size_t i = 8; i + 8 < kBurst; ++i) {
      score += wire_sample(v1::CS16, *data, i, 2, 0).real() *
               wire_sample(v1::CS16, *data, i + lag, 2, 1).real();
    }
    if (score > best_score) {
      best_score = score;
      best = lag;
    }
  }
  const auto skew =
      call("driver_access: {radio_id: r, kind: SETTING, name: pair_skew}");
  EXPECT_EQ(best, std::stoi(skew.driver_access().value().s()));
  EXPECT_EQ(call("driver_access: {radio_id: r, kind: SETTING, name: "
                 "self_test}")
                .driver_access()
                .value()
                .s(),
            "false");
}

} // namespace
