#include "values.hpp"

#include "sdrstream/stream_reader.hpp"

#include <gtest/gtest.h>
#include <zmq.hpp>

#include <complex>
#include <cstdlib>
#include <filesystem>
#include <thread>

namespace sdrstream {
namespace {

using namespace std::chrono_literals;
using wire::B;
using wire::D;
using wire::dict;
using wire::S;
using wire::Tag;
using wire::U;
using cf = std::complex<float>;

class TempDir {
public:
  TempDir() {
    std::string tmpl =
        (std::filesystem::temp_directory_path() / "srXXXXXX").string();
    if (mkdtemp(tmpl.data()) == nullptr) {
      throw std::runtime_error("mkdtemp failed");
    }
    path_ = tmpl;
  }
  ~TempDir() { std::filesystem::remove_all(path_); }
  std::string endpoint(const std::string &name) const {
    return "ipc://" + (path_ / name).string();
  }

private:
  std::filesystem::path path_;
};

// Sends GNU Radio zeromq sink messages to one endpoint.
class Feeder {
public:
  Feeder(const std::string &endpoint, int type = ZMQ_PUSH) : sock_(ctx_, type) {
    sock_.set(zmq::sockopt::linger, 1000);
    sock_.connect(endpoint);
  }
  void send(uint64_t offset, std::vector<Tag> tags, std::string_view items,
            bool header = true) {
    std::string m = wire::encode_message(offset, tags, items, header);
    sock_.send(zmq::buffer(m));
  }
  void send_raw(std::string_view bytes) { sock_.send(zmq::buffer(bytes)); }
  // As send, compressed by codec.
  void send(wire::Codec &codec, uint64_t offset, std::vector<Tag> tags,
            std::string_view items, bool header = true) {
    send_raw(codec.compress(wire::encode_message(offset, tags, items, header)));
  }

private:
  zmq::context_t ctx_;
  zmq::socket_t sock_;
};

// Items k = offset..offset+n-1 of channel ch: (k, ch).
std::string cf32_items(uint64_t offset, size_t n, int ch = 0) {
  std::vector<cf> v;
  for (size_t i = 0; i < n; ++i) {
    v.emplace_back(static_cast<float>(offset + i), static_cast<float>(ch));
  }
  return std::string(reinterpret_cast<const char *>(v.data()),
                     v.size() * sizeof(cf));
}

Tag tag(uint64_t offset, std::string_view key, v1::Value value) {
  return Tag{offset, std::string(key), std::move(value)};
}

struct Bufs {
  Bufs(size_t channels, size_t n, size_t sample_size)
      : data(channels, std::vector<uint8_t>(n * sample_size)) {
    for (auto &d : data) {
      ptrs.push_back(d.data());
    }
  }
  template <typename T> const T *as(size_t ch) const {
    return reinterpret_cast<const T *>(data[ch].data());
  }
  std::vector<std::vector<uint8_t>> data;
  std::vector<void *> ptrs;
};

StreamReaderConfig pull_config(std::vector<std::string> endpoints,
                               size_t channels = 1) {
  StreamReaderConfig cfg;
  cfg.endpoints = std::move(endpoints);
  cfg.socket = v1::ZmqTransport::PULL;
  cfg.connect = false;
  cfg.channels = channels;
  return cfg;
}

TEST(StreamReader, TimedRead) {
  TempDir dir;
  StreamReader reader(pull_config({dir.endpoint("a")}));
  Feeder feed(reader.endpoints()[0]);
  feed.send(1000, {tag(1000, wire::RX_TIME, wire::time_value(5500000000))},
            cf32_items(1000, 100));
  Bufs out(1, 1000, 8);
  ReadResult r = reader.recv(out.ptrs, 1000, 2s);
  EXPECT_EQ(r.n, 100u);
  EXPECT_EQ(r.offset, 1000u);
  EXPECT_TRUE(r.timed);
  EXPECT_EQ(r.time_ns, 5500000000);
  EXPECT_FALSE(r.eob);
  EXPECT_TRUE(r.error.empty());
  ASSERT_EQ(r.tags.size(), 1u);
  EXPECT_EQ(r.tags[0].key, "rx_time");
  EXPECT_EQ(out.as<cf>(0)[99], cf(1099, 0));
  EXPECT_EQ(reader.channels(), 1u);
  EXPECT_EQ(reader.output_sample_size(), 8u);
}

TEST(StreamReader, ReadsNeverSpanRxTime) {
  TempDir dir;
  StreamReader reader(pull_config({dir.endpoint("a")}));
  Feeder feed(reader.endpoints()[0]);
  feed.send(0, {tag(0, wire::RX_TIME, wire::time_value(1000000000))},
            cf32_items(0, 50));
  feed.send(50,
            {tag(80, wire::RX_TIME, wire::time_value(2000000000)),
             tag(90, wire::RX_FREQ, D(1e9))},
            cf32_items(50, 50));
  Bufs out(1, 1000, 8);
  ReadResult r = reader.recv(out.ptrs, 1000, 2s);
  // The first read may end at a message boundary if the second message
  // had not arrived yet.
  size_t total = r.n;
  while (total < 80) {
    r = reader.recv(out.ptrs, 1000, 2s);
    EXPECT_FALSE(r.timed);
    total += r.n;
  }
  EXPECT_EQ(total, 80u);
  r = reader.recv(out.ptrs, 1000, 2s);
  EXPECT_EQ(r.offset, 80u);
  EXPECT_EQ(r.n, 20u);
  EXPECT_TRUE(r.timed);
  EXPECT_EQ(r.time_ns, 2000000000);
  ASSERT_EQ(r.tags.size(), 2u);
  EXPECT_EQ(r.tags[1].key, "rx_freq");
  EXPECT_EQ(r.tags[1].offset, 90u);
  EXPECT_EQ(out.as<cf>(0)[0], cf(80, 0));
}

TEST(StreamReader, EndOfBurst) {
  TempDir dir;
  StreamReader reader(pull_config({dir.endpoint("a")}));
  Feeder feed(reader.endpoints()[0]);
  feed.send(0, {tag(9, wire::RX_EOB, B(true))}, cf32_items(0, 20));
  Bufs out(1, 100, 8);
  ReadResult r = reader.recv(out.ptrs, 100, 2s);
  EXPECT_EQ(r.n, 10u);
  EXPECT_TRUE(r.eob);
  r = reader.recv(out.ptrs, 100, 2s);
  EXPECT_EQ(r.n, 10u);
  EXPECT_FALSE(r.eob);
  EXPECT_EQ(out.as<cf>(0)[0], cf(10, 0));
}

TEST(StreamReader, ErrorBetweenSamples) {
  TempDir dir;
  StreamReader reader(pull_config({dir.endpoint("a")}));
  Feeder feed(reader.endpoints()[0]);
  feed.send(0, {}, cf32_items(0, 10));
  feed.send(10,
            {tag(10, wire::RX_ERROR,
                 dict({{"kind", S("overflow")},
                       {"time", wire::time_value(3000000000)}}))},
            "");
  feed.send(10, {tag(10, wire::RX_TIME, wire::time_value(3100000000))},
            cf32_items(10, 10));
  Bufs out(1, 100, 8);
  ReadResult r = reader.recv(out.ptrs, 100, 2s);
  EXPECT_EQ(r.n, 10u);
  EXPECT_TRUE(r.error.empty());
  r = reader.recv(out.ptrs, 100, 2s);
  EXPECT_EQ(r.n, 0u);
  EXPECT_EQ(r.error, "overflow");
  EXPECT_EQ(r.offset, 10u);
  ASSERT_TRUE(r.error_time_ns.has_value());
  EXPECT_EQ(*r.error_time_ns, 3000000000);
  r = reader.recv(out.ptrs, 100, 2s);
  EXPECT_EQ(r.n, 10u);
  EXPECT_TRUE(r.timed);
  EXPECT_EQ(r.time_ns, 3100000000);
}

TEST(StreamReader, ErrorWithinMessageAndBeforeData) {
  TempDir dir;
  StreamReader reader(pull_config({dir.endpoint("a")}));
  Feeder feed(reader.endpoints()[0]);
  feed.send(0, {tag(0, wire::RX_ERROR, S("odd"))}, "");
  feed.send(0, {tag(5, wire::RX_ERROR, dict({{"kind", S("late")}}))},
            cf32_items(0, 10));
  Bufs out(1, 100, 8);
  ReadResult r = reader.recv(out.ptrs, 100, 2s);
  EXPECT_EQ(r.n, 0u);
  EXPECT_EQ(r.error, "other");
  EXPECT_EQ(r.offset, 0u);
  r = reader.recv(out.ptrs, 100, 2s);
  EXPECT_EQ(r.n, 5u);
  r = reader.recv(out.ptrs, 100, 2s);
  EXPECT_EQ(r.n, 0u);
  EXPECT_EQ(r.error, "late");
  EXPECT_FALSE(r.error_time_ns.has_value());
  r = reader.recv(out.ptrs, 100, 2s);
  EXPECT_EQ(r.n, 5u);
  EXPECT_EQ(r.offset, 5u);
}

TEST(StreamReader, Timeout) {
  TempDir dir;
  StreamReader reader(pull_config({dir.endpoint("a")}));
  Bufs out(1, 10, 8);
  auto t0 = std::chrono::steady_clock::now();
  ReadResult r = reader.recv(out.ptrs, 10, 100ms);
  EXPECT_GE(std::chrono::steady_clock::now() - t0, 100ms);
  EXPECT_EQ(r.n, 0u);
  EXPECT_EQ(r.error, "timeout");
  EXPECT_EQ(reader.recv(out.ptrs, 0, 10ms).error, "timeout");
}

TEST(StreamReader, PartialReadsOfAMessage) {
  TempDir dir;
  StreamReader reader(pull_config({dir.endpoint("a")}));
  Feeder feed(reader.endpoints()[0]);
  feed.send(0, {tag(7, wire::MARKER, U(3))}, cf32_items(0, 25));
  Bufs out(1, 10, 8);
  std::vector<uint64_t> markers;
  for (uint64_t want = 0; want < 25; want += 10) {
    ReadResult r = reader.recv(out.ptrs, 10, 2s);
    EXPECT_EQ(r.offset, want);
    EXPECT_EQ(r.n, std::min<size_t>(10, 25 - want));
    EXPECT_EQ(out.as<cf>(0)[0], cf(static_cast<float>(want), 0));
    markers.insert(markers.end(), r.markers.begin(), r.markers.end());
  }
  EXPECT_EQ(markers, std::vector<uint64_t>{3});
}

TEST(StreamReader, SeparateChannelsRealigned) {
  TempDir dir;
  StreamReader reader(pull_config({dir.endpoint("c0"), dir.endpoint("c1")}, 2));
  Feeder f0(reader.endpoints()[0]);
  Feeder f1(reader.endpoints()[1]);
  // Channel 0 has samples 0..99 in two messages; channel 1 lost 0..29.
  f0.send(0, {tag(0, wire::RX_TIME, wire::time_value(1000000000))},
          cf32_items(0, 50, 0));
  f0.send(50, {}, cf32_items(50, 50, 0));
  f1.send(30, {}, cf32_items(30, 70, 1));
  Bufs out(2, 1000, 8);
  size_t total = 0;
  ReadResult r = reader.recv(out.ptrs, 1000, 2s);
  EXPECT_EQ(r.offset, 30u);
  EXPECT_FALSE(r.timed);
  while (r.n > 0) {
    for (size_t i = 0; i < r.n; ++i) {
      ASSERT_EQ(out.as<cf>(0)[i], cf(static_cast<float>(r.offset + i), 0));
      ASSERT_EQ(out.as<cf>(1)[i], cf(static_cast<float>(r.offset + i), 1));
    }
    total += r.n;
    r = reader.recv(out.ptrs, 1000, 200ms);
  }
  EXPECT_EQ(total, 70u);
  EXPECT_EQ(reader.dropped(), 30u);
}

TEST(StreamReader, InterleavedConverted) {
  TempDir dir;
  StreamReaderConfig cfg = pull_config({dir.endpoint("a")}, 2);
  cfg.layout = v1::INTERLEAVED;
  cfg.wire_format = v1::CS16;
  cfg.output_format = v1::CF32;
  StreamReader reader(cfg);
  Feeder feed(reader.endpoints()[0]);
  std::vector<int16_t> items;
  for (int i = 0; i < 10; ++i) {
    items.insert(items.end(), {static_cast<int16_t>(i * 1000), 0,
                               static_cast<int16_t>(-i * 1000), 32767});
  }
  feed.send(0, {},
            std::string_view(reinterpret_cast<const char *>(items.data()),
                             items.size() * 2));
  Bufs out(2, 10, 8);
  ReadResult r = reader.recv(out.ptrs, 10, 2s);
  ASSERT_EQ(r.n, 10u);
  for (int i = 0; i < 10; ++i) {
    EXPECT_FLOAT_EQ(out.as<cf>(0)[i].real(), i * 1000 / 32767.0f);
    EXPECT_FLOAT_EQ(out.as<cf>(1)[i].real(), -i * 1000 / 32767.0f);
    EXPECT_FLOAT_EQ(out.as<cf>(1)[i].imag(), 1.0f);
  }
}

TEST(StreamReader, InterleavedSameFormat) {
  TempDir dir;
  StreamReaderConfig cfg = pull_config({dir.endpoint("a")}, 2);
  cfg.layout = v1::INTERLEAVED;
  cfg.wire_format = v1::CU8;
  StreamReader reader(cfg);
  Feeder feed(reader.endpoints()[0]);
  feed.send(0, {}, std::string("\x01\x02\x03\x04\x05\x06\x07\x08", 8));
  Bufs out(2, 4, 2);
  ReadResult r = reader.recv(out.ptrs, 4, 2s);
  ASSERT_EQ(r.n, 2u);
  EXPECT_EQ(out.data[0], (std::vector<uint8_t>{1, 2, 5, 6, 0, 0, 0, 0}));
  EXPECT_EQ(out.data[1], (std::vector<uint8_t>{3, 4, 7, 8, 0, 0, 0, 0}));
}

TEST(StreamReader, SeparateConverted) {
  TempDir dir;
  StreamReaderConfig cfg = pull_config({dir.endpoint("a")});
  cfg.wire_format = v1::CS8;
  cfg.output_format = v1::CS16;
  StreamReader reader(cfg);
  Feeder feed(reader.endpoints()[0]);
  feed.send(0, {}, std::string("\x7f\x81", 2));
  Bufs out(1, 1, 4);
  ASSERT_EQ(reader.recv(out.ptrs, 1, 2s).n, 1u);
  EXPECT_EQ(out.as<int16_t>(0)[0], 32767);
  EXPECT_EQ(out.as<int16_t>(0)[1], -32767);
}

TEST(StreamReader, DrainToMarker) {
  TempDir dir;
  StreamReader reader(pull_config({dir.endpoint("a")}));
  Feeder feed(reader.endpoints()[0]);
  feed.send(0, {tag(20, wire::MARKER, U(6))}, cf32_items(0, 50));
  feed.send(50, {tag(60, wire::MARKER, U(7))}, cf32_items(50, 50));
  feed.send(100, {tag(100, wire::MARKER, U(8))}, "");
  EXPECT_TRUE(reader.drain_to_marker(7, 2s));
  Bufs out(1, 10, 8);
  ReadResult r = reader.recv(out.ptrs, 10, 2s);
  EXPECT_EQ(r.offset, 60u);
  EXPECT_EQ(out.as<cf>(0)[0], cf(60, 0));
  EXPECT_TRUE(r.markers.empty());
  // A marker after the last sample, with nothing following it.
  EXPECT_TRUE(reader.drain_to_marker(8, 2s));
  EXPECT_FALSE(reader.drain_to_marker(9, 100ms));
}

TEST(StreamReader, DrainToMarkerBeforeAnySample) {
  TempDir dir;
  StreamReader reader(pull_config({dir.endpoint("a")}));
  Feeder feed(reader.endpoints()[0]);
  feed.send(40, {tag(40, wire::MARKER, U(1))}, "");
  EXPECT_TRUE(reader.drain_to_marker(1, 2s));
}

TEST(StreamReader, WithoutTags) {
  TempDir dir;
  StreamReaderConfig cfg = pull_config({dir.endpoint("a")});
  cfg.tags = false;
  StreamReader reader(cfg);
  Feeder feed(reader.endpoints()[0]);
  feed.send(0, {}, cf32_items(0, 5), false);
  feed.send(0, {}, cf32_items(5, 5), false);
  Bufs out(1, 10, 8);
  size_t total = 0;
  while (total < 10) {
    ReadResult r = reader.recv(out.ptrs, 10, 2s);
    ASSERT_GT(r.n, 0u);
    EXPECT_EQ(r.offset, total);
    EXPECT_EQ(out.as<cf>(0)[0], cf(static_cast<float>(total), 0));
    total += r.n;
  }
}

TEST(StreamReader, LateTagsApplyAtTheReadPosition) {
  TempDir dir;
  StreamReader reader(pull_config({dir.endpoint("a")}));
  Feeder feed(reader.endpoints()[0]);
  feed.send(0, {}, cf32_items(0, 10));
  Bufs out(1, 100, 8);
  ASSERT_EQ(reader.recv(out.ptrs, 100, 2s).n, 10u);
  feed.send(5,
            {tag(5, wire::RX_FREQ, D(2e9)),
             tag(5, wire::RX_TIME, wire::time_value(1))},
            "");
  feed.send(10, {}, cf32_items(10, 10));
  ReadResult r = reader.recv(out.ptrs, 100, 2s);
  EXPECT_EQ(r.n, 10u);
  EXPECT_FALSE(r.timed);
  ASSERT_GE(r.tags.size(), 1u);
  EXPECT_EQ(r.tags[0].key, "rx_freq");
  EXPECT_EQ(r.tags[0].offset, 10u);
}

TEST(StreamReader, PubSub) {
  TempDir dir;
  StreamReaderConfig cfg;
  cfg.endpoints = {dir.endpoint("a")};
  cfg.connect = false;
  cfg.rcvhwm = 100;
  StreamReader reader(cfg);
  Feeder feed(reader.endpoints()[0], ZMQ_PUB);
  Bufs out(1, 100, 8);
  ReadResult r;
  // A publisher drops messages until the subscription has propagated.
  for (int i = 0; i < 50 && r.n == 0; ++i) {
    feed.send(0, {}, cf32_items(0, 10));
    r = reader.recv(out.ptrs, 100, 100ms);
  }
  EXPECT_EQ(r.n, 10u);
}

TEST(StreamReader, ConnectingReader) {
  TempDir dir;
  zmq::context_t ctx;
  zmq::socket_t push(ctx, ZMQ_PUSH);
  push.set(zmq::sockopt::linger, 0);
  push.bind(dir.endpoint("a"));
  StreamReaderConfig cfg = pull_config({dir.endpoint("a")});
  cfg.connect = true;
  StreamReader reader(cfg);
  std::string m = wire::encode_message(0, {}, cf32_items(0, 3), true);
  push.send(zmq::buffer(m));
  Bufs out(1, 10, 8);
  EXPECT_EQ(reader.recv(out.ptrs, 10, 2s).n, 3u);
}

TEST(StreamReader, InvalidConfig) {
  auto bad = [](auto edit) {
    StreamReaderConfig cfg = pull_config({"ipc:///nonexistent/x"});
    cfg.connect = true;
    edit(cfg);
    return cfg;
  };
  EXPECT_THROW(StreamReader(bad([](auto &c) { c.channels = 0; })),
               std::invalid_argument);
  EXPECT_THROW(StreamReader(bad([](auto &c) { c.channels = 2; })),
               std::invalid_argument);
  EXPECT_THROW(
      StreamReader(bad([](auto &c) { c.socket = v1::ZmqTransport::PUB; })),
      std::invalid_argument);
  EXPECT_THROW(StreamReader(bad(
                   [](auto &c) { c.wire_format = v1::FORMAT_UNSPECIFIED; })),
               std::invalid_argument);
  EXPECT_THROW(StreamReader(bad([](auto &c) {
                 c.output_format = static_cast<v1::SampleFormat>(99);
               })),
               std::invalid_argument);
  EXPECT_THROW(StreamReader(bad([](auto &c) {
                 c.connect = false;
                 c.endpoints = {"bogus://x"};
               })),
               std::runtime_error);
  EXPECT_THROW(StreamReader(bad([](auto &c) {
                 c.compression.set_codec(v1::Compression::ZSTD);
                 c.compression.set_level(1000);
               })),
               std::invalid_argument);
  StreamReader ok(bad([](auto &) {}));
  Bufs two(2, 1, 8);
  EXPECT_THROW(ok.recv(two.ptrs, 1, 10ms), std::invalid_argument);
}

TEST(StreamReader, MalformedMessages) {
  TempDir dir;
  StreamReader reader(pull_config({dir.endpoint("a")}));
  Feeder feed(reader.endpoints()[0]);
  Bufs out(1, 10, 8);
  feed.send_raw("not a header at all");
  EXPECT_THROW(reader.recv(out.ptrs, 10, 2s), std::invalid_argument);
  feed.send(0, {}, "abc");
  EXPECT_THROW(reader.recv(out.ptrs, 10, 2s), std::invalid_argument);
}

v1::Compression zstd() {
  v1::Compression c;
  c.set_codec(v1::Compression::ZSTD);
  return c;
}

TEST(StreamReader, Compressed) {
  TempDir dir;
  StreamReaderConfig cfg = pull_config({dir.endpoint("a")});
  cfg.compression = zstd();
  StreamReader reader(cfg);
  Feeder feed(reader.endpoints()[0]);
  wire::Codec codec(zstd());
  feed.send(codec, 1000,
            {tag(1000, wire::RX_TIME, wire::time_value(5500000000))},
            std::string(800 * 8, '\0'));
  feed.send(codec, 1800, {tag(1800, wire::MARKER, U(3))}, "");
  feed.send(codec, 1800, {tag(1802, wire::RX_EOB, B(true))},
            cf32_items(1800, 3));
  Bufs out(1, 1000, 8);
  // A read returns what has arrived, so the messages may take several.
  ReadResult r = reader.recv(out.ptrs, 1000, 2s);
  EXPECT_EQ(r.offset, 1000u);
  EXPECT_TRUE(r.timed);
  EXPECT_EQ(r.time_ns, 5500000000);
  size_t n = r.n;
  auto markers = r.markers;
  while (!r.eob && r.error.empty() && n < 1000) {
    std::vector<void *> rest{out.data[0].data() + n * 8};
    r = reader.recv(rest, 1000 - n, 2s);
    EXPECT_EQ(r.offset, 1000u + n);
    n += r.n;
    markers.insert(markers.end(), r.markers.begin(), r.markers.end());
  }
  EXPECT_EQ(n, 803u);
  EXPECT_TRUE(r.eob);
  EXPECT_EQ(markers, std::vector<uint64_t>{3});
  EXPECT_EQ(out.as<cf>(0)[799], cf(0, 0));
  EXPECT_EQ(out.as<cf>(0)[802], cf(1802, 0));
  const std::vector<Tag> first = {
      tag(1000, wire::RX_TIME, wire::time_value(5500000000))};
  const uint64_t plain =
      wire::encode_message(1000, first, std::string(800 * 8, '\0'), true)
          .size();
  EXPECT_GT(reader.message_bytes(), plain);
  EXPECT_LT(reader.wire_bytes(), plain);
}

TEST(StreamReader, CompressedWithoutTagsInterleaved) {
  TempDir dir;
  StreamReaderConfig cfg = pull_config({dir.endpoint("a")}, 2);
  cfg.tags = false;
  cfg.layout = v1::INTERLEAVED;
  cfg.wire_format = v1::CS16;
  cfg.output_format = v1::CF32;
  cfg.compression = zstd();
  StreamReader reader(cfg);
  Feeder feed(reader.endpoints()[0]);
  wire::Codec codec(zstd());
  std::vector<int16_t> items;
  for (int16_t k = 0; k < 64; ++k) {
    items.insert(items.end(), {k, 0, static_cast<int16_t>(-k), 0});
  }
  const std::string bytes(reinterpret_cast<const char *>(items.data()),
                          items.size() * 2);
  feed.send(codec, 0, {}, bytes, false);
  Bufs out(2, 64, 8);
  ReadResult r = reader.recv(out.ptrs, 64, 2s);
  ASSERT_EQ(r.n, 64u);
  EXPECT_FLOAT_EQ(out.as<cf>(0)[63].real(), 63.0f / 32767.0f);
  EXPECT_FLOAT_EQ(out.as<cf>(1)[63].real(), -63.0f / 32767.0f);
  EXPECT_EQ(reader.message_bytes(), bytes.size());
}

TEST(StreamReader, CompressedMalformed) {
  TempDir dir;
  StreamReaderConfig cfg = pull_config({dir.endpoint("a")});
  cfg.compression = zstd();
  StreamReader reader(cfg);
  Feeder feed(reader.endpoints()[0]);
  Bufs out(1, 10, 8);
  // An uncompressed message on a compressed stream.
  feed.send(0, {}, cf32_items(0, 3));
  EXPECT_THROW(reader.recv(out.ptrs, 10, 2s), std::invalid_argument);
  wire::Codec codec(zstd());
  std::string frame(
      codec.compress(wire::encode_message(0, {}, cf32_items(0, 3), true)));
  frame.pop_back();
  feed.send_raw(frame);
  EXPECT_THROW(reader.recv(out.ptrs, 10, 2s), std::invalid_argument);
  feed.send(codec, 0, {}, cf32_items(0, 3));
  EXPECT_EQ(reader.recv(out.ptrs, 10, 2s).n, 3u);
}

TEST(StreamReader, UncompressedByteCounts) {
  TempDir dir;
  StreamReader reader(pull_config({dir.endpoint("a")}));
  Feeder feed(reader.endpoints()[0]);
  feed.send(0, {}, cf32_items(0, 4));
  Bufs out(1, 10, 8);
  EXPECT_EQ(reader.recv(out.ptrs, 10, 2s).n, 4u);
  EXPECT_EQ(reader.wire_bytes(), reader.message_bytes());
  EXPECT_EQ(reader.wire_bytes(), 19u + 4 * 8);
}

} // namespace
} // namespace sdrstream
