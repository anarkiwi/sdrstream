#include "sdrstream/stream_reader.hpp"
#include "sdrstream/stream_writer.hpp"

#include <gtest/gtest.h>
#include <zmq.hpp>

#include <complex>
#include <cstdlib>
#include <filesystem>

namespace sdrstream {
namespace {

using namespace std::chrono_literals;
using cf = std::complex<float>;

class TempDir {
public:
  TempDir() {
    std::string tmpl =
        (std::filesystem::temp_directory_path() / "swXXXXXX").string();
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

std::vector<cf> ramp(size_t n, float base) {
  std::vector<cf> v(n);
  for (size_t i = 0; i < n; ++i) {
    v[i] = {(base + static_cast<float>(i)) / 1e5f,
            -(base + static_cast<float>(i)) / 1e5f};
  }
  return v;
}

// Every message received on a PULL socket, decoded.
struct Received {
  uint64_t offset;
  size_t n;
  std::vector<wire::Tag> tags;
};

std::vector<Received> drain(zmq::socket_t &sock, size_t item_size,
                            size_t want) {
  std::vector<Received> out;
  size_t got = 0;
  while (got < want || (want == 0 && out.empty())) {
    zmq::message_t msg;
    if (!sock.recv(msg, zmq::recv_flags::none)) {
      break;
    }
    const auto m = wire::decode_message(
        std::string_view(static_cast<const char *>(msg.data()), msg.size()),
        true);
    out.push_back({m.offset, m.items.size() / item_size, m.tags});
    got += out.back().n;
  }
  return out;
}

TEST(StreamWriter, TagsAndSplitting) {
  TempDir dir;
  zmq::context_t ctx;
  zmq::socket_t pull(ctx, ZMQ_PULL);
  pull.set(zmq::sockopt::rcvtimeo, 5000);
  pull.bind(dir.endpoint("a"));
  StreamWriterConfig c;
  c.endpoints = {dir.endpoint("a")};
  c.items_per_message = 100;
  StreamWriter w(c);
  EXPECT_EQ(w.endpoints(), c.endpoints);
  const auto data = ramp(250, 0);
  const void *ptrs[] = {data.data()};
  BurstMeta meta;
  meta.sob = true;
  meta.eob = true;
  meta.time_ns = 1700000000500000000LL;
  v1::Value v;
  v.set_d(915e6);
  meta.tags.push_back({120, "tx_freq", v});
  EXPECT_EQ(w.send(ptrs, 250, meta, 1s), 250u);
  EXPECT_EQ(w.offset(), 250u);
  const auto got = drain(pull, 8, 250);
  ASSERT_EQ(got.size(), 3u);
  EXPECT_EQ(got[0].offset, 0u);
  EXPECT_EQ(got[1].offset, 100u);
  EXPECT_EQ(got[2].offset, 200u);
  EXPECT_EQ(got[2].n, 50u);
  ASSERT_EQ(got[0].tags.size(), 2u);
  EXPECT_EQ(got[0].tags[0].key, "tx_time");
  EXPECT_EQ(wire::time_ns(got[0].tags[0].value), *meta.time_ns);
  EXPECT_EQ(got[0].tags[1].key, "tx_sob");
  ASSERT_EQ(got[1].tags.size(), 1u);
  EXPECT_EQ(got[1].tags[0].key, "tx_freq");
  EXPECT_EQ(got[1].tags[0].offset, 120u);
  ASSERT_EQ(got[2].tags.size(), 1u);
  EXPECT_EQ(got[2].tags[0].key, "tx_eob");
  EXPECT_EQ(got[2].tags[0].offset, 249u);

  // Tags alone.
  BurstMeta end;
  end.eob = true;
  EXPECT_EQ(w.send(ptrs, 0, end, 1s), 0u);
  const auto tail = drain(pull, 8, 0);
  ASSERT_EQ(tail.size(), 1u);
  EXPECT_EQ(tail[0].n, 0u);
  ASSERT_EQ(tail[0].tags.size(), 1u);
  EXPECT_EQ(tail[0].tags[0].offset, 250u);
}

TEST(StreamWriter, ChannelsRoundTripThroughTheReader) {
  for (const auto layout : {v1::SEPARATE, v1::INTERLEAVED}) {
    TempDir dir;
    const bool sep = layout == v1::SEPARATE;
    StreamWriterConfig wc;
    wc.endpoints =
        sep ? std::vector<std::string>{dir.endpoint("a"), dir.endpoint("b")}
            : std::vector<std::string>{dir.endpoint("a")};
    wc.connect = false;
    wc.layout = layout;
    wc.channels = 2;
    wc.wire_format = v1::CS16;
    wc.input_format = v1::CF32;
    wc.items_per_message = 64;
    StreamWriter w(wc);
    StreamReaderConfig rc;
    rc.endpoints = w.endpoints();
    rc.socket = v1::ZmqTransport::PULL;
    rc.layout = layout;
    rc.channels = 2;
    rc.wire_format = v1::CS16;
    rc.output_format = v1::CF32;
    StreamReader r(rc);
    const auto a = ramp(300, 0);
    const auto b = ramp(300, 1000);
    const void *in[] = {a.data(), b.data()};
    BurstMeta meta;
    meta.sob = true;
    EXPECT_EQ(w.send(in, 300, meta, 1s), 300u);
    std::vector<cf> oa(300), ob(300);
    size_t got = 0;
    bool sob = false;
    while (got < 300) {
      std::vector<void *> at{oa.data() + got, ob.data() + got};
      const auto res = r.recv(at, 300 - got, 2s);
      ASSERT_TRUE(res.error.empty()) << res.error;
      for (const auto &t : res.tags) {
        sob |= t.key == wire::TX_SOB && t.offset == 0;
      }
      got += res.n;
    }
    EXPECT_TRUE(sob);
    for (size_t i = 0; i < 300; ++i) {
      EXPECT_NEAR(oa[i].real(), a[i].real(), 1.0 / 32767) << i;
      EXPECT_NEAR(ob[i].imag(), b[i].imag(), 1.0 / 32767) << i;
    }
  }
}

TEST(StreamWriter, TimesOutWithoutAPeerAndBreaksOutOfStep) {
  TempDir dir;
  StreamWriterConfig c;
  c.endpoints = {dir.endpoint("a")};
  c.connect = false;
  c.sndhwm = 1;
  c.items_per_message = 10;
  StreamWriter w(c);
  const auto data = ramp(100, 0);
  const void *ptrs[] = {data.data()};
  // A bound PUSH socket with no peer takes nothing.
  EXPECT_EQ(w.send(ptrs, 100, {}, 50ms), 0u);

  // Two channels: the first read, the second with no reader once its
  // queue is full.
  zmq::context_t ctx;
  zmq::socket_t pull(ctx, ZMQ_PULL);
  pull.bind(dir.endpoint("b"));
  StreamWriterConfig two;
  two.endpoints = {dir.endpoint("b"), dir.endpoint("c")};
  two.channels = 2;
  two.sndhwm = 1;
  two.items_per_message = 10;
  StreamWriter w2(two);
  const void *both[] = {data.data(), data.data()};
  EXPECT_THROW(
      {
        for (int i = 0; i < 1000; ++i) {
          w2.send(both, 100, {}, 20ms);
        }
      },
      StreamBroken);
}

TEST(StreamWriter, PublishesAndRejectsBadConfigs) {
  TempDir dir;
  StreamWriterConfig c;
  c.endpoints = {dir.endpoint("p")};
  c.socket = v1::ZmqTransport::PUB;
  c.connect = false;
  c.tags = false;
  StreamWriter w(c);
  const auto data = ramp(10, 0);
  const void *ptrs[] = {data.data()};
  // PUB never blocks: with no subscriber the messages are dropped.
  EXPECT_EQ(w.send(ptrs, 10, {}, 10ms), 10u);

  auto bad = [&](auto edit) {
    StreamWriterConfig b;
    b.endpoints = {dir.endpoint("x")};
    edit(b);
    return b;
  };
  EXPECT_THROW(StreamWriter(bad([](auto &b) { b.channels = 0; })),
               std::invalid_argument);
  EXPECT_THROW(
      StreamWriter(bad([](auto &b) { b.socket = v1::ZmqTransport::PULL; })),
      std::invalid_argument);
  EXPECT_THROW(StreamWriter(bad(
                   [](auto &b) { b.wire_format = v1::FORMAT_UNSPECIFIED; })),
               std::invalid_argument);
  EXPECT_THROW(StreamWriter(bad([](auto &b) {
                 b.input_format = static_cast<v1::SampleFormat>(99);
               })),
               std::invalid_argument);
  EXPECT_THROW(StreamWriter(bad([](auto &b) { b.items_per_message = 0; })),
               std::invalid_argument);
  EXPECT_THROW(StreamWriter(bad([](auto &b) { b.channels = 2; })),
               std::invalid_argument);
  EXPECT_THROW(StreamWriter(bad([](auto &b) { b.endpoints = {"bogus://x"}; })),
               std::runtime_error);
  EXPECT_THROW(w.send(std::vector<const void *>{}, 1, {}, 1ms),
               std::invalid_argument);
}

} // namespace
} // namespace sdrstream
