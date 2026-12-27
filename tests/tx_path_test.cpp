#include "sdrstream/wire/wire.hpp"
#include "sdrstreamd/tx_path.hpp"

#include <gtest/gtest.h>

#include <atomic>
#include <condition_variable>
#include <deque>
#include <mutex>

using sdrstreamd::TxChunk;
using sdrstreamd::TxMeta;
using sdrstreamd::TxPath;
using sdrstreamd::TxStatus;
using sdrstreamd::TxStreamer;
using sdrstreamd::TxWrite;
namespace v1 = sdrstream::v1;
namespace wire = sdrstream::wire;

namespace {

using namespace std::chrono_literals;
constexpr auto kWait = 10s;

// A transmit streamer that records writes and answers from scripts: each
// write takes the next scripted result (by default every sample), each
// status call the next scripted report (by default nothing, after a wait).
class ScriptTarget : public sdrstreamd::TxTarget {
public:
  struct Write {
    size_t n;
    TxMeta meta;
    std::string bytes; // channel 0
  };

  TxWrite write(const void *const *buffs, size_t n, const TxMeta &meta,
                int64_t timeout_us) override {
    std::unique_lock lock(m);
    ++write_calls;
    cv.notify_all();
    if (throw_write) {
      throw std::runtime_error("write exploded");
    }
    if (stall) {
      cv.wait_for(lock, std::chrono::microseconds(timeout_us));
      TxWrite w;
      w.error = TxWrite::Error::TIMEOUT;
      return w;
    }
    TxWrite w;
    w.n = n;
    if (!script.empty()) {
      w = script.front();
      script.pop_front();
      w.n = std::min(w.n, n);
      if (w.error == TxWrite::Error::TIMEOUT && slow_timeouts) {
        cv.wait_for(lock, std::chrono::microseconds(timeout_us));
      }
    }
    writes.push_back(
        {w.n, meta, std::string(static_cast<const char *>(buffs[0]), w.n * 4)});
    cv.notify_all();
    return w;
  }

  TxStatus status(int64_t timeout_us) override {
    std::unique_lock lock(m);
    ++status_calls;
    if (throw_status) {
      throw std::runtime_error("status exploded");
    }
    cv.wait_for(lock, std::chrono::microseconds(timeout_us),
                [&] { return !reports.empty(); });
    if (reports.empty()) {
      return {};
    }
    auto s = reports.front();
    reports.pop_front();
    return s;
  }

  bool wait(const std::function<bool()> &pred) {
    std::unique_lock lock(m);
    return cv.wait_for(lock, kWait, pred);
  }

  std::mutex m;
  std::condition_variable cv;
  std::vector<Write> writes;
  std::deque<TxWrite> script;
  std::deque<TxStatus> reports;
  bool stall = false;
  // Scripted timeouts take the whole timeout, as a driver's do.
  bool slow_timeouts = false;
  bool throw_write = false;
  bool throw_status = false;
  int write_calls = 0;
  int status_calls = 0;
};

TxChunk chunk(const std::string &stream, size_t n, int16_t base,
              TxMeta meta = {}, size_t channels = 1) {
  TxChunk c;
  c.stream_id = stream;
  c.format = v1::CS16;
  c.n = n;
  c.meta = meta;
  for (size_t ch = 0; ch < channels; ++ch) {
    std::string d(n * 4, '\0');
    auto *p = reinterpret_cast<int16_t *>(d.data());
    for (size_t i = 0; i < 2 * n; ++i) {
      p[i] = static_cast<int16_t>(base + static_cast<int16_t>(i));
    }
    c.data.push_back(std::move(d));
  }
  return c;
}

class TxPathTest : public ::testing::Test {
protected:
  void SetUp() override {
    path.set_timeout(20000);
    path.set_notice([this](v1::Notice n) {
      std::lock_guard lock(m);
      notices.push_back(std::move(n));
      cv.notify_all();
    });
    path.set_lost([this](const std::string &why) {
      std::lock_guard lock(m);
      lost = why;
      cv.notify_all();
    });
    TxStreamer st;
    st.channels = {0};
    st.format = v1::CS16;
    st.mtu = 100;
    path.open(&target, st);
  }

  void push(TxChunk c) { ASSERT_EQ(path.push(c, kWait), TxPath::Push::OK); }

  std::optional<v1::Notice>
  notice(const std::function<bool(const v1::Notice &)> &pred) {
    std::unique_lock lock(m);
    std::optional<v1::Notice> found;
    cv.wait_for(lock, kWait, [&] {
      for (const auto &n : notices) {
        if (pred(n)) {
          found = n;
          return true;
        }
      }
      return false;
    });
    return found;
  }

  static bool error_of(const v1::Notice &n, v1::BurstError::Kind k) {
    return n.has_burst_error() && n.burst_error().kind() == k;
  }

  ScriptTarget target;
  TxPath path;
  std::mutex m;
  std::condition_variable cv;
  std::vector<v1::Notice> notices;
  std::optional<std::string> lost;
};

TEST_F(TxPathTest, PartialWritesKeepBurstFlagsOnTheirSamples) {
  TxWrite partial;
  partial.n = 3;
  TxWrite timeout;
  timeout.error = TxWrite::Error::TIMEOUT;
  target.script = {partial, timeout};
  TxMeta meta;
  meta.sob = true;
  meta.eob = true;
  meta.time_ns = 5000;
  push(chunk("a", 10, 0, meta));
  ASSERT_TRUE(target.wait([&] { return target.writes.size() == 3; }));
  const auto &w = target.writes;
  EXPECT_EQ(w[0].n, 3u);
  EXPECT_TRUE(w[0].meta.sob);
  EXPECT_EQ(w[0].meta.time_ns, 5000);
  EXPECT_TRUE(w[0].meta.eob);
  EXPECT_EQ(w[1].n, 0u);
  EXPECT_FALSE(w[1].meta.sob);
  EXPECT_FALSE(w[1].meta.time_ns);
  EXPECT_EQ(w[2].n, 7u);
  EXPECT_TRUE(w[2].meta.eob);
  EXPECT_EQ(w[0].bytes + w[2].bytes, chunk("a", 10, 0).data[0]);
  EXPECT_TRUE(path.is_open());
  EXPECT_EQ(path.streamer().mtu, 100u);
  path.pause();
  EXPECT_EQ(path.counters("a").items, 10u);
}

TEST_F(TxPathTest, ConvertsToTheStreamerFormatAndDropsMisshapenChunks) {
  TxChunk c;
  c.stream_id = "f";
  c.format = v1::CF32;
  c.n = 2;
  const float values[] = {0.5f, -0.5f, 1.0f, 0.0f};
  c.data.emplace_back(reinterpret_cast<const char *>(values), sizeof(values));
  push(c);
  push(chunk("f", 4, 0, {}, 2));
  push(chunk("f", 1, 0));
  ASSERT_TRUE(target.wait([&] { return target.writes.size() == 2; }));
  std::string want(8, '\0');
  wire::convert(v1::CF32, values, v1::CS16, want.data(), 2);
  EXPECT_EQ(target.writes[0].bytes, want);
  EXPECT_EQ(path.counters("f").discarded, 1u);
}

TEST_F(TxPathTest, WriteErrorsAreReported) {
  TxWrite late;
  late.error = TxWrite::Error::LATE;
  TxWrite under;
  under.n = 2;
  under.error = TxWrite::Error::UNDERFLOW;
  target.script = {late, under};
  push(chunk("e", 5, 0));
  push(chunk("e", 5, 100));
  ASSERT_TRUE(notice(
      [](const auto &n) { return error_of(n, v1::BurstError::UNDERFLOW); }));
  const auto l =
      notice([](const auto &n) { return error_of(n, v1::BurstError::LATE); });
  ASSERT_TRUE(l);
  EXPECT_EQ(l->stream_id(), "e");
  EXPECT_EQ(l->burst_error().direction(), v1::TX);
  // The late chunk is dropped; the one that underflowed is written whole.
  ASSERT_TRUE(target.wait([&] { return target.writes.size() == 3; }));
  EXPECT_EQ(target.writes[1].n + target.writes[2].n, 5u);
  const auto c = path.counters("e");
  EXPECT_EQ(c.late, 1u);
  EXPECT_EQ(c.underflows, 1u);
  EXPECT_EQ(c.discarded, 1u);
}

TEST_F(TxPathTest, RepeatedFailuresLoseTheDevice) {
  {
    std::lock_guard lock(target.m);
    target.throw_write = true;
  }
  for (int i = 0; i < TxPath::kLostAfter; ++i) {
    push(chunk("x", 4, 0));
  }
  std::unique_lock lock(m);
  ASSERT_TRUE(cv.wait_for(lock, kWait, [&] { return lost.has_value(); }));
  EXPECT_EQ(*lost, "write exploded");
  EXPECT_FALSE(notices.empty());
  EXPECT_EQ(notices.back().burst_error().kind(), v1::BurstError::OTHER);
}

TEST_F(TxPathTest, StatusReportsBecomeNotices) {
  push(chunk("s", 4, 0));
  ASSERT_TRUE(target.wait([&] { return target.writes.size() == 1; }));
  TxStatus ack;
  ack.kind = TxStatus::Kind::ACK;
  ack.has_time = true;
  ack.time_ns = 1234;
  TxStatus seq;
  seq.kind = TxStatus::Kind::SEQUENCE;
  TxStatus other;
  other.kind = TxStatus::Kind::OTHER;
  other.message = "odd";
  {
    std::lock_guard lock(target.m);
    target.reports = {ack, seq, other};
    target.cv.notify_all();
  }
  const auto a = notice([](const auto &n) { return n.has_burst_ack(); });
  ASSERT_TRUE(a);
  EXPECT_EQ(a->stream_id(), "s");
  EXPECT_EQ(a->device_time_ns(), 1234);
  EXPECT_EQ(a->burst_ack().channels_size(), 1);
  ASSERT_TRUE(notice(
      [](const auto &n) { return error_of(n, v1::BurstError::SEQUENCE); }));
  ASSERT_TRUE(
      notice([](const auto &n) { return error_of(n, v1::BurstError::OTHER); }));
  EXPECT_EQ(path.counters("s").bursts, 1u);
}

TEST_F(TxPathTest, StatusWithoutSupportDoesNotSpin) {
  {
    std::lock_guard lock(target.m);
    target.throw_status = true;
  }
  std::this_thread::sleep_for(200ms);
  std::lock_guard lock(target.m);
  // Each failed call waits a timeout before the next.
  EXPECT_LT(target.status_calls, 30);
}

TEST_F(TxPathTest, FlushAbandonsAWriteAndEndsTheBurst) {
  TxWrite partial;
  partial.n = 2;
  TxWrite timeout;
  timeout.error = TxWrite::Error::TIMEOUT;
  {
    std::lock_guard lock(target.m);
    target.slow_timeouts = true;
    target.script.assign(1000, timeout);
    target.script.front() = partial;
  }
  push(chunk("b", 10, 0));
  push(chunk("b", 10, 0));
  ASSERT_TRUE(target.wait([&] { return target.writes.size() >= 2; }));
  path.flush("b");
  ASSERT_TRUE(target.wait([&] {
    return target.writes.back().n == 0 && target.writes.back().meta.eob;
  }));
  {
    std::lock_guard lock(target.m);
    target.script.clear();
  }
  const auto c = path.counters("b");
  EXPECT_EQ(c.items, 2u);
  EXPECT_EQ(c.discarded, 2u);
  path.forget("b");
  EXPECT_EQ(path.counters("b").items, 0u);
}

TEST_F(TxPathTest, PauseWaitsForTheThreadsAndPushBlocksWhenFull) {
  {
    std::lock_guard lock(target.m);
    target.stall = true;
  }
  push(chunk("p", 4, 0));
  ASSERT_TRUE(target.wait([&] { return target.write_calls >= 1; }));
  path.pause();
  EXPECT_FALSE(path.is_open());
  for (size_t i = 0; i < TxPath::kQueueDepth; ++i) {
    push(chunk("p", 1, 0));
  }
  auto c = chunk("p", 1, 0);
  EXPECT_EQ(path.push(c, 10ms), TxPath::Push::FULL);
  EXPECT_EQ(c.n, 1u);
  path.stop();
  EXPECT_EQ(path.push(c, 10ms), TxPath::Push::CLOSED);
  path.open(&target, {});
  EXPECT_FALSE(path.is_open());
}

} // namespace
