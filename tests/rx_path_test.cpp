#include "rx_util.hpp"
#include "sdrstream/common/time.hpp"
#include "sdrstreamd/device.hpp"
#include "sdrstreamd/rx_path.hpp"
#include "sdrstreamd/rx_stream.hpp"
#include "test_util.hpp"

#include <gtest/gtest.h>

#include <deque>
#include <stdexcept>

using namespace sdrstream::test;
using sdrstreamd::RxChunk;
using sdrstreamd::RxChunkPtr;
using sdrstreamd::RxPath;
using sdrstreamd::RxRead;
using sdrstreamd::RxStreamer;
using sdrstreamd::RxTag;

namespace {

// A receive source replaying scripted reads; reads time out when the script
// is empty.
class Script : public sdrstreamd::RxSource {
public:
  void push(RxRead r) {
    std::lock_guard lock(m_);
    q_.push_back(std::move(r));
    cv_.notify_all();
  }
  RxRead read(void *const *buffs, size_t max, int64_t timeout_us) override {
    std::unique_lock lock(m_);
    cv_.wait_for(lock, std::chrono::microseconds(timeout_us),
                 [&] { return !q_.empty(); });
    if (q_.empty()) {
      RxRead r;
      r.error = RxRead::Error::TIMEOUT;
      return r;
    }
    auto r = q_.front();
    q_.pop_front();
    if (r.message == "throw") {
      throw std::runtime_error("driver failed");
    }
    EXPECT_LE(r.n, max);
    for (size_t i = 0; i < r.n * 4; ++i) {
      static_cast<char *>(buffs[0])[i] = static_cast<char>(i);
    }
    return r;
  }

private:
  std::mutex m_;
  std::condition_variable cv_;
  std::deque<RxRead> q_;
};

class Sink : public sdrstreamd::RxSink {
public:
  const std::string &sink_id() const override { return id_; }
  void offer(const RxChunkPtr &chunk) override {
    std::lock_guard lock(m_);
    chunks_.push_back(chunk);
    cv_.notify_all();
  }
  // Wait until the chunks so far carry count tags with key.
  std::vector<RxTag> wait_tags(const std::string &key, size_t count) {
    std::unique_lock lock(m_);
    std::vector<RxTag> out;
    cv_.wait_for(lock, kWait, [&] {
      out.clear();
      for (const auto &c : chunks_) {
        for (const auto &t : c->tags) {
          if (t.key == key) {
            out.push_back(t);
          }
        }
      }
      return out.size() >= count;
    });
    return out;
  }
  std::vector<RxChunkPtr> chunks() {
    std::lock_guard lock(m_);
    return chunks_;
  }

private:
  std::string id_ = "sink";
  std::mutex m_;
  std::condition_variable cv_;
  std::vector<RxChunkPtr> chunks_;
};

RxRead data(size_t n, std::optional<int64_t> time = std::nullopt,
            bool eob = false) {
  RxRead r;
  r.n = n;
  r.has_time = time.has_value();
  r.time_ns = time.value_or(0);
  r.end_burst = eob;
  return r;
}

RxStreamer one_channel() {
  RxStreamer s;
  s.channels = {0};
  s.format = v1::CS16;
  s.mtu = 100;
  s.rate = {1e6};
  s.freq = {1e8};
  return s;
}

class RxPathTest : public ::testing::Test {
protected:
  void SetUp() override {
    path_.set_notice([this](v1::Notice n) {
      std::lock_guard lock(m_);
      notices_.push_back(std::move(n));
    });
    path_.attach(sink_);
    path_.open(&script_, one_channel());
  }
  void TearDown() override { path_.stop(); }

  std::vector<v1::BurstError::Kind> notice_kinds() {
    std::lock_guard lock(m_);
    std::vector<v1::BurstError::Kind> out;
    for (const auto &n : notices_) {
      out.push_back(n.burst_error().kind());
    }
    return out;
  }

  Script script_;
  std::shared_ptr<Sink> sink_ = std::make_shared<Sink>();
  RxPath path_;
  std::mutex m_;
  std::vector<v1::Notice> notices_;
};

TEST(SampleIndex, RoundsAndCeils) {
  EXPECT_EQ(sdrstreamd::sample_index(1000, 1e6, false), 1);
  EXPECT_EQ(sdrstreamd::sample_index(1499, 1e6, false), 1);
  EXPECT_EQ(sdrstreamd::sample_index(1500, 1e6, false), 2);
  EXPECT_EQ(sdrstreamd::sample_index(1001, 1e6, true), 2);
  EXPECT_EQ(sdrstreamd::sample_index(-1001, 1e6, true), -1);
  EXPECT_EQ(sdrstreamd::sample_index(1000000000, 2.5, false), 3);
  EXPECT_EQ(sdrstreamd::sample_index(1000000000, 2.5, true), 3);
  EXPECT_EQ(sdrstreamd::sample_index(400000000, 2.5, true), 1);
}

TEST_F(RxPathTest, UntimedDriverGetsHostTimeAtStartAndAfterBursts) {
  const auto before = sdrstream::host_now_ns();
  path_.on_command(v1::StreamCommand::START_CONTINUOUS);
  EXPECT_TRUE(path_.reading());
  script_.push(data(100));
  script_.push(data(100, std::nullopt, true));
  script_.push(data(50));
  const auto times = sink_->wait_tags("rx_time", 2);
  ASSERT_EQ(times.size(), 2u);
  EXPECT_EQ(times[0].offset, 0u);
  EXPECT_EQ(times[1].offset, 200u);
  EXPECT_GE(sdrstream::wire::time_ns(times[0].value), before - 1000000);
  const auto eob = sink_->wait_tags("rx_eob", 1);
  EXPECT_EQ(eob[0].offset, 199u);
  EXPECT_EQ(sink_->wait_tags("rx_rate", 2)[0].channel, 0u);
  EXPECT_DOUBLE_EQ(sink_->wait_tags("rx_freq", 2)[1].value.d(), 1e8);
  const auto chunks = sink_->chunks();
  ASSERT_GE(chunks.size(), 3u);
  EXPECT_EQ(chunks[0]->n, 100u);
  EXPECT_EQ(chunks[0]->data[0].size(), 400u);
  EXPECT_EQ(chunks[0]->data[0][5], 5);
  EXPECT_EQ(path_.offset(), 250u);
  EXPECT_EQ(path_.sink_ids(), std::vector<std::string>{"sink"});
}

TEST_F(RxPathTest, TimeoutInBurstAndDriverErrors) {
  path_.set_timeouts(2000, 1000000);
  path_.on_command(v1::StreamCommand::START_CONTINUOUS);
  script_.push(data(10, 1000000));
  auto errors = sink_->wait_tags("rx_error", 1);
  ASSERT_EQ(errors.size(), 1u);
  EXPECT_EQ(errors[0].offset, 10u);
  EXPECT_EQ(errors[0].value.dict().items().at("kind").s(), "timeout");
  EXPECT_EQ(sdrstream::wire::time_ns(errors[0].value.dict().items().at("time")),
            1010000);
  RxRead other;
  other.error = RxRead::Error::OTHER;
  other.message = "corrupt";
  script_.push(other);
  other.message = "throw";
  script_.push(other);
  errors = sink_->wait_tags("rx_error", 3);
  ASSERT_EQ(errors.size(), 3u);
  EXPECT_EQ(errors[2].value.dict().items().at("kind").s(), "other");
  EXPECT_EQ(notice_kinds(), (std::vector<v1::BurstError::Kind>{
                                v1::BurstError::TIMEOUT, v1::BurstError::OTHER,
                                v1::BurstError::OTHER}));
}

TEST_F(RxPathTest, TimedChangesLandOnTheirSample) {
  path_.on_command(v1::StreamCommand::START_CONTINUOUS);
  path_.set_freq(0, 2e8, 1050000);
  path_.set_rate(0, 2e6, 1080000);
  path_.add_tags({}, 1000000);
  v1::Tag tag;
  tag.set_key("k");
  path_.add_tags({tag}, 1020000);
  tag.set_key("early");
  path_.add_tags({tag}, 900000);
  tag.set_key("later");
  path_.add_tags({tag}, 5000000);
  script_.push(data(100, 1000000));
  script_.push(data(10, 1100000));
  const auto times = sink_->wait_tags("rx_time", 2);
  ASSERT_EQ(times.size(), 2u);
  EXPECT_EQ(times[1].offset, 100u);
  EXPECT_EQ(sink_->wait_tags("early", 1)[0].offset, 0u);
  EXPECT_EQ(sink_->wait_tags("k", 1)[0].offset, 20u);
  const auto freqs = sink_->wait_tags("rx_freq", 3);
  ASSERT_EQ(freqs.size(), 3u);
  EXPECT_EQ(freqs[1].offset, 50u);
  EXPECT_DOUBLE_EQ(freqs[1].value.d(), 2e8);
  EXPECT_EQ(freqs[2].offset, 100u);
  const auto rates = sink_->wait_tags("rx_rate", 3);
  EXPECT_EQ(rates[1].offset, 80u);
  EXPECT_DOUBLE_EQ(rates[2].value.d(), 2e6);
  const auto chunks = sink_->chunks();
  EXPECT_DOUBLE_EQ(chunks[0]->freq.at(0), 1e8);
  EXPECT_DOUBLE_EQ(chunks[1]->freq.at(0), 2e8);
}

TEST_F(RxPathTest, SubSampleTimeJitterIsNotAGap) {
  path_.on_command(v1::StreamCommand::START_CONTINUOUS);
  // 1 Msps: reads 100 samples (100 us) apart, the second a quarter sample
  // late, the fourth half a sample late.
  script_.push(data(100, 1000400));
  script_.push(data(100, 1100650));
  script_.push(data(100, 1200400));
  script_.push(data(100, 1300900));
  script_.push(data(100, 1400900, true));
  ASSERT_EQ(sink_->wait_tags("rx_eob", 1).size(), 1u);
  const auto times = sink_->wait_tags("rx_time", 2);
  ASSERT_EQ(times.size(), 2u);
  EXPECT_EQ(times[0].offset, 0u);
  EXPECT_EQ(times[1].offset, 300u);
}

TEST_F(RxPathTest, RepeatedHardErrorsLoseTheDevice) {
  std::mutex m;
  std::condition_variable cv;
  std::vector<std::string> lost;
  path_.set_lost([&](const std::string &reason) {
    std::lock_guard lock(m);
    lost.push_back(reason);
    cv.notify_all();
  });
  path_.on_command(v1::StreamCommand::START_CONTINUOUS);
  RxRead bad;
  bad.error = RxRead::Error::OTHER;
  bad.message = "gone";
  // Data between errors restarts the count.
  for (int i = 0; i < RxPath::kLostAfter - 1; ++i) {
    script_.push(bad);
  }
  script_.push(data(10, 1000000));
  for (int i = 0; i < RxPath::kLostAfter + 3; ++i) {
    script_.push(bad);
  }
  std::unique_lock lock(m);
  ASSERT_TRUE(cv.wait_for(lock, kWait, [&] { return !lost.empty(); }));
  EXPECT_EQ(lost, std::vector<std::string>{"gone"});
  lock.unlock();
  // The reader stops: the rest stay unread until the next open.
  const auto errors = sink_->wait_tags("rx_error", 2 * RxPath::kLostAfter - 1);
  EXPECT_EQ(errors.size(), 2u * RxPath::kLostAfter - 1);
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  size_t seen = 0;
  for (const auto &c : sink_->chunks()) {
    for (const auto &t : c->tags) {
      seen += t.key == "rx_error" ? 1 : 0;
    }
  }
  EXPECT_EQ(seen, 2u * RxPath::kLostAfter - 1);
  path_.open(&script_, one_channel());
  path_.on_command(v1::StreamCommand::START_CONTINUOUS);
  EXPECT_EQ(sink_->wait_tags("rx_error", 2 * RxPath::kLostAfter + 2).size(),
            2u * RxPath::kLostAfter + 2);
  lock.lock();
  EXPECT_EQ(lost.size(), 1u);
}

TEST_F(RxPathTest, IdleChangesMarkersAndDraining) {
  path_.set_freq(0, 1.5e8, std::nullopt);
  path_.mark(5);
  v1::Tag tag;
  tag.set_key("idle");
  path_.add_tags({tag}, std::nullopt);
  const auto marks = sink_->wait_tags("sdrstream_marker", 1);
  ASSERT_EQ(marks.size(), 1u);
  EXPECT_EQ(marks[0].value.u(), 5u);
  EXPECT_EQ(sink_->wait_tags("idle", 1)[0].offset, 0u);
  EXPECT_EQ(sink_->chunks().front()->n, 0u);
  EXPECT_TRUE(sink_->chunks().front()->idle);

  path_.set_timeouts(2000, 1000000000);
  path_.on_command(v1::StreamCommand::START_CONTINUOUS);
  script_.push(data(10, 0));
  const auto freqs = sink_->wait_tags("rx_freq", 1);
  ASSERT_EQ(freqs.size(), 1u);
  EXPECT_DOUBLE_EQ(freqs[0].value.d(), 1.5e8);
  path_.set_freq(0, 1.6e8, std::nullopt);
  script_.push(data(10, 10000));
  const auto changed = sink_->wait_tags("rx_freq", 2);
  ASSERT_EQ(changed.size(), 2u);
  EXPECT_EQ(changed[1].offset, 10u);
  EXPECT_EQ(sink_->wait_tags("rx_time", 0).size(), 1u);

  path_.on_command(v1::StreamCommand::STOP);
  for (int i = 0; i < 500 && path_.reading(); ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  EXPECT_FALSE(path_.reading());
  path_.set_freq(0, 1.7e8, std::nullopt);
  path_.on_command(v1::StreamCommand::NUM_SAMPS_AND_DONE);
  script_.push(data(10, 50000, true));
  const auto restart = sink_->wait_tags("rx_freq", 3);
  ASSERT_EQ(restart.size(), 3u);
  EXPECT_DOUBLE_EQ(restart[2].value.d(), 1.7e8);
  EXPECT_EQ(sink_->wait_tags("rx_time", 2)[1].offset, 20u);
}

TEST_F(RxPathTest, IdleFollowsCommandsAndBursts) {
  path_.on_command(v1::StreamCommand::START_CONTINUOUS);
  path_.mark(1);
  EXPECT_EQ(sink_->wait_tags("sdrstream_marker", 1).size(), 1u);
  EXPECT_FALSE(sink_->chunks().back()->idle);
  const auto before = sink_->chunks().size();
  path_.on_command(v1::StreamCommand::STOP);
  auto chunks = sink_->chunks();
  ASSERT_EQ(chunks.size(), before + 1);
  EXPECT_TRUE(chunks.back()->idle);
  EXPECT_TRUE(chunks.back()->tags.empty());

  path_.on_command(v1::StreamCommand::NUM_SAMPS_AND_MORE);
  path_.on_command(v1::StreamCommand::NUM_SAMPS_AND_DONE);
  path_.on_command(v1::StreamCommand::NUM_SAMPS_AND_DONE);
  script_.push(data(10, 0, true));
  EXPECT_EQ(sink_->wait_tags("rx_eob", 1).size(), 1u);
  EXPECT_FALSE(sink_->chunks().back()->idle);
  RxRead late;
  late.error = RxRead::Error::LATE;
  script_.push(late);
  ASSERT_EQ(sink_->wait_tags("rx_error", 1).size(), 1u);
  EXPECT_TRUE(sink_->chunks().back()->idle);
  path_.on_command(v1::StreamCommand::NUM_SAMPS_AND_MORE);
  RxRead broken;
  broken.error = RxRead::Error::BROKEN_CHAIN;
  script_.push(broken);
  ASSERT_EQ(sink_->wait_tags("rx_error", 2).size(), 2u);
  EXPECT_TRUE(sink_->chunks().back()->idle);
  path_.on_command(v1::StreamCommand::FINISH);
  path_.mark(2);
  EXPECT_EQ(sink_->wait_tags("sdrstream_marker", 2).size(), 2u);
  EXPECT_TRUE(sink_->chunks().back()->idle);
}

TEST_F(RxPathTest, ReopenOnOtherChannels) {
  path_.pause();
  auto st = one_channel();
  st.channels = {0, 1};
  st.rate = {1e6, 1e6};
  st.freq = {1e8, 2e8};
  path_.open(&script_, st);
  EXPECT_EQ(path_.streamer().channels.size(), 2u);
  path_.on_command(v1::StreamCommand::START_CONTINUOUS);
  script_.push(data(10, 0));
  const auto freqs = sink_->wait_tags("rx_freq", 2);
  ASSERT_EQ(freqs.size(), 2u);
  EXPECT_EQ(freqs[1].channel, 1u);
  EXPECT_DOUBLE_EQ(freqs[1].value.d(), 2e8);
  EXPECT_EQ(sink_->chunks().back()->data.size(), 2u);
  path_.detach("sink");
  EXPECT_TRUE(path_.sink_ids().empty());
}

RxChunkPtr chunk(uint64_t i, size_t n, std::vector<RxTag> tags = {}) {
  auto c = std::make_shared<RxChunk>();
  c->offset = i * n;
  c->n = n;
  c->format = v1::CS16;
  c->channels = {0};
  c->data = {std::string(n * 4, '\1')};
  c->tags = std::move(tags);
  c->time_ns = static_cast<int64_t>(i * n * 1000);
  c->rate = {{0, 1e6}};
  c->freq = {{0, 1e8}};
  return c;
}

TEST(RxStream, DropsWhenFullAndMarksTheGap) {
  v1::StreamCreate cfg;
  cfg.set_stream_id("x");
  cfg.mutable_zmq()->set_socket(v1::ZmqTransport::PUSH);
  cfg.mutable_zmq()->set_tags(true);
  cfg.mutable_zmq()->set_hwm(1);
  cfg.mutable_zmq()->add_endpoints("tcp://127.0.0.1:0");
  sdrstreamd::RxStream s(cfg, {0}, v1::CS16, 0);
  EXPECT_EQ(s.wire_format(), v1::CS16);
  s.offer(chunk(0, 10));
  EXPECT_EQ(s.stats().items(), 0u);
  s.start();
  const auto depth = sdrstreamd::RxStream::kQueueDepth;
  const size_t total = depth + 8;
  for (size_t i = 0; i < total; ++i) {
    std::vector<RxTag> tags;
    if (i == total - 2) {
      v1::Value v;
      v.set_u(9);
      tags.push_back({i * 10, "sdrstream_marker", v, std::nullopt});
    }
    s.offer(chunk(i, 10, tags));
  }
  const auto dropped = s.stats().dropped_messages();
  EXPECT_GE(dropped, 4u);
  RxCollector rx(s.endpoints()[0], 4);
  ASSERT_TRUE(rx.wait_items((total - dropped) * 10));
  s.offer(chunk(total, 10));
  ASSERT_TRUE(rx.wait_items((total - dropped + 1) * 10));
  const auto errors = rx.tags("rx_error");
  ASSERT_EQ(errors.size(), 1u);
  EXPECT_EQ(errors[0].offset, total * 10);
  EXPECT_EQ(errors[0].value.dict().items().at("kind").s(), "overflow");
  const auto marks = rx.tags("sdrstream_marker");
  ASSERT_EQ(marks.size(), 1u);
  EXPECT_EQ(marks[0].offset, total * 10);
  const auto times = rx.tags("rx_time");
  ASSERT_EQ(times.size(), 2u);
  EXPECT_EQ(times[0].offset, 0u);
  EXPECT_EQ(times[1].offset, total * 10);
  s.stop();
  s.stop();
  EXPECT_FALSE(s.started());
}

TEST(RxStream, TagsWithoutItemsWaitForTheNextItem) {
  v1::StreamCreate cfg;
  cfg.set_stream_id("w");
  cfg.mutable_zmq()->set_socket(v1::ZmqTransport::PUSH);
  cfg.mutable_zmq()->set_tags(true);
  sdrstreamd::RxStream s(cfg, {0}, v1::CS16, 0);
  RxCollector rx(s.endpoints()[0], 4);
  s.start();
  v1::Value v;
  v.set_b(true);
  s.offer(chunk(0, 10));
  auto waiting = std::make_shared<RxChunk>(*chunk(1, 0));
  waiting->offset = 10;
  waiting->tags = {{10, "rx_error", v, std::nullopt},
                   {10, "m", v, std::nullopt}};
  s.offer(waiting);
  s.offer(chunk(1, 10));
  auto idle = std::make_shared<RxChunk>(*chunk(2, 0));
  idle->offset = 20;
  idle->idle = true;
  idle->tags = {{20, "late", v, std::nullopt}};
  s.offer(idle);
  ASSERT_TRUE(rx.wait_tag("late"));
  const auto msgs = rx.messages();
  ASSERT_EQ(msgs.size(), 3u);
  EXPECT_EQ(msgs[1].offset, 10u);
  EXPECT_EQ(msgs[1].n, 10u);
  EXPECT_EQ(rx.tags("rx_error").size(), 1u);
  EXPECT_EQ(rx.tags("m")[0].offset, 10u);
  EXPECT_EQ(rx.message_with("m")->offset, 10u);
  EXPECT_EQ(msgs[2].n, 0u);
  EXPECT_EQ(msgs[2].offset, 20u);
  auto pending = std::make_shared<RxChunk>(*chunk(2, 0));
  pending->offset = 20;
  pending->tags = {{20, "at_stop", v, std::nullopt}};
  s.offer(pending);
  s.stop();
  ASSERT_TRUE(rx.wait_tag("at_stop"));
  EXPECT_EQ(rx.message_with("at_stop")->n, 0u);
  EXPECT_EQ(rx.tags_outside_items(), 0u);
}

TEST(RxStream, ItemsPerMessageSplitsAndFlushes) {
  v1::StreamCreate cfg;
  cfg.set_stream_id("y");
  cfg.set_wire_format(v1::CS8);
  cfg.mutable_zmq()->set_socket(v1::ZmqTransport::PUSH);
  cfg.mutable_zmq()->set_tags(true);
  cfg.mutable_zmq()->set_items_per_message(25);
  sdrstreamd::RxStream s(cfg, {0}, v1::CS16, 0);
  RxCollector rx(s.endpoints()[0], 2);
  s.start();
  v1::Value v;
  v.set_b(true);
  s.offer(chunk(0, 10, {{7, "a", v, std::nullopt}}));
  s.offer(chunk(1, 10));
  s.offer(chunk(2, 10, {{25, "b", v, std::nullopt}}));
  s.offer(chunk(4, 10));
  auto tags_only = std::make_shared<RxChunk>(*chunk(5, 0));
  tags_only->offset = 50;
  tags_only->tags = {{50, "c", v, std::nullopt}};
  s.offer(tags_only);
  s.stop();
  ASSERT_TRUE(rx.wait_tag("c"));
  const auto msgs = rx.messages();
  std::vector<std::pair<uint64_t, size_t>> shape;
  for (const auto &m : msgs) {
    shape.emplace_back(m.offset, m.n);
  }
  EXPECT_EQ(shape, (std::vector<std::pair<uint64_t, size_t>>{
                       {0, 25}, {25, 5}, {40, 10}, {50, 0}}));
  EXPECT_EQ(rx.tags("a")[0].offset, 7u);
  EXPECT_EQ(rx.tags("b")[0].offset, 25u);
  EXPECT_EQ(rx.tags("c")[0].offset, 50u);
}

} // namespace
