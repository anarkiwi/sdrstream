#include "fake_device.hpp"
#include "sdrstreamd/core.hpp"
#include "test_util.hpp"

#include <gtest/gtest.h>

#include <deque>
#include <thread>

using namespace sdrstream::test;
using sdrstream::host_now_ns;
using sdrstreamd::Core;
using sdrstreamd::CoreOptions;
using sdrstreamd::SessionPtr;

namespace {

class CoreTest : public ::testing::Test {
protected:
  void SetUp() override { make_core(); }

  void make_core(std::chrono::milliseconds status_interval =
                     std::chrono::milliseconds(0)) {
    core_.reset();
    CoreOptions o;
    o.backends = fake_backends(fake_);
    o.vendor.set_root("/vendor");
    o.status_interval = status_interval;
    core_ = std::make_unique<Core>(std::move(o));
  }

  SessionPtr open(Collector &c) {
    return core_->open_session("test", c.sink());
  }

  v1::Reply call(const SessionPtr &s, Collector &c, const std::string &yaml) {
    auto req = R(yaml);
    core_->submit(s, req);
    return c.reply(req.id());
  }

  void caps(const std::string &yaml) {
    std::lock_guard lock(fake_->m);
    sdrstream::yaml_text_to_message(yaml, fake_->caps);
  }

  // Block calls whose text contains match until the gate opens.
  void block(const std::string &match, Gate &gate) {
    std::lock_guard lock(fake_->m);
    fake_->hook = [match, &gate](const std::string &call) {
      if (call.find(match) != std::string::npos) {
        gate.wait();
      }
    };
  }

  // Outlive the core, whose sessions write into them until it shuts down.
  Collector &collector() { return collectors_.emplace_back(); }

  std::shared_ptr<FakeShared> fake_ = std::make_shared<FakeShared>();
  std::deque<Collector> collectors_;
  std::unique_ptr<Core> core_;
};

TEST_F(CoreTest, RadioLifecycle) {
  Collector &c = collector();
  auto s = open(c);
  ASSERT_TRUE(c.notice([](const auto &n) { return n.has_vendor(); }));
  auto r = call(s, c,
                "id: 1\nradio_open: {radio_id: a, driver_args: x, channels: "
                "[{channel: 0, freq: 1e8, rate: 2e6}]}");
  ASSERT_TRUE(r.has_configure()) << r.DebugString();
  EXPECT_EQ(r.execution().mode(), v1::Execution::IMMEDIATE);
  EXPECT_LE(r.execution().host_before_ns(), r.execution().host_after_ns());
  EXPECT_DOUBLE_EQ(r.configure().state(0).rate(), 2e6);

  r = call(s, c, "id: 2\nradio_open: {radio_id: a}");
  EXPECT_EQ(r.error().code(), v1::Error::ALREADY_EXISTS);
  r = call(s, c, "id: 3\nradio_open: {radio_id: ''}");
  EXPECT_EQ(r.error().code(), v1::Error::INVALID_ARGUMENT);
  r = call(s, c, "id: 4\nradio_open: {radio_id: b, driver_args: fail}");
  EXPECT_EQ(r.error().code(), v1::Error::DRIVER_ERROR);
  EXPECT_EQ(r.error().message(), "no such device");
  r = call(s, c, "id: 5\nradio_open: {radio_id: u, backend: UHD}");
  EXPECT_EQ(r.error().code(), v1::Error::UNSUPPORTED);

  r = call(s, c, "id: 6\nradio_info: {radio_id: a}");
  EXPECT_EQ(r.radio_info().radio_id(), "a");
  EXPECT_EQ(r.radio_info().backend(), v1::SOAPY);
  EXPECT_EQ(r.radio_info().driver(), "fake");

  r = call(s, c,
           "id: 7\nradio_configure: {radio_id: a, channels: [{channel: 0, "
           "gain: 20}]}");
  EXPECT_DOUBLE_EQ(r.configure().state(0).gain(), 20);
  auto st = core_->status();
  ASSERT_EQ(st.radios_size(), 1);
  EXPECT_EQ(st.radios(0).radio_id(), "a");
  EXPECT_EQ(st.radios(0).lifetime(), v1::SESSION);
  EXPECT_DOUBLE_EQ(st.radios(0).state(0).gain(), 20);
  EXPECT_EQ(st.sessions(), 1u);
  EXPECT_EQ(st.vendor().root(), "/vendor");

  EXPECT_TRUE(call(s, c, "id: 8\ntune: {radio_id: a, freq: 2e8}").has_tune());
  EXPECT_TRUE(
      call(s, c, "id: 9\nset_time: {radio_id: a, time_ns: 5}").has_ok());
  EXPECT_TRUE(call(s, c,
                   "id: 10\nstream_command: {radio_id: a, mode: "
                   "START_CONTINUOUS}")
                  .has_ok());
  EXPECT_TRUE(call(s, c, "id: 11\nget_time: {radio_id: a}").has_time());
  r = call(s, c, "id: 12\nset_channels: {radio_id: a, channels: [0, 1]}");
  EXPECT_EQ(r.set_channels().max_packet_samples(), 2000u);
  EXPECT_TRUE(c.notice([](const auto &n) {
    return n.has_streamer_reopened() && n.radio_id() == "a" &&
           n.streamer_reopened().side_effects(0) == "device_time_rewritten";
  }));
  EXPECT_EQ(core_->status().radios(0).rx_channels_size(), 2);
  r = call(s, c,
           "id: 13\nset_channels: {radio_id: a, direction: TX, channels: [0]}");
  EXPECT_EQ(core_->status().radios(0).tx_channels_size(), 1);
  r = call(s, c,
           "id: 16\nstream_create: {stream_id: t, radio_id: a, direction: TX}");
  EXPECT_EQ(r.error().code(), v1::Error::UNSUPPORTED);

  EXPECT_TRUE(call(s, c, "id: 14\nradio_close: {radio_id: a}").has_ok());
  EXPECT_TRUE(fake_->called("a close"));
  EXPECT_EQ(core_->status().radios_size(), 0);
  r = call(s, c, "id: 15\ntune: {radio_id: a, freq: 1}");
  EXPECT_EQ(r.error().code(), v1::Error::NOT_FOUND);
  core_->end_session(s);
  core_->end_session(s);
}

TEST_F(CoreTest, InvalidAndUnimplemented) {
  Collector &c = collector();
  auto s = open(c);
  EXPECT_EQ(call(s, c, "id: 1").error().code(), v1::Error::INVALID_ARGUMENT);
  for (const auto *cmd :
       {"stream_create: {stream_id: x, radio_id: a}", "stream_start: {}",
        "stream_stop: {}", "stream_delete: {}"}) {
    EXPECT_EQ(call(s, c, std::string("id: 2\n") + cmd).error().code(),
              v1::Error::NOT_FOUND);
  }
  for (const auto *cmd : {"radio_open: {radio_id: a}", "barrier: {}",
                          "sequence: {}", "list_pending: {}", "cancel: {}"}) {
    auto r =
        call(s, c, std::string("id: 3\nat: {clock: HOST, rel_ns: 1}\n") + cmd);
    EXPECT_EQ(r.error().code(), v1::Error::INVALID_ARGUMENT) << cmd;
  }
  call(s, c, "id: 4\nradio_open: {radio_id: a}");
  for (const auto *at :
       {"{rel_ns: 1}", "{clock: HOST}", "{clock: HOST, next_pps: true}"}) {
    auto r = call(s, c,
                  std::string("id: 5\nat: ") + at +
                      "\ntune: {radio_id: a, freq: 1}");
    EXPECT_EQ(r.error().code(), v1::Error::INVALID_ARGUMENT) << at;
  }
}

TEST_F(CoreTest, RadiosRunIndependentlyAndInOrder) {
  Collector &c = collector();
  auto s = open(c);
  call(s, c, "id: 1\nradio_open: {radio_id: a}");
  call(s, c, "id: 2\nradio_open: {radio_id: b}");
  Gate gate;
  block("a tune 10", gate);
  core_->submit(s, R("id: 10\ntune: {radio_id: a, freq: 10}"));
  core_->submit(s, R("id: 11\ntune: {radio_id: a, freq: 11}"));
  core_->submit(s, R("id: 12\ntune: {radio_id: b, freq: 12}"));
  ASSERT_TRUE(gate.wait_blocked());
  EXPECT_TRUE(c.reply(12).has_tune());
  EXPECT_FALSE(c.has_reply(10));
  EXPECT_FALSE(c.has_reply(11));
  gate.open();
  c.reply(11);
  const auto order = c.reply_order();
  EXPECT_LT(position(order, 12), position(order, 10));
  EXPECT_LT(position(order, 10), position(order, 11));
}

TEST_F(CoreTest, HostScheduledDoesNotBlockTheQueue) {
  Collector &c = collector();
  auto s = open(c);
  call(s, c, "id: 1\nradio_open: {radio_id: a}");
  const auto start = host_now_ns();
  core_->submit(s, R("id: 2\nat: {clock: HOST, rel_ns: 150e6}\ntune: "
                     "{radio_id: a, freq: 1}"));
  core_->submit(s, R("id: 3\nget_time: {radio_id: a}"));
  const auto timed = c.reply(2);
  ASSERT_TRUE(timed.has_tune()) << timed.DebugString();
  EXPECT_EQ(timed.execution().mode(), v1::Execution::HOST_SCHEDULED);
  EXPECT_GE(timed.execution().host_before_ns(), start + 150000000);
  const auto order = c.reply_order();
  EXPECT_LT(position(order, 3), position(order, 2));
  EXPECT_TRUE(c.notice([](const auto &n) {
    return n.has_timed_executed() && n.timed_executed().request_id() == 2;
  }));

  const auto abs = host_now_ns() + 20000000;
  auto r = call(s, c,
                "id: 4\nat: {clock: HOST, abs_ns: " + std::to_string(abs) +
                    "}\nradio_configure: {radio_id: a}");
  EXPECT_TRUE(r.has_configure());
  EXPECT_GE(r.execution().host_before_ns(), abs);
}

TEST_F(CoreTest, ListPendingAndCancel) {
  Collector &c = collector();
  auto s = open(c);
  call(s, c, "id: 1\nradio_open: {radio_id: a}");
  core_->submit(s, R("id: 2\nat: {clock: HOST, rel_ns: 60e9}\ntune: "
                     "{radio_id: a, freq: 1}"));
  v1::Reply pending;
  for (int i = 0; i < 100; ++i) {
    pending =
        call(s, c, "id: " + std::to_string(100 + i) + "\nlist_pending: {}");
    if (pending.pending().pending_size() > 0) {
      break;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  ASSERT_EQ(pending.pending().pending_size(), 1);
  EXPECT_EQ(pending.pending().pending(0).request_id(), 2u);
  EXPECT_EQ(pending.pending().pending(0).summary(), "tune radio=a");
  EXPECT_EQ(core_->status().pending_size(), 1);

  EXPECT_TRUE(call(s, c, "id: 3\ncancel: {request_id: 2}").has_ok());
  const auto r = c.reply(2);
  EXPECT_EQ(r.error().code(), v1::Error::CANCELLED);
  EXPECT_EQ(r.error().message(), "cancelled by request 3");
  EXPECT_EQ(call(s, c, "id: 4\ncancel: {request_id: 2}").error().code(),
            v1::Error::NOT_FOUND);
  EXPECT_TRUE(core_->wait_idle(s, std::chrono::seconds(1)));
}

TEST_F(CoreTest, CancelFromAnotherSession) {
  Collector &c1 = collector();
  Collector &c2 = collector();
  auto s1 = open(c1);
  auto s2 = open(c2);
  call(s1, c1, "id: 1\nradio_open: {radio_id: a, lifetime: PERSISTENT}");
  core_->submit(s1, R("id: 2\nat: {clock: HOST, rel_ns: 60e9}\ntune: "
                      "{radio_id: a, freq: 1}"));
  for (int i = 0; i < 200 && core_->status().pending_size() == 0; ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  EXPECT_TRUE(call(s2, c2, "id: 9\ncancel: {request_id: 2}").has_ok());
  EXPECT_EQ(c1.reply(2).error().code(), v1::Error::CANCELLED);
}

TEST_F(CoreTest, DeviceTiming) {
  caps("hardware_time: true\ntimed_commands: true\ntimed_streams: true\n"
       "pps: true");
  Collector &c = collector();
  auto s = open(c);
  call(s, c, "id: 1\nradio_open: {radio_id: a}");
  auto r = call(s, c,
                "id: 2\nat: {clock: DEVICE, abs_ns: 777}\ntune: {radio_id: a, "
                "freq: 5}");
  EXPECT_EQ(r.execution().mode(), v1::Execution::DEVICE_TIMED);
  EXPECT_EQ(r.execution().device_time_ns(), 777);
  EXPECT_TRUE(fake_->called("a tune 5 @777"));

  const auto before = fake_->device_now();
  r = call(s, c,
           "id: 3\nat: {clock: DEVICE, rel_ns: 1e9}\nstream_command: "
           "{radio_id: a, mode: NUM_SAMPS_AND_DONE, num_samples: 10}");
  EXPECT_EQ(r.execution().mode(), v1::Execution::DEVICE_TIMED);
  EXPECT_GE(r.execution().device_time_ns(), before + 1000000000);
  EXPECT_LT(r.execution().device_time_ns(), fake_->device_now() + 1000000000);

  r = call(s, c,
           "id: 4\nat: {clock: DEVICE, next_pps: true}\nradio_configure: "
           "{radio_id: a}");
  EXPECT_EQ(r.execution().mode(), v1::Execution::DEVICE_TIMED);
  EXPECT_FALSE(r.execution().has_device_time_ns());
  EXPECT_TRUE(fake_->called("a configure @pps"));

  r = call(s, c,
           "id: 5\nat: {clock: DEVICE, next_pps: true}\nget_time: {radio_id: "
           "a}");
  EXPECT_EQ(r.error().code(), v1::Error::UNSUPPORTED);

  r = call(s, c,
           "id: 6\nat: {clock: DEVICE, abs_ns: 1}\ndriver_access: {radio_id: "
           "a, kind: SETTING, op: SET, name: lna, value: {s: '7'}}");
  EXPECT_TRUE(fake_->called("a driver_access SET lna=7 @1"));
}

TEST_F(CoreTest, RequestTagsGoToTheDevice) {
  caps("hardware_time: true\ntimed_commands: true");
  Collector &c = collector();
  auto s = open(c);
  call(s, c, "id: 1\ntags: [{key: o}]\nradio_open: {radio_id: a}");
  EXPECT_TRUE(fake_->called("a tags o"));
  call(s, c, "id: 2\ntags: [{key: k}, {key: j}]\ntune: {radio_id: a}");
  EXPECT_TRUE(fake_->called("a tags k j"));
  call(s, c,
       "id: 3\nat: {clock: DEVICE, abs_ns: 9}\ntags: [{key: t}]\ntune: "
       "{radio_id: a}");
  EXPECT_TRUE(fake_->called("a tags t @9"));
  auto r = call(s, c,
                "id: 4\ntags: [{key: bad}]\ndriver_access: {radio_id: a, "
                "kind: SETTING, name: none}");
  EXPECT_EQ(r.error().code(), v1::Error::NOT_FOUND);
  EXPECT_FALSE(fake_->called("a tags bad"));
  r = call(s, c, "id: 5\nstream_create: {stream_id: x, radio_id: a}");
  EXPECT_EQ(r.error().code(), v1::Error::UNSUPPORTED);
  EXPECT_EQ(core_->status().streams_size(), 0);
}

TEST_F(CoreTest, DeviceTimingFallsBackToHost) {
  caps("hardware_time: true");
  Collector &c = collector();
  auto s = open(c);
  call(s, c, "id: 1\nradio_open: {radio_id: a}");
  const auto start = host_now_ns();
  auto r = call(s, c,
                "id: 2\nat: {clock: DEVICE, rel_ns: 100e6}\ntune: {radio_id: "
                "a, freq: 5}");
  EXPECT_EQ(r.execution().mode(), v1::Execution::HOST_SCHEDULED);
  EXPECT_GE(r.execution().host_before_ns(), start + 100000000);
  EXPECT_TRUE(fake_->called("a tune 5"));

  const auto target = fake_->device_now() + 50000000;
  r = call(s, c,
           "id: 3\nat: {clock: DEVICE, abs_ns: " + std::to_string(target) +
               "}\nget_time: {radio_id: a}");
  EXPECT_EQ(r.execution().mode(), v1::Execution::HOST_SCHEDULED);
  EXPECT_GE(r.time().device_time_ns(), target - 2000000);

  r = call(s, c,
           "id: 4\nat: {clock: DEVICE, next_pps: true}\ntune: {radio_id: a}");
  EXPECT_EQ(r.error().code(), v1::Error::UNSUPPORTED);
}

TEST_F(CoreTest, DeviceTimingWithoutClock) {
  Collector &c = collector();
  auto s = open(c);
  call(s, c, "id: 1\nradio_open: {radio_id: a}");
  auto r =
      call(s, c, "id: 2\nat: {clock: DEVICE, rel_ns: 1}\ntune: {radio_id: a}");
  EXPECT_EQ(r.error().code(), v1::Error::UNSUPPORTED);
  EXPECT_EQ(r.error().message(), "radio 'a' has no device clock");
}

TEST_F(CoreTest, RadioBarrierLevels) {
  caps("hardware_time: true\ndevice_barrier: true");
  Collector &c = collector();
  auto s = open(c);
  call(s, c, "id: 1\nradio_open: {radio_id: a}");
  call(s, c, "id: 2\nradio_open: {radio_id: b}");
  Gate gate;
  block("a tune", gate);
  core_->submit(s, R("id: 10\ntune: {radio_id: a, freq: 1}"));
  ASSERT_TRUE(gate.wait_blocked());
  auto r = call(s, c, "id: 11\nbarrier: {radio_id: a, level: ACCEPTED}");
  EXPECT_EQ(r.barrier().reached(), v1::Barrier::ACCEPTED);
  core_->submit(s, R("id: 12\nbarrier: {radio_id: a, level: DEVICE, "
                     "mark_streams: true}"));
  core_->submit(s, R("id: 13\nbarrier: {radio_id: a}"));
  EXPECT_FALSE(c.has_reply(12));
  gate.open();
  r = c.reply(12);
  EXPECT_EQ(r.barrier().reached(), v1::Barrier::DEVICE);
  EXPECT_TRUE(r.barrier().has_device_time_ns());
  EXPECT_GT(r.barrier().marker_id(), 0u);
  EXPECT_TRUE(fake_->called("a readback_time"));
  EXPECT_TRUE(
      fake_->called("a mark " + std::to_string(r.barrier().marker_id())));
  EXPECT_EQ(c.reply(13).barrier().reached(), v1::Barrier::ISSUED);
  const auto order = c.reply_order();
  EXPECT_LT(position(order, 11), position(order, 10));
  EXPECT_LT(position(order, 10), position(order, 12));

  r = call(s, c, "id: 14\nbarrier: {radio_id: nope}");
  EXPECT_EQ(r.error().code(), v1::Error::NOT_FOUND);
  r = call(s, c,
           "id: 15\nbarrier: {radio_id: a, level: ACCEPTED, "
           "mark_streams: true}");
  EXPECT_GT(r.barrier().marker_id(), 0u);
}

TEST_F(CoreTest, DeviceBarrierFallsBackToIssued) {
  Collector &c = collector();
  auto s = open(c);
  call(s, c, "id: 1\nradio_open: {radio_id: a}");
  auto r = call(s, c, "id: 2\nbarrier: {radio_id: a, level: DEVICE}");
  EXPECT_EQ(r.barrier().reached(), v1::Barrier::ISSUED);
  EXPECT_FALSE(r.barrier().has_device_time_ns());
  EXPECT_FALSE(fake_->called("a readback_time"));
}

TEST_F(CoreTest, RadioBarrierIncludeScheduledHoldsTheRadio) {
  Collector &c = collector();
  auto s = open(c);
  call(s, c, "id: 1\nradio_open: {radio_id: a}");
  core_->submit(s, R("id: 2\nat: {clock: HOST, rel_ns: 100e6}\ntune: "
                     "{radio_id: a, freq: 1}"));
  core_->submit(s, R("id: 3\nbarrier: {radio_id: a, include_scheduled: true}"));
  core_->submit(s, R("id: 4\nget_time: {radio_id: a}"));
  c.reply(4);
  const auto order = c.reply_order();
  EXPECT_LT(position(order, 2), position(order, 3));
  EXPECT_LT(position(order, 3), position(order, 4));

  core_->submit(s, R("id: 5\nat: {clock: HOST, rel_ns: 50e6}\ntune: "
                     "{radio_id: a, freq: 1}"));
  auto r = call(s, c,
                "id: 6\nbarrier: {radio_id: a, level: ACCEPTED, "
                "include_scheduled: true}");
  EXPECT_EQ(r.barrier().reached(), v1::Barrier::ACCEPTED);
  EXPECT_TRUE(c.has_reply(5));
}

TEST_F(CoreTest, SessionBarrierWaitsForThisSessionOnly) {
  Collector &c1 = collector();
  Collector &c2 = collector();
  auto s1 = open(c1);
  auto s2 = open(c2);
  call(s1, c1, "id: 1\nradio_open: {radio_id: a}");
  call(s1, c1, "id: 2\nradio_open: {radio_id: b}");
  Gate gate;
  block("a tune", gate);
  core_->submit(s1, R("id: 10\ntune: {radio_id: a, freq: 1}"));
  ASSERT_TRUE(gate.wait_blocked());
  core_->submit(s1, R("id: 11\nbarrier: {scope: SESSION}"));
  core_->submit(s1, R("id: 12\nget_time: {radio_id: b}"));
  EXPECT_TRUE(call(s2, c2, "id: 20\nget_time: {radio_id: b}").has_time());
  EXPECT_FALSE(c1.has_reply(11));
  EXPECT_FALSE(c1.has_reply(12));
  gate.open();
  EXPECT_EQ(c1.reply(11).barrier().reached(), v1::Barrier::ISSUED);
  c1.reply(12);
  const auto order = c1.reply_order();
  EXPECT_LT(position(order, 10), position(order, 11));
  EXPECT_LT(position(order, 11), position(order, 12));

  auto r = call(s1, c1,
                "id: 13\nbarrier: {scope: SESSION, level: ACCEPTED, "
                "mark_streams: true, include_scheduled: true}");
  EXPECT_EQ(r.barrier().reached(), v1::Barrier::ACCEPTED);
}

TEST_F(CoreTest, SessionBarrierIncludeScheduled) {
  caps("hardware_time: true\ndevice_barrier: true");
  Collector &c = collector();
  auto s = open(c);
  call(s, c, "id: 1\nradio_open: {radio_id: a}");
  core_->submit(s, R("id: 2\nat: {clock: HOST, rel_ns: 80e6}\ntune: "
                     "{radio_id: a, freq: 1}"));
  auto r = call(s, c,
                "id: 3\nbarrier: {scope: SESSION, level: DEVICE, "
                "include_scheduled: true}");
  EXPECT_EQ(r.barrier().reached(), v1::Barrier::DEVICE);
  EXPECT_TRUE(r.barrier().has_device_time_ns());
  const auto order = c.reply_order();
  EXPECT_LT(position(order, 2), position(order, 3));
}

TEST_F(CoreTest, AllBarrierHoldsOtherSessions) {
  caps("hardware_time: true\ndevice_barrier: true");
  Collector &c1 = collector();
  Collector &c2 = collector();
  auto s1 = open(c1);
  auto s2 = open(c2);
  call(s1, c1, "id: 1\nradio_open: {radio_id: a}");
  call(s2, c2, "id: 2\nradio_open: {radio_id: b}");
  Gate gate;
  block("a tune", gate);
  core_->submit(s1, R("id: 10\ntune: {radio_id: a, freq: 1}"));
  ASSERT_TRUE(gate.wait_blocked());
  core_->submit(s1, R("id: 11\nbarrier: {scope: ALL, level: DEVICE}"));
  for (int i = 0; i < 200 && !fake_->called("b readback_time"); ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  ASSERT_TRUE(fake_->called("b readback_time"));
  core_->submit(s2, R("id: 20\nget_time: {radio_id: b}"));
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  EXPECT_FALSE(c2.has_reply(20));
  gate.open();
  const auto r = c1.reply(11);
  EXPECT_EQ(r.barrier().reached(), v1::Barrier::DEVICE);
  EXPECT_FALSE(r.barrier().has_device_time_ns());
  EXPECT_TRUE(c2.reply(20).has_time());

  core_->submit(s2, R("id: 21\nat: {clock: HOST, rel_ns: 50e6}\ntune: "
                      "{radio_id: b, freq: 1}"));
  for (int i = 0; i < 200 && core_->status().pending_size() == 0; ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  const auto all = call(s1, c1,
                        "id: 12\nbarrier: {scope: ALL, "
                        "include_scheduled: true}");
  EXPECT_EQ(all.barrier().reached(), v1::Barrier::ISSUED);
  EXPECT_TRUE(c2.has_reply(21));
}

TEST_F(CoreTest, SequenceRunsStepsAndRestores) {
  caps("hardware_time: true\ntimed_streams: true\ndevice_barrier: true");
  Collector &c = collector();
  auto s = open(c);
  call(s, c, "id: 1\nradio_open: {radio_id: a, rx_mode: MANUAL}");
  auto r = call(s, c, R"(id: 2
sequence:
  steps:
    - id: 21
      driver_access: {radio_id: a, kind: SETTING, op: SET, name: mode,
                      value: {s: bist}, restore: SEQUENCE_END}
    - id: 22
      get_time: {radio_id: a}
    - id: 23
      at: {clock: DEVICE, rel_ns: 50e6}
      stream_command: {radio_id: a, mode: NUM_SAMPS_AND_DONE, num_samples: 8}
    - id: 24
      barrier: {radio_id: a, level: DEVICE}
)");
  ASSERT_TRUE(r.has_sequence()) << r.DebugString();
  ASSERT_EQ(r.sequence().steps_size(), 4);
  EXPECT_EQ(r.sequence().passes(), 1u);
  const auto t_a = r.sequence().steps(1).time().device_time_ns();
  const auto &cmd = r.sequence().steps(2);
  EXPECT_EQ(cmd.execution().mode(), v1::Execution::DEVICE_TIMED);
  EXPECT_GE(cmd.execution().device_time_ns(), t_a + 50000000);
  const auto t_b = r.sequence().steps(3).barrier().device_time_ns();
  EXPECT_LT(t_b, t_a + 50000000);
  EXPECT_EQ(fake_->setting("mode"), "a");
  const auto calls = fake_->snapshot();
  EXPECT_EQ(calls.back(), "a driver_access SET mode=a");
}

TEST_F(CoreTest, SequenceFailureAndContinue) {
  Collector &c = collector();
  auto s = open(c);
  call(s, c, "id: 1\nradio_open: {radio_id: a}");
  auto r = call(s, c, R"(id: 2
sequence:
  steps:
    - get_time: {radio_id: a}
    - tune: {radio_id: missing}
    - tune: {radio_id: a, freq: 99}
)");
  EXPECT_EQ(r.error().code(), v1::Error::NOT_FOUND);
  EXPECT_EQ(r.error().message(), "step 1: radio 'missing' is not open");
  EXPECT_FALSE(fake_->called("a tune 99"));

  r = call(s, c, R"(id: 3
sequence:
  continue_on_error: true
  steps:
    - tune: {radio_id: missing}
    - tune: {radio_id: a, freq: 98}
)");
  ASSERT_EQ(r.sequence().steps_size(), 2);
  EXPECT_TRUE(r.sequence().steps(0).has_error());
  EXPECT_TRUE(r.sequence().steps(1).has_tune());

  r = call(s, c, R"(id: 4
sequence:
  steps:
    - driver_access: {radio_id: a, kind: SETTING, op: GET, name: lna,
                      restore: SEQUENCE_END}
)");
  EXPECT_EQ(r.error().message(), "step 0: restore needs op SET");
  r = call(s, c,
           "id: 5\ndriver_access: {radio_id: a, kind: SETTING, op: SET, name: "
           "lna, value: {s: '2'}, restore: SEQUENCE_END}");
  EXPECT_EQ(r.error().message(), "restore SEQUENCE_END outside a sequence");
  r = call(s, c,
           "id: 6\ndriver_access: {radio_id: a, kind: PROPERTY, op: SET, "
           "name: x, value: {s: '2'}, restore: SESSION_END}");
  EXPECT_EQ(r.error().code(), v1::Error::UNSUPPORTED);
  r = call(s, c,
           "id: 7\nsequence: {continue_on_error: true, steps: "
           "[{list_pending: {}}, "
           "{cancel: {request_id: 999}}, {sequence: {steps: "
           "[{get_time: {radio_id: a}}]}}]}");
  ASSERT_EQ(r.sequence().steps_size(), 3) << r.DebugString();
  EXPECT_TRUE(r.sequence().steps(0).has_pending());
  EXPECT_EQ(r.sequence().steps(1).error().code(), v1::Error::NOT_FOUND);
}

TEST_F(CoreTest, SequenceRepeatReportsProgress) {
  Collector &c = collector();
  auto s = open(c);
  call(s, c, "id: 1\nradio_open: {radio_id: a}");
  auto r = call(s, c,
                "id: 2\nsequence: {repeat: 3, steps: [{tune: {radio_id: a, "
                "freq: 1}}]}");
  EXPECT_EQ(r.sequence().passes(), 3u);
  EXPECT_EQ(r.sequence().steps_size(), 0);
  EXPECT_EQ(c.count_notices([](const auto &n) {
    return n.has_sequence_progress() && n.sequence_progress().request_id() == 2;
  }),
            3u);
  const auto last = c.notice([](const auto &n) {
    return n.has_sequence_progress() && n.sequence_progress().passes() == 3;
  });
  ASSERT_TRUE(last);
  EXPECT_EQ(last->sequence_progress().last_pass_size(), 1);
}

TEST_F(CoreTest, ForeverSequenceCancelRestores) {
  Collector &c = collector();
  auto s = open(c);
  call(s, c, "id: 1\nradio_open: {radio_id: a}");
  core_->submit(s, R(R"(id: 2
sequence:
  forever: true
  steps:
    - driver_access: {radio_id: a, kind: SETTING, op: SET, name: lna,
                      value: {s: '9'}, restore: SEQUENCE_END}
    - at: {clock: HOST, rel_ns: 5e6}
      tune: {radio_id: a, freq: 1}
)"));
  ASSERT_TRUE(c.notice([](const auto &n) {
    return n.has_sequence_progress() && n.sequence_progress().passes() >= 2;
  }));
  const auto pending = call(s, c, "id: 3\nlist_pending: {}");
  bool listed = false;
  for (const auto &p : pending.pending().pending()) {
    listed |= p.request_id() == 2;
  }
  EXPECT_TRUE(listed);
  EXPECT_TRUE(call(s, c, "id: 4\ncancel: {request_id: 2}").has_ok());
  const auto r = c.reply(2);
  EXPECT_EQ(r.error().code(), v1::Error::CANCELLED);
  EXPECT_EQ(fake_->setting("lna"), "1");
}

TEST_F(CoreTest, CancelPendingStepCancelsSequence) {
  Collector &c = collector();
  auto s = open(c);
  call(s, c, "id: 1\nradio_open: {radio_id: a}");
  core_->submit(s, R("id: 2\nsequence: {steps: [{id: 7, at: {clock: HOST, "
                     "rel_ns: 60e9}, tune: {radio_id: a}}]}"));
  for (int i = 0; i < 200 && core_->status().pending_size() < 2; ++i) {
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  EXPECT_TRUE(call(s, c, "id: 3\ncancel: {request_id: 2}").has_ok());
  EXPECT_EQ(c.reply(2).error().code(), v1::Error::CANCELLED);
}

TEST_F(CoreTest, SessionEndReleasesAndRestores) {
  Collector &c1 = collector();
  Collector &c2 = collector();
  auto s1 = open(c1);
  call(s1, c1, "id: 1\nradio_open: {radio_id: a}");
  call(s1, c1, "id: 2\nradio_open: {radio_id: p, lifetime: PERSISTENT}");
  auto r = call(s1, c1,
                "id: 3\ndriver_access: {radio_id: p, kind: SETTING, op: SET, "
                "name: lna, value: {s: '5'}, restore: SESSION_END}");
  EXPECT_EQ(r.driver_access().value().s(), "5");
  EXPECT_EQ(fake_->setting("lna"), "5");
  core_->submit(s1, R("id: 4\nat: {clock: HOST, rel_ns: 60e9}\ntune: "
                      "{radio_id: p, freq: 1}"));
  Gate gate;
  block("p tune 2", gate);
  core_->submit(s1, R("id: 5\ntune: {radio_id: p, freq: 2}"));
  core_->submit(s1,
                R("id: 6\nsequence: {forever: true, steps: [{at: "
                  "{clock: HOST, rel_ns: 1e6}, get_time: {radio_id: a}}]}"));
  core_->submit(s1, R("id: 7\nget_time: {radio_id: a}"));
  ASSERT_TRUE(gate.wait_blocked());
  EXPECT_FALSE(core_->wait_idle(s1, std::chrono::milliseconds(10)));
  std::thread ender([&] { core_->end_session(s1); });
  gate.open();
  ender.join();
  EXPECT_TRUE(fake_->called("a close"));
  EXPECT_EQ(fake_->setting("lna"), "1");
  const auto st = core_->status();
  ASSERT_EQ(st.radios_size(), 1);
  EXPECT_EQ(st.radios(0).radio_id(), "p");
  EXPECT_EQ(st.pending_size(), 0);
  EXPECT_EQ(st.sessions(), 0u);

  auto s2 = open(c2);
  EXPECT_TRUE(call(s2, c2, "id: 1\nget_time: {radio_id: p}").has_time());
  core_->end_session(s2);
}

TEST_F(CoreTest, WatchFiltersByRadio) {
  Collector &c = collector();
  Collector &all = collector();
  Collector &only_b = collector();
  const auto w_all = core_->watch({}, all.notice_sink());
  v1::WatchRequest req;
  req.add_radio_ids("b");
  const auto w_b = core_->watch(req, only_b.notice_sink());
  EXPECT_TRUE(all.notice([](const auto &n) { return n.has_vendor(); }));
  auto s = open(c);
  call(s, c, "id: 1\nradio_open: {radio_id: a}");
  call(s, c, "id: 2\nradio_open: {radio_id: b}");
  call(s, c, "id: 3\nset_channels: {radio_id: a, channels: [0]}");
  call(s, c, "id: 4\nset_channels: {radio_id: b, channels: [0]}");
  auto reopened = [](const std::string &id) {
    return [id](const v1::Notice &n) {
      return n.has_streamer_reopened() && n.radio_id() == id;
    };
  };
  EXPECT_TRUE(all.notice(reopened("a")));
  EXPECT_TRUE(all.notice(reopened("b")));
  EXPECT_TRUE(only_b.notice(reopened("b")));
  EXPECT_EQ(only_b.count_notices(reopened("a")), 0u);
  core_->unwatch(w_all);
  core_->unwatch(w_b);
}

TEST_F(CoreTest, NoticesGoToSessionsUsingTheRadio) {
  Collector &c1 = collector();
  Collector &c2 = collector();
  auto s1 = open(c1);
  auto s2 = open(c2);
  call(s1, c1, "id: 1\nradio_open: {radio_id: a}");
  call(s1, c1, "id: 2\nset_channels: {radio_id: a, channels: [0]}");
  call(s2, c2, "id: 3\nget_time: {radio_id: nope}");
  EXPECT_TRUE(
      c1.notice([](const auto &n) { return n.has_streamer_reopened(); }));
  EXPECT_EQ(
      c2.count_notices([](const auto &n) { return n.has_streamer_reopened(); }),
      0u);
}

TEST_F(CoreTest, ShutdownClosesEverything) {
  make_core(std::chrono::milliseconds(5));
  Collector &c = collector();
  auto s = open(c);
  call(s, c, "id: 1\nradio_open: {radio_id: p, lifetime: PERSISTENT}");
  core_->submit(s, R("id: 2\nat: {clock: HOST, rel_ns: 60e9}\ntune: "
                     "{radio_id: p}"));
  std::this_thread::sleep_for(std::chrono::milliseconds(20));
  core_->shutdown();
  EXPECT_TRUE(core_->stopping());
  EXPECT_TRUE(fake_->called("p close"));
  EXPECT_EQ(core_->status().radios_size(), 0);
}

} // namespace
