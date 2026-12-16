#include "fake_device.hpp"
#include "sdrstream/common/time.hpp"
#include "sdrstreamd/executor.hpp"
#include "sdrstreamd/scheduler.hpp"

#include <gtest/gtest.h>

#include <atomic>
#include <future>

using sdrstream::host_now_ns;
using sdrstream::test::Gate;
using sdrstreamd::Executor;
using sdrstreamd::Scheduler;

namespace {

TEST(Executor, RunsInOrder) {
  Executor ex("t");
  std::vector<int> seen;
  std::promise<void> done;
  for (int i = 0; i < 50; ++i) {
    ex.post([&seen, i] { seen.push_back(i); });
  }
  ex.post([&] { done.set_value(); });
  done.get_future().wait();
  for (int i = 0; i < 50; ++i) {
    EXPECT_EQ(seen[i], i);
  }
}

TEST(Executor, HeldTaskLetsPriorityRun) {
  Executor ex("t");
  std::atomic<bool> ready{false};
  std::vector<std::string> seen;
  std::mutex m;
  auto add = [&](const std::string &s) {
    std::lock_guard lock(m);
    seen.push_back(s);
  };
  std::promise<void> done;
  ex.post([&] { add("held"); }, [&] { return ready.load(); });
  ex.post([&] {
    add("after");
    done.set_value();
  });
  std::promise<void> prio;
  ex.post_priority([&] {
    add("priority");
    prio.set_value();
  });
  prio.get_future().wait();
  EXPECT_EQ(ex.queued(), 2u);
  ready = true;
  ex.poke();
  done.get_future().wait();
  EXPECT_EQ(seen, (std::vector<std::string>{"priority", "held", "after"}));
}

TEST(Executor, StopDrainsAndRefuses) {
  auto ex = std::make_unique<Executor>("t");
  Gate gate;
  std::atomic<int> ran{0};
  ex->post([&] { gate.wait(); });
  ex->post([&] { ++ran; }, [] { return false; });
  ASSERT_TRUE(gate.wait_blocked());
  ex->stop();
  EXPECT_FALSE(ex->post([&] { ++ran; }));
  EXPECT_FALSE(ex->post_priority([&] { ++ran; }));
  gate.open();
  ex.reset();
  EXPECT_EQ(ran, 1);
}

TEST(Executor, DestroyedOnItsOwnThread) {
  auto ex = std::make_shared<Executor>("t");
  std::promise<bool> on_thread;
  std::promise<void> destroyed;
  auto raw = ex.get();
  raw->post([ex = std::move(ex), &on_thread, &destroyed]() mutable {
    on_thread.set_value(ex->on_executor_thread());
    ex.reset();
    destroyed.set_value();
  });
  EXPECT_TRUE(on_thread.get_future().get());
  destroyed.get_future().wait();
}

TEST(Executor, TaskExceptionIsContained) {
  Executor ex("t");
  std::promise<void> done;
  ex.post([] { throw std::runtime_error("boom"); });
  ex.post([&] { done.set_value(); });
  EXPECT_EQ(done.get_future().wait_for(std::chrono::seconds(5)),
            std::future_status::ready);
  EXPECT_FALSE(ex.on_executor_thread());
}

Scheduler::Entry entry(uint64_t id, int64_t deadline, Scheduler &s,
                       std::vector<uint64_t> &fired, std::mutex &m,
                       std::vector<std::string> *cancelled = nullptr) {
  Scheduler::Entry e;
  e.request_id = id;
  e.seq = id;
  e.session = "s";
  e.radio_id = "r";
  e.deadline_ns = deadline;
  e.summary = "x";
  e.fire = [id, &s, &fired, &m](uint64_t token) {
    {
      std::lock_guard lock(m);
      fired.push_back(id);
    }
    s.complete(token);
  };
  e.cancel = [cancelled, &m](const std::string &why) {
    if (cancelled) {
      std::lock_guard lock(m);
      cancelled->push_back(why);
    }
  };
  return e;
}

TEST(Scheduler, FiresInDeadlineOrder) {
  Scheduler s;
  std::vector<uint64_t> fired;
  std::mutex m;
  std::atomic<int> changes{0};
  s.set_on_change([&] { ++changes; });
  const auto now = host_now_ns();
  s.add(entry(1, now + 60000000, s, fired, m));
  s.add(entry(2, now + 20000000, s, fired, m));
  s.add(entry(3, now - 1000, s, fired, m));
  EXPECT_TRUE(s.any([](const auto &e) { return e.request_id == 1; }));
  s.wait_none([](const auto &) { return true; });
  EXPECT_EQ(fired, (std::vector<uint64_t>{3, 2, 1}));
  EXPECT_GE(host_now_ns(), now + 60000000);
  EXPECT_EQ(s.pending(), 0u);
  EXPECT_EQ(changes, 3);
}

TEST(Scheduler, ListCancelAndStop) {
  Scheduler s;
  std::vector<uint64_t> fired;
  std::vector<std::string> cancelled;
  std::mutex m;
  const auto far = host_now_ns() + 60000000000LL;
  s.add(entry(1, far, s, fired, m, &cancelled));
  s.add(entry(2, far + 1, s, fired, m, &cancelled));
  const auto list = s.list();
  ASSERT_EQ(list.size(), 2u);
  EXPECT_EQ(list[0].request_id(), 1u);
  EXPECT_EQ(list[0].session(), "s");
  EXPECT_EQ(list[0].summary(), "x");
  EXPECT_EQ(s.cancel_if([](const auto &e) { return e.request_id == 1; }, "why"),
            1u);
  EXPECT_EQ(s.cancel_if([](const auto &e) { return e.request_id == 1; }, "why"),
            0u);
  s.stop();
  s.stop();
  EXPECT_EQ(cancelled,
            (std::vector<std::string>{"why", "server shutting down"}));
  EXPECT_EQ(s.add(entry(3, far, s, fired, m, &cancelled)), 0u);
  EXPECT_EQ(cancelled.size(), 3u);
  EXPECT_TRUE(fired.empty());
}

TEST(Scheduler, FireExceptionCompletes) {
  Scheduler s;
  Scheduler::Entry e;
  e.deadline_ns = host_now_ns();
  e.fire = [](uint64_t) { throw std::runtime_error("no"); };
  s.add(std::move(e));
  s.wait_none([](const auto &) { return true; });
  EXPECT_EQ(s.pending(), 0u);
}

TEST(Time, Clocks) {
  const auto a = sdrstream::mono_now_ns();
  const auto b = sdrstream::mono_now_ns();
  EXPECT_LE(a, b);
  const auto now = host_now_ns();
  EXPECT_GT(now, 1600000000000000000LL);
  const auto tp = sdrstream::host_ns_to_steady(now + 1000000000);
  const auto delta = tp - std::chrono::steady_clock::now();
  EXPECT_GT(delta, std::chrono::milliseconds(900));
  EXPECT_LT(delta, std::chrono::milliseconds(1100));
}

} // namespace
