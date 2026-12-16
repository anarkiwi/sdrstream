#include "sdrstreamd/executor.hpp"

#include <spdlog/spdlog.h>

#include <condition_variable>
#include <deque>
#include <mutex>

namespace sdrstreamd {

struct Executor::State {
  std::string name;
  mutable std::mutex m;
  std::condition_variable cv;
  struct Item {
    Task task;
    Ready ready;
  };
  std::deque<Item> fifo;
  std::deque<Task> priority;
  uint64_t generation = 0;
  bool stopping = false;
  std::thread::id thread_id;

  void run(Task &task) {
    try {
      task();
    } catch (const std::exception &e) {
      spdlog::error("{}: task failed: {}", name, e.what());
    }
  }

  void loop() {
    std::unique_lock lock(m);
    for (;;) {
      if (!priority.empty()) {
        auto task = std::move(priority.front());
        priority.pop_front();
        lock.unlock();
        run(task);
        lock.lock();
        continue;
      }
      if (!fifo.empty()) {
        if (fifo.front().ready && !stopping) {
          const auto gen = generation;
          auto ready = fifo.front().ready;
          lock.unlock();
          const bool ok = ready();
          lock.lock();
          if (!ok) {
            cv.wait(lock, [&] { return generation != gen || stopping; });
            continue;
          }
        }
        auto task = std::move(fifo.front().task);
        fifo.pop_front();
        lock.unlock();
        run(task);
        lock.lock();
        continue;
      }
      if (stopping) {
        return;
      }
      const auto gen = generation;
      cv.wait(lock, [&] { return generation != gen || stopping; });
    }
  }
};

Executor::Executor(std::string name) : state_(std::make_shared<State>()) {
  state_->name = std::move(name);
  auto state = state_;
  thread_ = std::thread([state] {
    {
      std::lock_guard lock(state->m);
      state->thread_id = std::this_thread::get_id();
    }
    state->loop();
  });
}

Executor::~Executor() {
  stop();
  if (thread_.get_id() == std::this_thread::get_id()) {
    thread_.detach();
  } else {
    thread_.join();
  }
}

bool Executor::post(Task task, Ready ready) {
  std::lock_guard lock(state_->m);
  if (state_->stopping) {
    return false;
  }
  state_->fifo.push_back({std::move(task), std::move(ready)});
  ++state_->generation;
  state_->cv.notify_all();
  return true;
}

bool Executor::post_priority(Task task) {
  std::lock_guard lock(state_->m);
  if (state_->stopping) {
    return false;
  }
  state_->priority.push_back(std::move(task));
  ++state_->generation;
  state_->cv.notify_all();
  return true;
}

void Executor::poke() {
  std::lock_guard lock(state_->m);
  ++state_->generation;
  state_->cv.notify_all();
}

void Executor::stop() {
  std::lock_guard lock(state_->m);
  state_->stopping = true;
  state_->cv.notify_all();
}

bool Executor::on_executor_thread() const {
  std::lock_guard lock(state_->m);
  return state_->thread_id == std::this_thread::get_id();
}

std::size_t Executor::queued() const {
  std::lock_guard lock(state_->m);
  return state_->fifo.size() + state_->priority.size();
}

} // namespace sdrstreamd
