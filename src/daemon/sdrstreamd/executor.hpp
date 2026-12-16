#pragma once

#include <functional>
#include <memory>
#include <string>
#include <thread>

namespace sdrstreamd {

// A worker thread running tasks strictly in FIFO order. A FIFO task may
// carry a ready predicate: while it is at the front and not ready, the FIFO
// is held (poke() re-evaluates it). Priority tasks run ahead of the FIFO
// and are never held, so work the held task waits on can still run.
class Executor {
public:
  using Task = std::function<void()>;
  using Ready = std::function<bool()>;

  explicit Executor(std::string name);
  // Stops and drains. Safe to run on the executor's own thread.
  ~Executor();
  Executor(const Executor &) = delete;
  Executor &operator=(const Executor &) = delete;

  // False once stopped: the task will not run.
  bool post(Task task, Ready ready = {});
  bool post_priority(Task task);
  void poke();
  // Refuse further tasks; those already queued still run, held tasks
  // without waiting for their predicate.
  void stop();
  bool on_executor_thread() const;
  std::size_t queued() const;

private:
  struct State;
  std::shared_ptr<State> state_;
  std::thread thread_;
};

} // namespace sdrstreamd
