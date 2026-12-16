#pragma once

#include "sdrstream/common/time.hpp"
#include "sdrstreamd/device.hpp"

#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace sdrstream::test {

namespace v1 = sdrstream::v1;
using sdrstreamd::At;
using sdrstreamd::CommandError;

// State shared by every FakeDevice a test opens: what was called, driver
// values, and a hook to block or fail calls.
struct FakeShared {
  std::mutex m;
  std::condition_variable cv;
  std::vector<std::string> calls;
  std::map<std::string, std::string> settings{{"lna", "1"}, {"mode", "a"}};
  v1::Capabilities caps;
  int64_t time_offset_ns = -1000000000000LL;
  // Called with "<radio> <call>" before every device call.
  std::function<void(const std::string &)> hook;

  void record(const std::string &call) {
    std::function<void(const std::string &)> h;
    {
      std::lock_guard lock(m);
      h = hook;
    }
    if (h) {
      h(call);
    }
    std::lock_guard lock(m);
    calls.push_back(call);
    cv.notify_all();
  }
  std::vector<std::string> snapshot() {
    std::lock_guard lock(m);
    return calls;
  }
  bool called(const std::string &call) {
    std::lock_guard lock(m);
    return std::find(calls.begin(), calls.end(), call) != calls.end();
  }
  std::string setting(const std::string &name) {
    std::lock_guard lock(m);
    return settings.at(name);
  }
  int64_t device_now() const {
    return sdrstream::host_now_ns() + time_offset_ns;
  }
};

// A latch a hook can block on.
class Gate {
public:
  void wait() {
    std::unique_lock lock(m_);
    ++waiting_;
    cv_.notify_all();
    cv_.wait(lock, [&] { return open_; });
  }
  void open() {
    std::lock_guard lock(m_);
    open_ = true;
    cv_.notify_all();
  }
  bool
  wait_blocked(std::chrono::milliseconds timeout = std::chrono::seconds(5)) {
    std::unique_lock lock(m_);
    return cv_.wait_for(lock, timeout, [&] { return waiting_ > 0; });
  }

private:
  std::mutex m_;
  std::condition_variable cv_;
  bool open_ = false;
  int waiting_ = 0;
};

inline std::string at_text(const At &at) {
  if (!at) {
    return "";
  }
  return at->next_pps ? " @pps" : " @" + std::to_string(at->ns);
}

class FakeDevice : public sdrstreamd::Device {
public:
  FakeDevice(std::shared_ptr<FakeShared> shared, std::string id)
      : s_(std::move(shared)), id_(std::move(id)) {}

  v1::RadioInfoReply info() override {
    rec("info");
    v1::RadioInfoReply r;
    r.set_driver("fake");
    *r.mutable_capabilities() = caps();
    return r;
  }
  v1::Capabilities capabilities() override { return caps(); }
  v1::ConfigureReply configure(const v1::RadioConfigure &cfg,
                               const At &at) override {
    rec("configure" + at_text(at));
    v1::ConfigureReply r;
    for (const auto &c : cfg.channels()) {
      auto *st = r.add_state();
      st->set_channel(c.channel());
      st->set_direction(c.direction() == v1::TX ? v1::TX : v1::RX);
      st->set_freq(c.has_freq() ? c.freq() : 100e6);
      st->set_rate(c.has_rate() ? c.rate() : 1e6);
      st->set_gain(c.has_gain() ? c.gain() : 0);
    }
    r.set_master_clock_rate(32e6);
    return r;
  }
  v1::TuneReply tune(const v1::Tune &t, const At &at) override {
    rec("tune " + std::to_string(static_cast<int64_t>(t.freq())) + at_text(at));
    v1::TuneReply r;
    auto *res = r.add_results();
    res->set_requested(t.freq());
    res->set_actual_rf(t.freq());
    return r;
  }
  void stream_command(const v1::StreamCommand &cmd, const At &at) override {
    rec("stream_command " + v1::StreamCommand::Mode_Name(cmd.mode()) +
        at_text(at));
  }
  v1::SetChannelsReply set_channels(const v1::SetChannels &cmd) override {
    rec("set_channels");
    v1::SetChannelsReply r;
    *r.mutable_channels() = cmd.channels();
    r.set_max_packet_samples(2000);
    r.add_side_effects("device_time_rewritten");
    return r;
  }
  v1::TimeReply get_time(const std::string &) override {
    v1::TimeReply r;
    r.set_host_before_ns(sdrstream::host_now_ns());
    r.set_device_time_ns(s_->device_now());
    r.set_host_after_ns(sdrstream::host_now_ns());
    rec("get_time");
    return r;
  }
  void set_time(const v1::SetTime &cmd) override {
    rec("set_time " + std::to_string(cmd.time_ns()));
  }
  v1::TimeReply readback_time() override {
    rec("readback_time");
    v1::TimeReply r;
    r.set_device_time_ns(s_->device_now());
    return r;
  }
  v1::DriverAccessReply driver_access(const v1::DriverAccess &cmd,
                                      const At &at) override {
    const auto op = cmd.op() == v1::DriverAccess::OP_UNSPECIFIED
                        ? v1::DriverAccess::GET
                        : cmd.op();
    rec("driver_access " + v1::DriverAccess::Op_Name(op) + " " + cmd.name() +
        (op == v1::DriverAccess::SET ? "=" + cmd.value().s() : "") +
        at_text(at));
    if (cmd.kind() != v1::DriverAccess::SETTING) {
      throw CommandError(v1::Error::UNSUPPORTED, "only settings");
    }
    v1::DriverAccessReply r;
    std::lock_guard lock(s_->m);
    auto it = s_->settings.find(cmd.name());
    switch (op) {
    case v1::DriverAccess::EXISTS:
      r.set_exists(it != s_->settings.end());
      break;
    case v1::DriverAccess::LIST:
      for (const auto &[k, v] : s_->settings) {
        r.add_names(k);
      }
      break;
    case v1::DriverAccess::SET:
      if (it == s_->settings.end()) {
        throw CommandError(v1::Error::NOT_FOUND, "no setting " + cmd.name());
      }
      it->second = cmd.value().s();
      r.set_exists(true);
      r.mutable_value()->set_s(it->second);
      break;
    default:
      if (it == s_->settings.end()) {
        throw CommandError(v1::Error::NOT_FOUND, "no setting " + cmd.name());
      }
      r.set_exists(true);
      r.mutable_value()->set_s(it->second);
    }
    return r;
  }
  void mark_streams(uint64_t marker) override {
    rec("mark " + std::to_string(marker));
  }
  void emit_tags(const std::vector<v1::Tag> &tags, const At &at) override {
    std::string keys;
    for (const auto &t : tags) {
      keys += " " + t.key();
    }
    rec("tags" + keys + at_text(at));
  }
  void close() override { rec("close"); }

private:
  v1::Capabilities caps() {
    std::lock_guard lock(s_->m);
    return s_->caps;
  }
  void rec(const std::string &call) { s_->record(id_ + " " + call); }

  std::shared_ptr<FakeShared> s_;
  std::string id_;
};

// Backends with the fake as SOAPY. driver_args "fail" makes open fail.
inline sdrstreamd::BackendRegistry
fake_backends(const std::shared_ptr<FakeShared> &shared) {
  sdrstreamd::BackendRegistry reg;
  reg.add(v1::SOAPY,
          [shared](const v1::RadioOpen &open)
              -> std::unique_ptr<sdrstreamd::Device> {
            if (open.driver_args() == "fail") {
              throw std::runtime_error("no such device");
            }
            shared->record(open.radio_id() + " open");
            return std::make_unique<FakeDevice>(shared, open.radio_id());
          });
  return reg;
}

} // namespace sdrstream::test
