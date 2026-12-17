#pragma once

#include "sdrstream/common/time.hpp"
#include "sdrstreamd/usrp_ops.hpp"
#include "sim_signal.hpp"

#include <uhd/exception.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <sstream>
#include <string>
#include <vector>

namespace sdrstream::test {

using sdrstreamd::UsrpOps;

inline int64_t fake_ns(const uhd::time_spec_t &t) {
  return t.get_full_secs() * 1000000000LL +
         std::llround(t.get_frac_secs() * 1e9);
}

inline uhd::time_spec_t fake_spec(int64_t ns) {
  return uhd::time_spec_t::from_ticks(ns, 1e9);
}

// A two-channel radio as UsrpOps sees it: a device clock running with the
// host clock, a command time, streamers that honour timed and chained
// stream commands and deliver paced packets with metadata, sensors, GPIO
// and a property tree. Its receive signal is a tone per channel, or with
// the self-test property set a PRBS identical on both channels with the
// second channel skew samples behind.
struct FakeUsrpState {
  static constexpr const char *kSelfTest =
      "/mboards/0/dboards/A/rx_frontends/0/self_test";
  static constexpr const char *kTimeNow = "/mboards/0/time/now";
  static constexpr double kTone = 100e3;
  static constexpr double kMasterClock = 32e6;

  struct Chan {
    double freq = 100e6;
    double rate = 1e6;
    double bandwidth = 1e6;
    std::map<std::string, double> gains{{"LNA", 0}, {"PGA", 0}};
    std::string antenna = "RX2";
  };

  struct Cmd {
    uhd::stream_cmd_t cmd{uhd::stream_cmd_t::STREAM_MODE_STOP_CONTINUOUS};
    int64_t arrival_ns = 0;
  };

  std::mutex m;
  std::condition_variable cv;
  std::vector<std::string> calls;
  std::string mboard = "X310";
  bool rfnoc = false;
  size_t rx_channels = 2;
  size_t tx_channels = 2;
  int64_t offset_ns = -1000000000000LL;
  int64_t last_pps_ns = 0;
  int64_t control_latency_ns = 1000000;
  int64_t skew = 0;
  size_t max_samps = 2000;
  std::optional<int64_t> command_ns;
  std::vector<Chan> rx{2};
  std::vector<Chan> tx{2};
  std::map<std::string, UsrpOps::PropValue> tree{
      {kSelfTest, false},
      {"/mboards/0/name", std::string("X310")},
      {"/mboards/0/tick_rate", kMasterClock},
      {"/mboards/0/eeprom/revision", 3},
  };
  std::set<std::string> opaque{kTimeNow};
  std::map<std::string, uint32_t> gpio{{"FP0/OUT", 0}, {"FP0/DDR", 0}};
  std::deque<uhd::rx_metadata_t::error_code_t> inject;
  // Transmitted bytes by channel, (device time, samples) of each transmit
  // burst, and how far ahead of the device time a send may run.
  std::map<size_t, std::string> tx_data;
  std::vector<std::pair<int64_t, uint64_t>> tx_bursts;
  int64_t tx_buffer = 16000;
  // Make send() throw, as a device gone away does.
  bool tx_fail = false;
  int live_rx = 0;
  int live_tx = 0;
  bool reopen_violation = false;
  std::vector<uhd::stream_cmd_t> stream_cmds;

  int64_t device_now() const { return sdrstream::host_now_ns() + offset_ns; }

  // Under m.
  void record(const std::string &call) {
    std::ostringstream os;
    os << call;
    if (command_ns) {
      os << " @" << *command_ns;
    }
    calls.push_back(os.str());
    cv.notify_all();
  }
  void log(const std::string &call) {
    std::lock_guard lock(m);
    record(call);
  }
  std::vector<std::string> snapshot() {
    std::lock_guard lock(m);
    return calls;
  }
  bool called(const std::string &prefix) {
    std::lock_guard lock(m);
    return std::any_of(calls.begin(), calls.end(),
                       [&](const auto &c) { return c.rfind(prefix, 0) == 0; });
  }
  bool self_test() {
    const auto it = tree.find(kSelfTest);
    return it != tree.end() && std::get<bool>(it->second);
  }
};

inline sdrstream::sim::Format fake_format(const std::string &cpu) {
  if (cpu == "fc32") {
    return sdrstream::sim::Format::CF32;
  }
  if (cpu == "sc8") {
    return sdrstream::sim::Format::CS8;
  }
  return sdrstream::sim::Format::CS16;
}

class FakeRxStreamer : public uhd::rx_streamer {
public:
  FakeRxStreamer(std::shared_ptr<FakeUsrpState> st,
                 const uhd::stream_args_t &args)
      : st_(std::move(st)), format_(fake_format(args.cpu_format)) {
    channels_.assign(args.channels.begin(), args.channels.end());
    if (channels_.empty()) {
      channels_.push_back(0);
    }
    std::lock_guard lock(st_->m);
    ++st_->live_rx;
  }
  ~FakeRxStreamer() override {
    std::lock_guard lock(st_->m);
    --st_->live_rx;
    st_->cv.notify_all();
  }

  size_t get_num_channels() const override { return channels_.size(); }
  size_t get_max_num_samps() const override { return st_->max_samps; }
  void post_input_action(const std::shared_ptr<uhd::rfnoc::action_info> &,
                         const size_t) override {}
  uhd::device_addr_t get_stream_info(const size_t) const override { return {}; }

  void issue_stream_cmd(const uhd::stream_cmd_t &cmd) override {
    std::lock_guard lock(st_->m);
    std::ostringstream os;
    os << "stream_cmd " << static_cast<char>(cmd.stream_mode)
       << " n=" << cmd.num_samps << " "
       << (cmd.stream_now ? std::string("now")
                          : "at=" + std::to_string(fake_ns(cmd.time_spec)));
    st_->record(os.str());
    st_->stream_cmds.push_back(cmd);
    const bool stop =
        cmd.stream_mode == uhd::stream_cmd_t::STREAM_MODE_STOP_CONTINUOUS;
    if (!stop && cmd.stream_now && channels_.size() > 1) {
      throw uhd::runtime_error("Invalid recv stream command - stream now on "
                               "multiple channels in a single streamer will "
                               "fail to time align.");
    }
    queue_.push_back({cmd, st_->device_now() + st_->control_latency_ns});
    st_->cv.notify_all();
  }

  size_t recv(const buffs_type &buffs, const size_t nsamps,
              uhd::rx_metadata_t &md, const double timeout,
              const bool) override {
    std::unique_lock lock(st_->m);
    md.reset();
    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::microseconds(static_cast<int64_t>(
                              std::llround(timeout * 1e6)));
    while (true) {
      if (error_) {
        md.error_code = *error_;
        md.has_time_spec = error_time_.has_value();
        md.time_spec = fake_spec(error_time_.value_or(0));
        error_.reset();
        error_time_.reset();
        return 0;
      }
      const auto now = std::chrono::steady_clock::now();
      const int64_t dev = st_->device_now();
      if (active_ && continuous_ && !queue_.empty() &&
          queue_.front().arrival_ns <= dev) {
        if (is_stop(queue_.front().cmd)) {
          queue_.pop_front();
        }
        active_ = false;
        continue;
      }
      if (!active_) {
        if (start_next(dev)) {
          continue;
        }
        if (now >= deadline) {
          md.error_code = uhd::rx_metadata_t::ERROR_CODE_TIMEOUT;
          return 0;
        }
        auto until = deadline;
        if (!queue_.empty()) {
          until =
              std::min(until, now + std::chrono::nanoseconds(std::max<int64_t>(
                                        queue_.front().arrival_ns - dev, 0)));
        }
        st_->cv.wait_until(lock, until);
        continue;
      }
      size_t k = std::min(nsamps, st_->max_samps);
      if (!continuous_) {
        k = static_cast<size_t>(std::min<uint64_t>(k, remaining_));
      }
      const int64_t ready = sdrstream::sim::sampleIndexAt(dev + 1, rate_) - n_;
      if (ready < static_cast<int64_t>(k)) {
        if (now >= deadline) {
          if (ready <= 0) {
            md.error_code = uhd::rx_metadata_t::ERROR_CODE_TIMEOUT;
            return 0;
          }
          k = static_cast<size_t>(ready);
        } else {
          const auto due = sdrstream::sim::sampleTime(
              n_ + static_cast<int64_t>(k) - 1, rate_);
          st_->cv.wait_until(
              lock, std::min(deadline,
                             now + std::chrono::nanoseconds(due - dev + 1)));
          continue;
        }
      }
      if (!st_->inject.empty()) {
        md.error_code = st_->inject.front();
        st_->inject.pop_front();
        if (md.error_code == uhd::rx_metadata_t::ERROR_CODE_OVERFLOW) {
          md.has_time_spec = true;
          md.time_spec = fake_spec(sdrstream::sim::sampleTime(n_, rate_));
          n_ += static_cast<int64_t>(k);
          if (!continuous_) {
            remaining_ -= k;
          }
        }
        return 0;
      }
      generate(buffs, k);
      md.has_time_spec = true;
      md.time_spec = fake_spec(sdrstream::sim::sampleTime(n_, rate_));
      n_ += static_cast<int64_t>(k);
      if (!continuous_) {
        remaining_ -= k;
        if (remaining_ == 0) {
          const int64_t end = sdrstream::sim::sampleTime(n_ - 1, rate_);
          if (!more_) {
            md.end_of_burst = true;
            active_ = false;
          } else if (!queue_.empty() && queue_.front().arrival_ns <= end) {
            const auto next = queue_.front();
            queue_.pop_front();
            if (is_stop(next.cmd)) {
              md.end_of_burst = true;
              active_ = false;
            } else {
              set_mode(next.cmd);
            }
          } else {
            active_ = false;
            queue_.clear();
            error_ = uhd::rx_metadata_t::ERROR_CODE_BROKEN_CHAIN;
          }
        }
      }
      return k;
    }
  }

private:
  static bool is_stop(const uhd::stream_cmd_t &c) {
    return c.stream_mode == uhd::stream_cmd_t::STREAM_MODE_STOP_CONTINUOUS;
  }

  void set_mode(const uhd::stream_cmd_t &c) {
    continuous_ =
        c.stream_mode == uhd::stream_cmd_t::STREAM_MODE_START_CONTINUOUS;
    more_ = c.stream_mode == uhd::stream_cmd_t::STREAM_MODE_NUM_SAMPS_AND_MORE;
    remaining_ = c.num_samps;
  }

  bool start_next(int64_t dev) {
    if (queue_.empty() || queue_.front().arrival_ns > dev) {
      return false;
    }
    const auto c = queue_.front();
    queue_.pop_front();
    if (is_stop(c.cmd)) {
      return true;
    }
    rate_ = st_->rx[channels_[0]].rate;
    const auto t = fake_ns(c.cmd.time_spec);
    if (!c.cmd.stream_now && t < c.arrival_ns) {
      error_ = uhd::rx_metadata_t::ERROR_CODE_LATE_COMMAND;
      error_time_ = t;
      return true;
    }
    n_ = sdrstream::sim::sampleIndexAt(c.cmd.stream_now ? c.arrival_ns : t,
                                       rate_);
    active_ = true;
    set_mode(c.cmd);
    return true;
  }

  void generate(const buffs_type &buffs, size_t k) {
    const bool self_test = st_->self_test();
    for (size_t p = 0; p < channels_.size(); ++p) {
      const auto ch = channels_[p];
      const int64_t lag = self_test && p > 0 ? st_->skew : 0;
      for (size_t i = 0; i < k; ++i) {
        const int64_t m = n_ + static_cast<int64_t>(i) - lag;
        const auto v = self_test ? sdrstream::sim::selfTestSample(m)
                                 : sdrstream::sim::toneSample(
                                       ch, m, rate_, FakeUsrpState::kTone);
        sdrstream::sim::storeSample(format_, buffs[p], i, v);
      }
    }
  }

  std::shared_ptr<FakeUsrpState> st_;
  sdrstream::sim::Format format_;
  std::vector<size_t> channels_;
  std::deque<FakeUsrpState::Cmd> queue_;
  bool active_ = false;
  bool continuous_ = false;
  bool more_ = false;
  uint64_t remaining_ = 0;
  int64_t n_ = 0;
  double rate_ = 1e6;
  std::optional<uhd::rx_metadata_t::error_code_t> error_;
  std::optional<int64_t> error_time_;
};

// A transmit streamer: sends are paced to run at most tx_buffer samples
// ahead of the device time, taking what fits as the device time passes, and
// recorded per channel; a burst starts at its time spec (late ones are dropped
// to their end of burst with a TIME_ERROR) or, untimed, kStartLeadNs ahead; an
// end of burst is acknowledged, and a burst left without samples underflows.
// Reports come from recv_async_msg.
class FakeTxStreamer : public uhd::tx_streamer {
public:
  static constexpr int64_t kStartLeadNs = 10000000;

  FakeTxStreamer(std::shared_ptr<FakeUsrpState> st,
                 const uhd::stream_args_t &args)
      : st_(std::move(st)), format_(fake_format(args.cpu_format)) {
    channels_.assign(args.channels.begin(), args.channels.end());
    if (channels_.empty()) {
      channels_.push_back(0);
    }
    std::lock_guard lock(st_->m);
    ++st_->live_tx;
  }
  ~FakeTxStreamer() override {
    std::lock_guard lock(st_->m);
    --st_->live_tx;
  }
  size_t get_num_channels() const override { return channels_.size(); }
  size_t get_max_num_samps() const override { return st_->max_samps; }

  size_t send(const buffs_type &buffs, const size_t n,
              const uhd::tx_metadata_t &md, const double timeout) override {
    std::unique_lock lock(st_->m);
    if (st_->tx_fail) {
      throw uhd::io_error("fake: transmit failed");
    }
    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::microseconds(static_cast<int64_t>(
                              std::llround(timeout * 1e6)));
    check_underflow();
    if (dropping_) {
      dropping_ = !md.end_of_burst;
      return n;
    }
    if (!in_burst_) {
      rate_ = st_->tx[channels_[0]].rate;
      const int64_t now = st_->device_now();
      if (md.has_time_spec) {
        const int64_t t = fake_ns(md.time_spec);
        if (t < now) {
          report(uhd::async_metadata_t::EVENT_CODE_TIME_ERROR, t);
          dropping_ = !md.end_of_burst;
          return n;
        }
        n_ = sdrstream::sim::sampleIndexAt(t, rate_);
      } else {
        n_ = sdrstream::sim::sampleIndexAt(now + kStartLeadNs, rate_);
      }
      in_burst_ = true;
      st_->tx_bursts.emplace_back(sdrstream::sim::sampleTime(n_, rate_), 0);
    }
    const auto size = sdrstream::sim::formatBytes(format_);
    size_t sent = 0;
    while (sent < n) {
      const int64_t dev = st_->device_now();
      const int64_t ahead = n_ - sdrstream::sim::sampleIndexAt(dev, rate_);
      const int64_t room = st_->tx_buffer - ahead;
      if (room <= 0) {
        const auto now = std::chrono::steady_clock::now();
        if (now >= deadline) {
          return sent;
        }
        st_->cv.wait_until(
            lock,
            std::min(deadline, now + std::chrono::nanoseconds(
                                         sdrstream::sim::sampleTime(
                                             n_ - st_->tx_buffer + 1, rate_) -
                                         dev)));
        continue;
      }
      const size_t k = std::min(n - sent, static_cast<size_t>(room));
      for (size_t p = 0; p < channels_.size(); ++p) {
        st_->tx_data[channels_[p]].append(
            static_cast<const char *>(buffs[p]) + sent * size, k * size);
      }
      n_ += static_cast<int64_t>(k);
      st_->tx_bursts.back().second += k;
      sent += k;
    }
    if (md.end_of_burst) {
      in_burst_ = false;
      report(uhd::async_metadata_t::EVENT_CODE_BURST_ACK,
             sdrstream::sim::sampleTime(n_, rate_));
    }
    return n;
  }

  bool recv_async_msg(uhd::async_metadata_t &md, double timeout) override {
    std::unique_lock lock(st_->m);
    const auto deadline = std::chrono::steady_clock::now() +
                          std::chrono::microseconds(static_cast<int64_t>(
                              std::llround(timeout * 1e6)));
    for (;;) {
      check_underflow();
      if (!async_.empty()) {
        md = async_.front();
        async_.pop_front();
        return true;
      }
      const auto now = std::chrono::steady_clock::now();
      if (now >= deadline) {
        return false;
      }
      auto until = deadline;
      if (in_burst_) {
        const int64_t left =
            sdrstream::sim::sampleTime(n_, rate_) - st_->device_now() + 1000;
        until = std::min(
            until, now + std::chrono::nanoseconds(std::max<int64_t>(left, 0)));
      }
      st_->cv.wait_until(lock, until);
    }
  }
  void post_output_action(const std::shared_ptr<uhd::rfnoc::action_info> &,
                          const size_t) override {}
  uhd::device_addr_t get_stream_info(const size_t) const override { return {}; }

private:
  // Under m.
  void report(uhd::async_metadata_t::event_code_t code, int64_t t) {
    uhd::async_metadata_t md;
    md.channel = 0;
    md.has_time_spec = true;
    md.time_spec = fake_spec(t);
    md.event_code = code;
    async_.push_back(md);
    st_->cv.notify_all();
  }
  void check_underflow() {
    if (in_burst_ &&
        st_->device_now() > sdrstream::sim::sampleTime(n_, rate_)) {
      in_burst_ = false;
      report(uhd::async_metadata_t::EVENT_CODE_UNDERFLOW,
             sdrstream::sim::sampleTime(n_, rate_));
    }
  }

  std::shared_ptr<FakeUsrpState> st_;
  sdrstream::sim::Format format_;
  std::vector<size_t> channels_;
  bool in_burst_ = false;
  bool dropping_ = false;
  int64_t n_ = 0;
  double rate_ = 1e6;
  std::deque<uhd::async_metadata_t> async_;
};

class FakeUsrp : public UsrpOps {
public:
  explicit FakeUsrp(std::shared_ptr<FakeUsrpState> st) : st_(std::move(st)) {}

  std::string get_mboard_name() override {
    std::lock_guard lock(st_->m);
    return st_->mboard;
  }
  bool is_rfnoc() override {
    std::lock_guard lock(st_->m);
    return st_->rfnoc;
  }
  uhd::dict<std::string, std::string> get_usrp_info(Dir dir,
                                                    size_t chan) override {
    uhd::dict<std::string, std::string> d;
    d["mboard_id"] = get_mboard_name();
    d[dir == Dir::RX ? "rx_id" : "tx_id"] = "fake" + std::to_string(chan);
    return d;
  }
  size_t get_num_channels(Dir dir) override {
    std::lock_guard lock(st_->m);
    return dir == Dir::RX ? st_->rx_channels : st_->tx_channels;
  }
  double get_master_clock_rate() override {
    return FakeUsrpState::kMasterClock;
  }
  std::vector<std::string> get_clock_sources() override {
    return {"internal", "external", "gpsdo"};
  }
  std::vector<std::string> get_time_sources() override {
    return {"internal", "external", "gpsdo"};
  }
  void set_clock_source(const std::string &s) override {
    st_->log("set_clock_source " + s);
  }
  void set_time_source(const std::string &s) override {
    st_->log("set_time_source " + s);
  }

  uhd::time_spec_t get_time_now() override {
    std::lock_guard lock(st_->m);
    st_->record("get_time_now");
    return fake_spec(st_->device_now());
  }
  uhd::time_spec_t get_time_last_pps() override {
    std::lock_guard lock(st_->m);
    return fake_spec(st_->last_pps_ns);
  }
  void set_time_now(const uhd::time_spec_t &t) override {
    std::lock_guard lock(st_->m);
    st_->offset_ns = fake_ns(t) - sdrstream::host_now_ns();
    st_->record("set_time_now " + std::to_string(fake_ns(t)));
  }
  void set_time_next_pps(const uhd::time_spec_t &t) override {
    st_->log("set_time_next_pps " + std::to_string(fake_ns(t)));
  }
  void set_command_time(const uhd::time_spec_t &t) override {
    std::lock_guard lock(st_->m);
    st_->command_ns = fake_ns(t);
  }
  void clear_command_time() override {
    std::lock_guard lock(st_->m);
    st_->command_ns.reset();
  }

  uhd::tune_result_t set_freq(Dir dir, const uhd::tune_request_t &req,
                              size_t chan) override {
    std::lock_guard lock(st_->m);
    auto &c = chan_(dir, chan);
    const double target = std::clamp(req.target_freq, 70e6, 6e9);
    const double rf = req.rf_freq_policy == uhd::tune_request_t::POLICY_MANUAL
                          ? req.rf_freq
                          : std::round(target / 250e3) * 250e3;
    const double sign = dir == Dir::RX ? 1.0 : -1.0;
    uhd::tune_result_t r;
    r.target_rf_freq = rf;
    r.actual_rf_freq = rf;
    r.target_dsp_freq = sign * (rf - target);
    r.actual_dsp_freq = r.target_dsp_freq;
    c.freq = target;
    std::ostringstream os;
    os.precision(12);
    os << "set_freq " << name(dir) << chan << " " << target << " rf=" << rf;
    if (!req.args.to_string().empty()) {
      os << " args=" << req.args.to_string();
    }
    st_->record(os.str());
    return r;
  }
  double get_freq(Dir dir, size_t chan) override {
    std::lock_guard lock(st_->m);
    return chan_(dir, chan).freq;
  }
  uhd::freq_range_t get_freq_range(Dir, size_t) override {
    return uhd::freq_range_t(70e6, 6e9);
  }
  void set_rate(Dir dir, double rate, size_t chan) override {
    std::lock_guard lock(st_->m);
    const double div = std::max(
        1.0, std::round(FakeUsrpState::kMasterClock / std::max(rate, 1.0)));
    chan_(dir, chan).rate = FakeUsrpState::kMasterClock / div;
    st_->record("set_rate " + name(dir) + std::to_string(chan));
  }
  double get_rate(Dir dir, size_t chan) override {
    std::lock_guard lock(st_->m);
    return chan_(dir, chan).rate;
  }
  uhd::meta_range_t get_rates(Dir, size_t) override {
    return uhd::meta_range_t(62.5e3, 32e6);
  }
  void set_bandwidth(Dir dir, double bw, size_t chan) override {
    std::lock_guard lock(st_->m);
    chan_(dir, chan).bandwidth = std::round(bw / 100e3) * 100e3;
    st_->record("set_bandwidth " + name(dir) + std::to_string(chan));
  }
  double get_bandwidth(Dir dir, size_t chan) override {
    std::lock_guard lock(st_->m);
    if (dir == Dir::TX) {
      throw uhd::not_implemented_error("no TX bandwidth");
    }
    return chan_(dir, chan).bandwidth;
  }
  uhd::freq_range_t get_bandwidth_range(Dir dir, size_t) override {
    if (dir == Dir::TX) {
      throw uhd::not_implemented_error("no TX bandwidth");
    }
    return uhd::freq_range_t(200e3, 56e6, 100e3);
  }
  void set_gain(Dir dir, double gain, const std::string &n,
                size_t chan) override {
    std::lock_guard lock(st_->m);
    auto &g = chan_(dir, chan).gains;
    if (n.empty()) {
      g["LNA"] = std::clamp(std::round(gain), 0.0, 30.0);
      g["PGA"] = std::clamp(std::round((gain - g["LNA"]) * 2) / 2, 0.0, 46.0);
    } else if (g.count(n)) {
      g[n] = std::clamp(std::round(gain), 0.0, n == "LNA" ? 30.0 : 46.0);
    } else {
      throw uhd::key_error("no gain " + n);
    }
    st_->record("set_gain " + name(dir) + std::to_string(chan) + " " + n);
  }
  double get_gain(Dir dir, const std::string &n, size_t chan) override {
    std::lock_guard lock(st_->m);
    const auto &g = chan_(dir, chan).gains;
    return n.empty() ? g.at("LNA") + g.at("PGA") : g.at(n);
  }
  uhd::gain_range_t get_gain_range(Dir, const std::string &n, size_t) override {
    if (n == "LNA") {
      return uhd::gain_range_t(0, 30, 1);
    }
    if (n == "PGA") {
      return uhd::gain_range_t(0, 46, 0.5);
    }
    return uhd::gain_range_t(0, 76, 0.5);
  }
  std::vector<std::string> get_gain_names(Dir, size_t) override {
    return {"LNA", "PGA"};
  }
  void set_rx_agc(bool enable, size_t chan) override {
    st_->log("set_rx_agc " + std::to_string(chan) + " " +
             std::to_string(enable));
  }
  void set_antenna(Dir dir, const std::string &ant, size_t chan) override {
    std::lock_guard lock(st_->m);
    const auto ants = antennas(dir);
    if (std::find(ants.begin(), ants.end(), ant) == ants.end()) {
      throw uhd::value_error("no antenna " + ant);
    }
    chan_(dir, chan).antenna = ant;
    st_->record("set_antenna " + name(dir) + std::to_string(chan) + " " + ant);
  }
  std::string get_antenna(Dir dir, size_t chan) override {
    std::lock_guard lock(st_->m);
    return chan_(dir, chan).antenna;
  }
  std::vector<std::string> get_antennas(Dir dir, size_t) override {
    return antennas(dir);
  }
  void set_rx_dc_offset(bool enable, size_t chan) override {
    st_->log("set_rx_dc_offset " + std::to_string(chan) + " " +
             std::to_string(enable));
  }
  void set_rx_iq_balance(bool enable, size_t chan) override {
    st_->log("set_rx_iq_balance " + std::to_string(chan) + " " +
             std::to_string(enable));
  }

  std::vector<std::string> get_mboard_sensor_names() override {
    return {"ref_locked", "temp", "count", "label"};
  }
  uhd::sensor_value_t get_mboard_sensor(const std::string &n) override {
    if (n == "ref_locked") {
      return uhd::sensor_value_t("Ref", true, "locked", "unlocked");
    }
    if (n == "temp") {
      return uhd::sensor_value_t("Temp", 42.5, "C");
    }
    if (n == "count") {
      return uhd::sensor_value_t("Count", 7, "");
    }
    if (n == "label") {
      return uhd::sensor_value_t("Label", std::string("fake"), "");
    }
    throw uhd::key_error("no sensor " + n);
  }
  std::vector<std::string> get_sensor_names(Dir, size_t) override {
    return {"lo_locked"};
  }
  uhd::sensor_value_t get_sensor(Dir, const std::string &n,
                                 size_t chan) override {
    if (n != "lo_locked") {
      throw uhd::key_error("no sensor " + n);
    }
    return uhd::sensor_value_t("LO", chan == 0, "locked", "unlocked");
  }

  std::vector<std::string> get_gpio_banks() override { return {"FP0"}; }
  uint32_t get_gpio_attr(const std::string &bank,
                         const std::string &attr) override {
    std::lock_guard lock(st_->m);
    const auto it = st_->gpio.find(bank + "/" + attr);
    if (it == st_->gpio.end()) {
      throw uhd::key_error("no GPIO attribute " + attr);
    }
    return it->second;
  }
  void set_gpio_attr(const std::string &bank, const std::string &attr,
                     uint32_t value, uint32_t mask) override {
    std::lock_guard lock(st_->m);
    auto &v = st_->gpio.at(bank + "/" + attr);
    v = (v & ~mask) | (value & mask);
    st_->record("set_gpio_attr " + bank + "/" + attr + " " +
                std::to_string(value) + " " + std::to_string(mask));
  }

  bool tree_exists(const std::string &path) override {
    std::lock_guard lock(st_->m);
    if (st_->tree.count(path) || st_->opaque.count(path)) {
      return true;
    }
    return !children(path).empty();
  }
  std::vector<std::string> tree_list(const std::string &path) override {
    std::lock_guard lock(st_->m);
    const auto c = children(path);
    return {c.begin(), c.end()};
  }
  PropValue tree_get(const std::string &path, PropType type) override {
    std::lock_guard lock(st_->m);
    const auto it = st_->tree.find(path);
    if (it == st_->tree.end()) {
      if (st_->opaque.count(path) || !children(path).empty()) {
        throw uhd::type_error("Property " + path +
                              " exists, but was accessed with wrong type");
      }
      throw uhd::lookup_error("Path not found in tree: " + path);
    }
    if (static_cast<size_t>(type) != it->second.index()) {
      throw uhd::type_error("Property " + path +
                            " exists, but was accessed with wrong type");
    }
    return it->second;
  }
  void tree_set(const std::string &path, const PropValue &value) override {
    std::lock_guard lock(st_->m);
    auto &v = st_->tree.at(path);
    if (v.index() != value.index()) {
      throw uhd::type_error("Property " + path +
                            " exists, but was accessed with wrong type");
    }
    v = value;
    std::ostringstream os;
    os << "tree_set " << path << " ";
    std::visit([&](const auto &x) { os << x; }, value);
    st_->record(os.str());
    st_->cv.notify_all();
  }

  uhd::rx_streamer::sptr get_rx_stream(const uhd::stream_args_t &a) override {
    {
      std::lock_guard lock(st_->m);
      st_->record("get_rx_stream " + a.cpu_format + "/" + a.otw_format + " " +
                  std::to_string(a.channels.size()));
      if (st_->live_rx > 0) {
        st_->reopen_violation = true;
        throw uhd::runtime_error("an RX streamer is still live");
      }
      if (st_->mboard.find("B2") != std::string::npos) {
        st_->offset_ns += 1000;
      }
    }
    return std::make_shared<FakeRxStreamer>(st_, a);
  }
  uhd::tx_streamer::sptr get_tx_stream(const uhd::stream_args_t &a) override {
    st_->log("get_tx_stream " + std::to_string(a.channels.size()));
    return std::make_shared<FakeTxStreamer>(st_, a);
  }

private:
  static std::string name(Dir dir) { return dir == Dir::RX ? "rx" : "tx"; }
  static std::vector<std::string> antennas(Dir dir) {
    return dir == Dir::RX ? std::vector<std::string>{"RX2", "TX/RX"}
                          : std::vector<std::string>{"TX/RX"};
  }
  FakeUsrpState::Chan &chan_(Dir dir, size_t chan) {
    auto &v = dir == Dir::RX ? st_->rx : st_->tx;
    if (chan >= v.size()) {
      throw uhd::index_error("no channel " + std::to_string(chan));
    }
    return v[chan];
  }
  // Under m: names directly below path.
  std::set<std::string> children(const std::string &path) const {
    auto prefix = path;
    if (prefix.empty() || prefix.back() != '/') {
      prefix += '/';
    }
    std::set<std::string> out;
    auto add = [&](const std::string &p) {
      if (p.rfind(prefix, 0) == 0 && p.size() > prefix.size()) {
        out.insert(p.substr(prefix.size(),
                            p.find('/', prefix.size()) - prefix.size()));
      }
    };
    for (const auto &[p, v] : st_->tree) {
      add(p);
    }
    for (const auto &p : st_->opaque) {
      add(p);
    }
    return out;
  }

  std::shared_ptr<FakeUsrpState> st_;
};

} // namespace sdrstream::test
