#include "ctl.hpp"
#include "sdrstream/client.hpp"
#include "sdrstream/common/sigmf.hpp"
#include "sdrstream/wire/wire.hpp"
#include "sdrstreamd/server.hpp"

#include <gtest/gtest.h>

#include <cstring>
#include <filesystem>
#include <fstream>
#include <map>
#include <sstream>
#include <thread>
#include <unistd.h>

namespace fs = std::filesystem;
namespace sigmf = sdrstream::sigmf;
namespace wire = sdrstream::wire;
namespace v1 = sdrstream::v1;
using sdrstream::Client;

namespace {

using namespace std::chrono_literals;
constexpr double kRate = 1e6;

struct CtlResult {
  int status;
  std::string out;
  std::string err;
};

CtlResult ctl(std::vector<std::string> args) {
  args.insert(args.begin(), "sdrstreamctl");
  std::vector<const char *> argv;
  for (const auto &a : args) {
    argv.push_back(a.c_str());
  }
  std::ostringstream out, err;
  const int status =
      sdrstream::ctl::run(static_cast<int>(argv.size()), argv.data(), out, err);
  return {status, out.str(), err.str()};
}

std::string slurp(const fs::path &p) {
  std::ifstream in(p, std::ios::binary);
  std::ostringstream s;
  s << in.rdbuf();
  return s.str();
}

// n samples of a format, distinct along the ramp.
std::string samples(v1::SampleFormat f, size_t n, int seed = 0) {
  std::string out(n * wire::sample_size(f), '\0');
  for (size_t i = 0; i < 2 * n; ++i) {
    const int v = static_cast<int>((i * 7 + static_cast<size_t>(seed)) % 200);
    switch (f) {
    case v1::CF32: {
      const float x = static_cast<float>(v - 100) / 128.0f;
      std::memcpy(out.data() + 4 * i, &x, 4);
      break;
    }
    case v1::CS16: {
      const auto x = static_cast<int16_t>((v - 100) * 300);
      std::memcpy(out.data() + 2 * i, &x, 2);
      break;
    }
    case v1::CS8:
      out[i] = static_cast<char>(v - 100);
      break;
    default:
      out[i] = static_cast<char>(v + 28);
    }
  }
  return out;
}

std::string as_cf32(v1::SampleFormat f, const std::string &data) {
  const size_t n = data.size() / wire::sample_size(f);
  std::string out(n * 8, '\0');
  wire::convert(f, data.data(), v1::CF32, out.data(), n);
  return out;
}

class CtlTxTest : public ::testing::Test {
protected:
  void SetUp() override {
    sdrstream::ctl::reset_stop();
    name_ = ::testing::UnitTest::GetInstance()->current_test_info()->name();
    dir_ = fs::temp_directory_path() /
           ("sdrstream-ctl-tx-" + name_ + "-" + std::to_string(getpid()));
    fs::remove_all(dir_);
    fs::create_directories(dir_ / "run");
    sdrstreamd::ServerOptions o;
    o.listen = {"127.0.0.1:0"};
    o.unix_sockets = {(dir_ / "run/sdrstream.sock").string()};
    o.core.status_interval = std::chrono::milliseconds(0);
    server_ = std::make_unique<sdrstreamd::Server>(std::move(o));
    server_->start();
    tcp_ = server_->addresses()[0];
    unix_ = server_->addresses()[1];
  }
  void TearDown() override {
    server_.reset();
    fs::remove_all(dir_);
    sdrstream::ctl::reset_stop();
  }

  fs::path capture() const { return dir_ / "capture"; }

  // The tx arguments for a fresh simulator capturing to capture().
  std::vector<std::string> tx(std::vector<std::string> extra,
                              const std::string &server = "") {
    std::vector<std::string> args{
        "tx",
        "-s",
        server.empty() ? unix_ : server,
        "--driver-args",
        "driver=sdrstream_sim,tx_buffer=400000,serial=ctl-tx-" + name_ + "-" +
            std::to_string(++serial_),
        "--host-format",
        "cf32",
        "--setting",
        "tx_capture_path=" + capture().string()};
    args.insert(args.end(), extra.begin(), extra.end());
    return args;
  }

  bool wait_radios(size_t n) {
    Client client(unix_);
    for (int i = 0; i < 1000; ++i) {
      if (static_cast<size_t>(client.status().radios_size()) == n) {
        return true;
      }
      std::this_thread::sleep_for(10ms);
    }
    return false;
  }

  // The simulator's transmit log, written when the radio closed.
  std::map<std::string, std::string> sim_log() {
    EXPECT_TRUE(wait_radios(0));
    std::map<std::string, std::string> out;
    std::ifstream in(capture().string() + ".log");
    std::string line;
    while (std::getline(in, line)) {
      const auto eq = line.find('=');
      out[line.substr(0, eq)] = line.substr(eq + 1);
    }
    return out;
  }

  // (start ns, samples) of each burst in the simulator's log.
  std::vector<std::pair<int64_t, uint64_t>> bursts() {
    std::vector<std::pair<int64_t, uint64_t>> out;
    std::istringstream in(sim_log()["tx_bursts"]);
    std::string item;
    while (std::getline(in, item, ';')) {
      const auto colon = item.find(':');
      out.emplace_back(std::stoll(item.substr(0, colon)),
                       std::stoull(item.substr(colon + 1)));
    }
    return out;
  }

  fs::path recording(const std::string &name, v1::SampleFormat f,
                     const std::string &data, uint32_t channels = 1,
                     std::vector<sigmf::Capture> captures = {}) {
    const auto base = dir_ / name;
    sigmf::Global g;
    g.datatype = wire::sigmf_datatype(f);
    g.sample_rate = kRate;
    g.num_channels = channels;
    sigmf::Writer w(base, g);
    if (captures.empty()) {
      sigmf::Capture c;
      c.frequency = 915e6;
      captures.push_back(c);
    }
    for (const auto &c : captures) {
      w.capture(c);
    }
    w.write(data.data(), data.size() / wire::sample_size(f) / channels);
    w.close();
    return base;
  }

  std::string name_;
  fs::path dir_;
  int serial_ = 0;
  std::unique_ptr<sdrstreamd::Server> server_;
  std::string tcp_;
  std::string unix_;
};

TEST_F(CtlTxTest, SigmfIsTransmittedExactlyForEveryDatatype) {
  for (const auto f : {v1::CF32, v1::CS16, v1::CS8, v1::CU8}) {
    fs::remove(capture());
    const auto data = samples(f, 20000);
    const auto base = recording("in", f, data);
    const auto r = ctl(tx({"-i", base.string()}));
    ASSERT_EQ(r.status, 0) << r.err;
    EXPECT_NE(r.err.find("tx: 100%"), std::string::npos) << r.err;
    EXPECT_NE(r.err.find("underflows 0, late 0, rep 1/1"), std::string::npos)
        << r.err;
    EXPECT_EQ(slurp(capture()), as_cf32(f, data)) << wire::sigmf_datatype(f);
    const auto b = bursts();
    ASSERT_EQ(b.size(), 1u);
    EXPECT_EQ(b[0].second, 20000u);
  }
}

TEST_F(CtlTxTest, RepeatsAsTimedBursts) {
  const auto data = samples(v1::CS16, 20000);
  const auto base = recording("in", v1::CS16, data);
  auto r = ctl(tx({"-i", base.string(), "--repeat", "3", "--burst", "--gap",
                   "0.05", "-q"}));
  ASSERT_EQ(r.status, 0) << r.err;
  EXPECT_TRUE(r.err.empty()) << r.err;
  EXPECT_EQ(slurp(capture()), as_cf32(v1::CS16, data + data + data));
  const auto b = bursts();
  ASSERT_EQ(b.size(), 3u);
  // 20 ms of samples and a 50 ms gap apart, to the sample.
  for (size_t i = 1; i < b.size(); ++i) {
    EXPECT_NEAR(static_cast<double>(b[i].first - b[i - 1].first), 70e6, 1e3);
    EXPECT_EQ(b[i].second, 20000u);
  }

  // Continuous repeats are one burst.
  fs::remove(capture());
  r = ctl(tx({"-i", base.string(), "--repeat", "2"}));
  ASSERT_EQ(r.status, 0) << r.err;
  EXPECT_EQ(slurp(capture()), as_cf32(v1::CS16, data + data));
  ASSERT_EQ(bursts().size(), 1u);
}

TEST_F(CtlTxTest, TimedStart) {
  const auto data = samples(v1::CF32, 5000);
  const auto base = recording("in", v1::CF32, data);
  const auto r = ctl(tx({"-i", base.string(), "--start-at", "+0.6"}));
  ASSERT_EQ(r.status, 0) << r.err;
  const auto b = bursts();
  ASSERT_EQ(b.size(), 1u);
  // The simulator's clock starts near 0 when it opens.
  EXPECT_GE(b[0].first, 600000000);
  EXPECT_LT(b[0].first, 2600000000);
}

TEST_F(CtlTxTest, LateStartIsReportedAndStrictFails) {
  const auto base = recording("in", v1::CS16, samples(v1::CS16, 5000));
  auto r = ctl(tx({"-i", base.string(), "--start-at", "+0", "--burst"}));
  ASSERT_EQ(r.status, 0) << r.err;
  EXPECT_NE(r.err.find("late 1"), std::string::npos) << r.err;
  r = ctl(tx({"-i", base.string(), "--start-at", "+0", "--burst", "--strict"}));
  EXPECT_EQ(r.status, 1) << r.err;
  EXPECT_NE(r.err.find("--strict"), std::string::npos) << r.err;
}

TEST_F(CtlTxTest, RetunesAtEachCapture) {
  std::vector<sigmf::Capture> caps(3);
  caps[0].frequency = 915e6;
  caps[1].sample_start = 5000;
  caps[1].frequency = 916e6;
  caps[2].sample_start = 12000;
  caps[2].frequency = 917.5e6;
  const auto data = samples(v1::CS16, 20000);
  const auto base = recording("in", v1::CS16, data, 1, caps);
  const auto r = ctl(tx({"-i", base.string(), "--retune-captures"}));
  ASSERT_EQ(r.status, 0) << r.err;
  EXPECT_EQ(slurp(capture()), as_cf32(v1::CS16, data));
  EXPECT_EQ(sim_log()["tx_freq_log"], "0:915000000;5000:916000000;12000:"
                                      "917500000");
}

TEST_F(CtlTxTest, TwoChannels) {
  // Interleaved samples of two channels.
  const auto a = samples(v1::CS16, 3000, 1);
  const auto b = samples(v1::CS16, 3000, 2);
  std::string both(a.size() * 2, '\0');
  const void *in[] = {a.data(), b.data()};
  wire::interleave(in, 4, both.data(), 3000);
  const auto base = recording("in", v1::CS16, both, 2);
  auto r = ctl(tx(
      {"-i", base.string(), "--channels", "0,1", "--data", "tcp://127.0.0.1:0"},
      tcp_));
  ASSERT_EQ(r.status, 0) << r.err;
  EXPECT_EQ(slurp(capture()), as_cf32(v1::CS16, a));
  EXPECT_EQ(slurp(capture().string() + ".1"), as_cf32(v1::CS16, b));
  r = ctl(tx({"-i", base.string()}));
  EXPECT_EQ(r.status, 2);
  EXPECT_NE(r.err.find("2 channel(s) but 1"), std::string::npos) << r.err;
}

TEST_F(CtlTxTest, RawFileAndStdin) {
  const auto data = samples(v1::CS8, 7000);
  const auto raw = dir_ / "raw.cs8";
  std::ofstream(raw, std::ios::binary) << data;
  auto r = ctl(tx({"-i", raw.string(), "--raw", "--format", "cs8", "--rate",
                   "1M", "--freq", "915M", "--repeat", "2"}));
  ASSERT_EQ(r.status, 0) << r.err;
  EXPECT_EQ(slurp(capture()), as_cf32(v1::CS8, data + data));

  // Stdin from a pipe, written in pieces: a whole item split across
  // writes, and a pause.
  fs::remove(capture());
  int fds[2];
  ASSERT_EQ(::pipe(fds), 0);
  const int saved = ::dup(STDIN_FILENO);
  ::dup2(fds[0], STDIN_FILENO);
  ::close(fds[0]);
  std::thread writer([&] {
    const size_t cut = 3001;
    EXPECT_EQ(::write(fds[1], data.data(), cut), static_cast<ssize_t>(cut));
    std::this_thread::sleep_for(100ms);
    EXPECT_EQ(::write(fds[1], data.data() + cut, data.size() - cut),
              static_cast<ssize_t>(data.size() - cut));
    ::close(fds[1]);
  });
  r = ctl(tx({"-i", "-", "--format", "cs8", "--rate", "1M", "--freq", "915M"}));
  writer.join();
  ::dup2(saved, STDIN_FILENO);
  ::close(saved);
  ASSERT_EQ(r.status, 0) << r.err;
  EXPECT_EQ(slurp(capture()), as_cf32(v1::CS8, data));
  // The pause may underflow the stream and start a new burst; the last
  // sample ends a burst either way.
  const auto b = bursts();
  ASSERT_GE(b.size(), 1u);
  uint64_t total = 0;
  for (const auto &x : b) {
    total += x.second;
  }
  EXPECT_EQ(total, 7000u);
}

TEST_F(CtlTxTest, Interrupted) {
  const auto base = recording("in", v1::CS16, samples(v1::CS16, 10000));
  CtlResult r;
  std::thread t(
      [&] { r = ctl(tx({"-i", base.string(), "--repeat", "forever"})); });
  for (int i = 0; i < 1000 && slurp(capture()).size() < 100000; ++i) {
    std::this_thread::sleep_for(10ms);
  }
  sdrstream::ctl::request_stop();
  t.join();
  EXPECT_EQ(r.status, 0) << r.err;
  EXPECT_NE(r.err.find("rep "), std::string::npos) << r.err;
  EXPECT_GT(slurp(capture()).size(), 0u);
  EXPECT_TRUE(wait_radios(0));
}

TEST_F(CtlTxTest, Errors) {
  const auto base = recording("in", v1::CS16, samples(v1::CS16, 100));
  const auto in = base.string();
  EXPECT_NE(ctl({"tx", "-s", unix_}).status, 0);
  EXPECT_EQ(ctl(tx({"-i", (dir_ / "none").string()})).status, 2);
  EXPECT_EQ(ctl(tx({"-i", (dir_ / "none").string(), "--raw"})).status, 2);
  EXPECT_EQ(ctl(tx({"-i", "-", "--raw"})).status, 2);
  EXPECT_EQ(ctl(tx({"-i", "-", "--repeat", "2"})).status, 2);
  EXPECT_EQ(ctl(tx({"-i", "-", "--burst"})).status, 2);
  EXPECT_EQ(ctl(tx({"-i", in, "--format", "cs8"})).status, 2);
  EXPECT_EQ(ctl(tx({"-i", in, "--repeat", "0"})).status, 2);
  EXPECT_EQ(ctl(tx({"-i", in, "--repeat", "often"})).status, 2);
  EXPECT_EQ(ctl(tx({"-i", in, "--direction", "rx"})).status, 2);
  const auto raw = dir_ / "raw";
  std::ofstream(raw) << "12345678";
  auto r = ctl(tx({"-i", raw.string(), "--raw", "--retune-captures"}));
  EXPECT_EQ(r.status, 2);
  EXPECT_NE(r.err.find("core:frequency"), std::string::npos) << r.err;
  r = ctl({"tx", "-s", unix_, "--driver-args", "driver=nonexistent", "-i", in});
  EXPECT_EQ(r.status, 1);
  EXPECT_NE(r.err.find("error: radio open"), std::string::npos) << r.err;
  r = ctl(tx({"-i", raw.string(), "--raw", "--channels", "7"}));
  EXPECT_EQ(r.status, 1);
  EXPECT_NE(r.err.find("error: "), std::string::npos) << r.err;
  EXPECT_TRUE(wait_radios(0));
}

} // namespace
