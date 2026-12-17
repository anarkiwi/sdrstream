#include "ctl.hpp"
#include "sdrstream/client.hpp"
#include "sdrstream/common/sigmf.hpp"
#include "sdrstream/common/time.hpp"
#include "sdrstreamd/server.hpp"
#include "sim_signal.hpp"
#include "test_util.hpp"

#include <gtest/gtest.h>

#include <complex>
#include <filesystem>
#include <fstream>
#include <regex>
#include <sstream>
#include <sys/wait.h>
#include <thread>
#include <unistd.h>

namespace fs = std::filesystem;
namespace sigmf = sdrstream::sigmf;
namespace sim = sdrstream::sim;
using namespace sdrstream::test;
using sdrstream::Client;

namespace {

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

// Samples of a CS16 recording as complex values of full scale 1.
std::vector<std::complex<double>> read_cs16(sigmf::Reader &r) {
  std::vector<int16_t> raw(2 * r.samples());
  EXPECT_EQ(r.read(raw.data(), r.samples()), r.samples());
  std::vector<std::complex<double>> out;
  for (size_t i = 0; i < r.samples(); ++i) {
    out.emplace_back(raw[2 * i] / 32767.0, raw[2 * i + 1] / 32767.0);
  }
  return out;
}

constexpr double kRate = 1e6;
constexpr double kTone = 100e3;
constexpr double kTol = 2.0 / 32767.0;

bool matches_from(const std::vector<std::complex<double>> &got, int64_t n0,
                  size_t count) {
  for (size_t i = 0; i < count; ++i) {
    const auto want =
        sim::toneSample(0, n0 + static_cast<int64_t>(i), kRate, kTone);
    if (std::abs(got[i] - want) > kTol) {
      return false;
    }
  }
  return true;
}

// The device sample index of the first recorded sample: the simulator's
// noise makes each index's samples distinct.
std::optional<int64_t> find_index(const std::vector<std::complex<double>> &got,
                                  int64_t limit) {
  for (int64_t n = 0; n < limit; ++n) {
    if (matches_from(got, n, 4)) {
      return n;
    }
  }
  return std::nullopt;
}

class CtlTest : public ::testing::Test {
protected:
  void SetUp() override {
    sdrstream::ctl::reset_stop();
    const auto *info = ::testing::UnitTest::GetInstance()->current_test_info();
    name_ = info->name();
    dir_ = fs::temp_directory_path() /
           ("sdrstream-ctl-" + name_ + "-" + std::to_string(getpid()));
    fs::remove_all(dir_);
    fs::create_directories(dir_);
    server_ = start_server(dir_ / "run/sdrstream.sock");
    tcp_ = server_->addresses()[0];
    unix_ = server_->addresses()[1];
  }

  static std::unique_ptr<sdrstreamd::Server>
  start_server(const fs::path &socket,
               std::chrono::milliseconds status_interval = {}) {
    sdrstreamd::ServerOptions o;
    o.listen = {"127.0.0.1:0"};
    o.unix_sockets = {socket.string()};
    o.core.status_interval = status_interval;
    auto server = std::make_unique<sdrstreamd::Server>(std::move(o));
    server->start();
    return server;
  }

  // Wait until a file has at least size bytes.
  static bool wait_size(const fs::path &p, uintmax_t size) {
    for (int i = 0; i < 1000; ++i) {
      std::error_code ec;
      if (fs::file_size(p, ec) >= size && !ec) {
        return true;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return false;
  }

  // Labels and comments of a recording's annotations.
  static std::vector<std::pair<std::string, std::string>>
  annotations(const fs::path &base) {
    sigmf::Reader rec(base);
    std::vector<std::pair<std::string, std::string>> out;
    for (const auto &a : rec.metadata().annotations) {
      out.emplace_back(a.label, a.comment);
    }
    return out;
  }
  void TearDown() override {
    server_.reset();
    fs::remove_all(dir_);
    sdrstream::ctl::reset_stop();
  }

  std::string sim_args(const std::string &extra = "") {
    return "driver=sdrstream_sim,serial=ctl-" + name_ + "-" +
           std::to_string(++serial_) + extra;
  }

  void open(const std::string &radio, const std::string &extra = "") {
    const auto r = ctl({"-s", unix_, "radio", "open", "-r", radio,
                        "--driver-args", sim_args(extra), "--rate", "1M"});
    ASSERT_EQ(r.status, 0) << r.err;
  }

  bool wait_radios(size_t n) {
    Client client(unix_);
    for (int i = 0; i < 500; ++i) {
      if (static_cast<size_t>(client.status().radios_size()) == n) {
        return true;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return false;
  }

  std::string name_;
  fs::path dir_;
  int serial_ = 0;
  std::unique_ptr<sdrstreamd::Server> server_;
  std::string tcp_;
  std::string unix_;
};

TEST_F(CtlTest, RadioLifecycle) {
  auto r = ctl({"-s", unix_, "radio", "open", "-r", "r1", "--backend", "soapy",
                "--driver-args", sim_args(), "--freq", "100M", "--rate", "1M",
                "--gain", "10"});
  ASSERT_EQ(r.status, 0) << r.err;
  EXPECT_NE(r.out.find("configure:"), std::string::npos) << r.out;
  EXPECT_NE(r.out.find("freq: 1e+08"), std::string::npos) << r.out;
  // The radio stays open after the command's session ends.
  r = ctl({"status", "-s", unix_});
  EXPECT_NE(r.out.find("radio_id: r1"), std::string::npos) << r.out;
  EXPECT_NE(r.out.find("lifetime: PERSISTENT"), std::string::npos);

  r = ctl({"radio", "configure", "-r", "r1", "--gain", "20", "-s", tcp_});
  EXPECT_EQ(r.status, 0) << r.err;
  EXPECT_NE(r.out.find("gain: 20"), std::string::npos) << r.out;
  r = ctl({"radio", "info", "-r", "r1", "--server", unix_});
  EXPECT_EQ(r.status, 0) << r.err;
  EXPECT_NE(r.out.find("hardware_key: sim"), std::string::npos);

  r = ctl({"-s", unix_, "tune", "-r", "r1", "101M", "--channel", "0"});
  EXPECT_EQ(r.status, 0) << r.err;
  EXPECT_NE(r.out.find("actual_rf: 1.01e+08"), std::string::npos) << r.out;
  r = ctl({"-s", unix_, "tune", "-r", "r1", "102M", "--at", "+0.05"});
  EXPECT_EQ(r.status, 0) << r.err;
  EXPECT_NE(r.out.find("mode: DEVICE_TIMED"), std::string::npos) << r.out;
  r = ctl({"-s", unix_, "tune", "-r", "r1", "103M", "--at", "+0.05", "--clock",
           "host", "--direction", "rx", "--lo-offset", "1M"});
  EXPECT_EQ(r.status, 0) << r.err;
  EXPECT_NE(r.out.find("mode: HOST_SCHEDULED"), std::string::npos) << r.out;
  r = ctl({"-s", unix_, "tune", "-r", "r1", "1M", "--clock", "host"});
  EXPECT_EQ(r.status, 2);

  r = ctl({"-s", unix_, "time", "set", "-r", "r1", "5"});
  EXPECT_EQ(r.status, 0) << r.err;
  r = ctl({"-s", unix_, "time", "get", "-r", "r1"});
  EXPECT_EQ(r.status, 0) << r.err;
  const std::regex dev("device_time_ns: ([0-9]+)");
  std::smatch m;
  ASSERT_TRUE(std::regex_search(r.out, m, dev)) << r.out;
  EXPECT_GE(std::stoll(m[1]), 5000000000LL);
  EXPECT_LT(std::stoll(m[1]), 15000000000LL);
  r = ctl({"-s", unix_, "time", "set", "-r", "r1", "now", "--pps"});
  EXPECT_EQ(r.status, 0) << r.err;
  r = ctl({"-s", unix_, "time", "set", "-r", "r1", "now", "--what", "GPS"});
  EXPECT_EQ(r.status, 1);

  r = ctl({"-s", unix_, "radio", "close", "-r", "r1"});
  EXPECT_EQ(r.status, 0) << r.err;
  r = ctl({"-s", unix_, "radio", "info", "-r", "r1"});
  EXPECT_EQ(r.status, 1);
  EXPECT_NE(r.err.find("NOT_FOUND"), std::string::npos) << r.err;
}

TEST_F(CtlTest, RadioConfigFileAndErrors) {
  const auto cfg = dir_ / "radio.yaml";
  std::ofstream(cfg) << "radio_id: cfg\n"
                        "driver_args: '"
                     << sim_args()
                     << "'\n"
                        "channels: [{channel: 0, freq: 433.92e6, rate: 1e6}]\n";
  auto r = ctl({"-s", unix_, "radio", "open", "-c", cfg.string(), "--freq",
                "434M", "--setting", "tone_offset=1000"});
  ASSERT_EQ(r.status, 0) << r.err;
  EXPECT_NE(r.out.find("freq: 4.34e+08"), std::string::npos) << r.out;
  r = ctl({"-s", unix_, "setting", "get", "-r", "cfg", "tone_offset"});
  EXPECT_NE(r.out.find("s: \"1000.0"), std::string::npos) << r.out;
  r = ctl({"-s", unix_, "radio", "configure", "-c", cfg.string()});
  EXPECT_EQ(r.status, 0) << r.err;
  EXPECT_NE(r.out.find("freq: 433920000"), std::string::npos) << r.out;
  r = ctl({"-s", unix_, "radio", "open", "-c", cfg.string()});
  EXPECT_EQ(r.status, 1);
  EXPECT_NE(r.err.find("ALREADY_EXISTS"), std::string::npos) << r.err;

  const auto typo = dir_ / "typo.yaml";
  std::ofstream(typo) << "radio_id: t\nchannels: [{chanel: 0}]\n";
  r = ctl({"-s", unix_, "radio", "open", "-c", typo.string()});
  EXPECT_EQ(r.status, 2);
  EXPECT_NE(r.err.find("channels[0].chanel: unknown field"), std::string::npos)
      << r.err;
  r = ctl({"-s", unix_, "radio", "open", "-c", (dir_ / "none.yaml").string()});
  EXPECT_EQ(r.status, 2);
  EXPECT_NE(r.err.find("cannot read"), std::string::npos);
  r = ctl({"-s", unix_, "radio", "open", "--driver-args", sim_args()});
  EXPECT_EQ(r.status, 2);
  EXPECT_NE(r.err.find("radio id is needed"), std::string::npos);
  r = ctl({"-s", unix_, "radio", "configure", "--gain", "10"});
  EXPECT_EQ(r.status, 2);
  r = ctl({"-s", unix_, "radio", "open", "-r", "x", "--freq", "fast"});
  EXPECT_EQ(r.status, 2);
  EXPECT_NE(r.err.find("not a number: 'fast'"), std::string::npos);
  r = ctl({"-s", unix_, "radio", "open", "-r", "x", "--driver-args",
           "driver=nonexistent"});
  EXPECT_EQ(r.status, 1);
  r = ctl({"radio"});
  EXPECT_NE(r.status, 0);
}

TEST_F(CtlTest, PersistentStreams) {
  open("r");
  auto r = ctl({"-s", unix_, "stream", "create", "s1", "-r", "r", "--format",
                "cs16", "--socket", "push", "--tags", "--hwm", "4"});
  ASSERT_EQ(r.status, 0) << r.err;
  EXPECT_NE(r.out.find("endpoints:"), std::string::npos) << r.out;
  EXPECT_NE(r.out.find("item_size: 4"), std::string::npos) << r.out;
  r = ctl({"-s", unix_, "stream", "start", "s1"});
  EXPECT_EQ(r.status, 0) << r.err;
  r = ctl({"-s", unix_, "status"});
  EXPECT_NE(r.out.find("stream_id: s1"), std::string::npos) << r.out;
  EXPECT_NE(r.out.find("state: STARTED"), std::string::npos) << r.out;
  r = ctl({"-s", unix_, "stream", "stop", "s1"});
  EXPECT_EQ(r.status, 0) << r.err;
  r = ctl({"-s", unix_, "stream", "delete", "s1"});
  EXPECT_EQ(r.status, 0) << r.err;
  r = ctl({"-s", unix_, "stream", "delete", "s1"});
  EXPECT_EQ(r.status, 1);
  r = ctl({"-s", unix_, "stream", "create", "s2", "-r", "r", "--layout",
           "sideways"});
  EXPECT_EQ(r.status, 2);
  r = ctl(
      {"-s", unix_, "stream", "create", "s3", "-r", "r", "--compress", "zstd"});
  ASSERT_EQ(r.status, 0) << r.err;
  EXPECT_NE(r.out.find("codec: ZSTD"), std::string::npos) << r.out;
  EXPECT_NE(r.out.find("level: 1"), std::string::npos) << r.out;
  r = ctl({"-s", unix_, "stream", "create", "s4", "-r", "r", "--direction",
           "tx", "--compress", "zstd"});
  EXPECT_EQ(r.status, 1) << r.err;
  EXPECT_NE(r.err.find("UNSUPPORTED"), std::string::npos) << r.err;
  r = ctl({"-s", unix_, "stream", "create", "s5", "-r", "r", "--squelch=-30",
           "--squelch-tau", "10u", "--squelch-ramp", "2"});
  ASSERT_EQ(r.status, 0) << r.err;
  EXPECT_NE(r.out.find("threshold_db: -30"), std::string::npos) << r.out;
  EXPECT_NE(r.out.find("alpha: 0.09"), std::string::npos) << r.out;
  r = ctl({"-s", unix_, "stream", "create", "s6", "-r", "r", "--squelch", "-30",
           "--squelch-channel", "7"});
  EXPECT_EQ(r.status, 1) << r.err;
  EXPECT_NE(r.err.find("INVALID_ARGUMENT"), std::string::npos) << r.err;
  r = ctl({"-s", unix_, "stream", "create", "s7", "-r", "r", "--squelch-ramp",
           "2"});
  EXPECT_EQ(r.status, 2) << r.err;
}

TEST_F(CtlTest, SequencesAndPending) {
  open("q");
  const auto seq = dir_ / "seq.yaml";
  std::ofstream(seq) << "steps:\n"
                        "  - tune: {radio_id: q, freq: 101e6}\n"
                        "  - get_time: {radio_id: q}\n";
  auto r = ctl({"-s", unix_, "seq", "run", seq.string()});
  ASSERT_EQ(r.status, 0) << r.err;
  EXPECT_NE(r.out.find("sequence:"), std::string::npos) << r.out;
  EXPECT_NE(r.out.find("device_time_ns"), std::string::npos) << r.out;

  const auto rep = dir_ / "rep.yaml";
  std::ofstream(rep) << "repeat: 2\nsteps: [{get_time: {radio_id: q}}]\n";
  r = ctl({"-s", unix_, "seq", "run", rep.string()});
  EXPECT_EQ(r.status, 0) << r.err;
  EXPECT_NE(r.out.find("sequence_progress"), std::string::npos) << r.out;

  const auto bad = dir_ / "bad.yaml";
  std::ofstream(bad) << "continue_on_error: true\n"
                        "steps: [{tune: {radio_id: missing}}]\n";
  r = ctl({"-s", unix_, "seq", "run", bad.string()});
  EXPECT_EQ(r.status, 1);
  std::ofstream(bad) << "stepz: []\n";
  r = ctl({"-s", unix_, "seq", "run", bad.string()});
  EXPECT_EQ(r.status, 2);
  r = ctl({"-s", unix_, "seq", "run", (dir_ / "none.yaml").string()});
  EXPECT_EQ(r.status, 2);

  // A timed command keeps its session, and so the command, waiting.
  CtlResult waiting;
  std::thread t([&] {
    waiting = ctl({"-s", unix_, "tune", "-r", "q", "1G", "--at", "+30",
                   "--clock", "host"});
  });
  std::string id;
  const std::regex rid("- request_id: ([0-9]+)");
  for (int i = 0; i < 200 && id.empty(); ++i) {
    r = ctl({"-s", unix_, "pending", "list"});
    std::smatch m;
    if (std::regex_search(r.out, m, rid)) {
      id = m[1];
    } else {
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  }
  ASSERT_FALSE(id.empty());
  r = ctl({"-s", unix_, "pending", "cancel", id});
  EXPECT_EQ(r.status, 0) << r.err;
  t.join();
  EXPECT_EQ(waiting.status, 1);
  EXPECT_NE(waiting.err.find("CANCELLED"), std::string::npos) << waiting.err;
  r = ctl({"-s", unix_, "pending", "cancel", "999"});
  EXPECT_EQ(r.status, 1);

  // A forever sequence runs until interrupted.
  const auto forever = dir_ / "forever.yaml";
  std::ofstream(forever)
      << "forever: true\nsteps: [{at: {clock: HOST, rel_ns: 10000000}, "
         "get_time: {radio_id: q}}]\n";
  std::thread stopper([] {
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    sdrstream::ctl::request_stop();
  });
  r = ctl({"-s", unix_, "seq", "run", forever.string()});
  stopper.join();
  EXPECT_EQ(r.status, 130);
}

TEST_F(CtlTest, DriverAccess) {
  open("d");
  auto r = ctl({"-s", unix_, "setting", "list", "-r", "d"});
  ASSERT_EQ(r.status, 0) << r.err;
  EXPECT_NE(r.out.find("overflow_every"), std::string::npos);
  r = ctl({"-s", unix_, "setting", "set", "-r", "d", "tone_offset", "2500"});
  EXPECT_EQ(r.status, 0) << r.err;
  EXPECT_NE(r.out.find("s: \"2500.0"), std::string::npos) << r.out;
  r = ctl({"-s", unix_, "setting", "set", "-r", "d", "self_test", "true",
           "--type", "bool"});
  EXPECT_EQ(r.status, 0) << r.err;
  EXPECT_NE(r.out.find("s: true"), std::string::npos) << r.out;
  r = ctl({"-s", unix_, "setting", "exists", "-r", "d", "self_test"});
  EXPECT_NE(r.out.find("exists: true"), std::string::npos) << r.out;
  r = ctl({"-s", unix_, "setting", "get", "-r", "d", "nope"});
  EXPECT_EQ(r.status, 1);
  r = ctl(
      {"-s", unix_, "setting", "set", "-r", "d", "x", "1", "--type", "matrix"});
  EXPECT_EQ(r.status, 2);

  r = ctl({"-s", unix_, "register", "set", "-r", "d", "sim", "0x1234",
           "--address", "3"});
  EXPECT_EQ(r.status, 0) << r.err;
  r = ctl({"-s", unix_, "register", "set", "-r", "d", "sim", "0xff",
           "--address", "3", "--mask", "0x0f"});
  EXPECT_EQ(r.status, 0) << r.err;
  r = ctl({"-s", unix_, "register", "get", "-r", "d", "sim", "--address", "3"});
  EXPECT_NE(r.out.find("u: 4671"), std::string::npos) << r.out;
  r = ctl({"-s", unix_, "register", "list", "-r", "d"});
  EXPECT_NE(r.out.find("- sim"), std::string::npos) << r.out;

  r = ctl({"-s", unix_, "gpio", "set", "-r", "d", "MAIN", "5"});
  EXPECT_EQ(r.status, 0) << r.err;
  r = ctl({"-s", unix_, "gpio", "get", "-r", "d", "MAIN"});
  EXPECT_NE(r.out.find("u: 5"), std::string::npos) << r.out;
  r = ctl({"-s", unix_, "gpio", "exists", "-r", "d", "AUX"});
  EXPECT_EQ(r.status, 0) << r.err;

  r = ctl({"-s", unix_, "sensor", "list", "-r", "d", "--channel", "0",
           "--direction", "rx"});
  EXPECT_EQ(r.status, 0) << r.err;
  r = ctl({"-s", unix_, "sensor", "set", "-r", "d", "x", "1"});
  EXPECT_NE(r.status, 0);
  r = ctl({"-s", unix_, "property", "get", "-r", "d", "/mboards/0/name"});
  EXPECT_EQ(r.status, 1);
  EXPECT_NE(r.err.find("UNSUPPORTED"), std::string::npos) << r.err;
  r = ctl({"-s", unix_, "property", "list", "-r", "d"});
  EXPECT_EQ(r.status, 1);
}

TEST_F(CtlTest, RxSigmfMatchesTheSimulator) {
  const auto base = dir_ / "cap";
  const int64_t before = sdrstream::host_now_ns();
  auto r = ctl({"rx",        "-s",          unix_,
                "--backend", "SOAPY",       "--driver-args",
                sim_args(),  "--freq",      "100M",
                "--rate",    "1M",          "--format",
                "cs16",      "--nsamples",  "200000",
                "-o",        base.string(), "--description",
                "a test",    "--author",    "me"});
  ASSERT_EQ(r.status, 0) << r.err;
  EXPECT_TRUE(r.out.empty());
  EXPECT_NE(r.err.find("100%"), std::string::npos) << r.err;
  // The radio and stream had session lifetime.
  EXPECT_TRUE(wait_radios(0));

  sigmf::Reader rec(base);
  EXPECT_EQ(rec.samples(), 200000u);
  const auto &m = rec.metadata();
  EXPECT_EQ(m.global.datatype, "ci16_le");
  EXPECT_EQ(m.global.sample_rate, kRate);
  EXPECT_EQ(m.global.recorder, "sdrstream");
  EXPECT_EQ(m.global.hw, "sdrstream_sim (sim)");
  EXPECT_EQ(m.global.description, "a test");
  EXPECT_EQ(m.global.author, "me");
  ASSERT_EQ(m.captures.size(), 1u);
  EXPECT_EQ(m.captures[0].frequency, 100e6);
  ASSERT_TRUE(m.captures[0].datetime_ns);
  EXPECT_GT(*m.captures[0].datetime_ns, before - 1000000000LL);
  EXPECT_LT(*m.captures[0].datetime_ns, sdrstream::host_now_ns());
  EXPECT_TRUE(m.annotations.empty());

  const auto got = read_cs16(rec);
  const auto n0 = find_index(got, 10 * static_cast<int64_t>(kRate));
  ASSERT_TRUE(n0);
  EXPECT_TRUE(matches_from(got, *n0, got.size()));
}

TEST_F(CtlTest, RxCompressedMatchesTheSimulator) {
  const auto base = dir_ / "zcap";
  auto r = ctl({"rx", "-s", unix_, "--driver-args", sim_args(), "--freq",
                "100M", "--rate", "1M", "--format", "cs16", "--nsamples",
                "200000", "--compress", "zstd:3", "-o", base.string()});
  ASSERT_EQ(r.status, 0) << r.err;
  EXPECT_NE(r.err.find("100%"), std::string::npos) << r.err;
  EXPECT_NE(r.err.find(" Mbps, ratio "), std::string::npos) << r.err;
  sigmf::Reader rec(base);
  EXPECT_EQ(rec.samples(), 200000u);
  EXPECT_TRUE(rec.metadata().annotations.empty());
  const auto got = read_cs16(rec);
  const auto n0 = find_index(got, 10 * static_cast<int64_t>(kRate));
  ASSERT_TRUE(n0);
  EXPECT_TRUE(matches_from(got, *n0, got.size()));

  // Uncompressed, the line shows the wire rate without a ratio.
  r = ctl({"rx", "-s", unix_, "--driver-args", sim_args(), "--rate", "1M",
           "--format", "cu8", "--nsamples", "5000", "-o", "-"});
  ASSERT_EQ(r.status, 0) << r.err;
  EXPECT_EQ(r.out.size(), 10000u);
  EXPECT_NE(r.err.find(" Mbps]"), std::string::npos) << r.err;
  EXPECT_EQ(r.err.find("ratio"), std::string::npos) << r.err;

  r = ctl({"rx", "-s", unix_, "--driver-args", sim_args(), "--compress",
           "brotli", "-o", "-"});
  EXPECT_EQ(r.status, 2) << r.err;
}

TEST_F(CtlTest, RxSquelchedAndCompressed) {
  const auto args = {"--setting", "signal=adsb", "--setting",
                     "adsb_interval_us=2000"};
  std::vector<std::string> base{
      "rx",     "-s", unix_,      "--driver-args", sim_args(),
      "--rate", "1M", "--format", "cs16",          "--nsamples",
      "200000", "-o", "-"};
  base.insert(base.end(), args.begin(), args.end());
  auto plain = base;
  plain.insert(plain.end(), {"--compress", "zstd"});
  auto r = ctl(plain);
  ASSERT_EQ(r.status, 0) << r.err;
  const auto plain_out = r.out;
  EXPECT_EQ(r.err.find(", open "), std::string::npos) << r.err;
  auto squelched = base;
  squelched.insert(squelched.end(),
                   {"--compress", "zstd", "--squelch", "-20", "--squelch-alpha",
                    "0.2", "--squelch-hold", "10u"});
  r = ctl(squelched);
  ASSERT_EQ(r.status, 0) << r.err;
  ASSERT_EQ(r.out.size(), plain_out.size());
  const auto *s = reinterpret_cast<const int16_t *>(r.out.data());
  size_t closed = 0;
  for (size_t i = 0; i < r.out.size() / 4; ++i) {
    closed += s[2 * i] == 0 && s[2 * i + 1] == 0;
  }
  EXPECT_GT(closed, 150000u);
  EXPECT_LT(closed, 199000u);
  const auto open = r.err.rfind(", open ");
  ASSERT_NE(open, std::string::npos) << r.err;
  const double pct = std::stod(r.err.substr(open + 7));
  EXPECT_NEAR(pct, 100.0 * (200000.0 - closed) / 200000.0, 1.0) << r.err;
}

TEST_F(CtlTest, RxAutoSquelchShowsTheFloor) {
  // Stream stats, and so the floor, reach rx with the server's status.
  server_.reset();
  server_ =
      start_server(dir_ / "run/sdrstream.sock", std::chrono::milliseconds(100));
  unix_ = server_->addresses()[1];
  auto r = ctl({"rx",
                "-s",
                unix_,
                "--driver-args",
                sim_args(),
                "--rate",
                "1M",
                "--format",
                "cs16",
                "--nsamples",
                "1500000",
                "--setting",
                "signal=adsb",
                "--setting",
                "adsb_interval_us=2000",
                "--compress",
                "zstd",
                "--squelch-auto",
                "-o",
                "-"});
  ASSERT_EQ(r.status, 0) << r.err;
  ASSERT_EQ(r.out.size(), 1500000u * 4);
  // Open while the floor is learnt, then for the frames alone.
  const auto *s = reinterpret_cast<const int16_t *>(r.out.data());
  size_t closed = 0, open_early = 0;
  for (size_t i = 0; i < 1500000; ++i) {
    const bool shut = s[2 * i] == 0 && s[2 * i + 1] == 0;
    if (i < 500000) {
      open_early += !shut;
    } else {
      closed += shut;
    }
  }
  EXPECT_GT(open_early, 499000u);
  EXPECT_GT(closed, 900000u);
  EXPECT_LT(closed, 990000u);
  const auto floor = r.err.rfind(", floor ");
  ASSERT_NE(floor, std::string::npos) << r.err;
  const double db = std::stod(r.err.substr(floor + 8));
  EXPECT_GT(db, -50.0) << r.err;
  EXPECT_LT(db, -35.0) << r.err;
  EXPECT_NE(r.err.find(" dBFS"), std::string::npos) << r.err;
}

TEST_F(CtlTest, RxTimedStart) {
  const auto base = dir_ / "timed";
  const int64_t before = sdrstream::host_now_ns();
  auto r = ctl({"rx", "-s", unix_, "--driver-args", sim_args(), "--rate", "1M",
                "--format", "cs16", "--nsamples", "50000", "--start-at", "+0.5",
                "-o", base.string(), "-q"});
  ASSERT_EQ(r.status, 0) << r.err;
  EXPECT_TRUE(r.err.empty()) << r.err;
  sigmf::Reader rec(base);
  EXPECT_EQ(rec.samples(), 50000u);
  const auto &caps = rec.metadata().captures;
  ASSERT_EQ(caps.size(), 1u);
  ASSERT_TRUE(caps[0].datetime_ns);
  EXPECT_GT(*caps[0].datetime_ns, before + 450000000LL);
  EXPECT_LT(*caps[0].datetime_ns, before + 900000000LL);
  // The first sample is the one at the start time on the device clock: half
  // a second after the radio opened, give or take the command's latency.
  const auto got = read_cs16(rec);
  const auto n0 = find_index(got, static_cast<int64_t>(2 * kRate));
  ASSERT_TRUE(n0);
  EXPECT_GE(*n0, static_cast<int64_t>(0.5 * kRate));
  EXPECT_LT(*n0, static_cast<int64_t>(0.9 * kRate));
  EXPECT_TRUE(matches_from(got, *n0, got.size()));

  // The progress line waits for the first sample, then counts from it.
  r = ctl({"rx", "-s", unix_, "--driver-args", sim_args(), "--rate", "1M",
           "--format", "cs16", "--nsamples", "50000", "--start-at", "+2", "-o",
           (dir_ / "progress").string()});
  ASSERT_EQ(r.status, 0) << r.err;
  EXPECT_NE(r.err.find("0/50.00k samples [00:01<00:00, waiting"),
            std::string::npos)
      << r.err;
  EXPECT_NE(r.err.find("100%"), std::string::npos) << r.err;
  EXPECT_EQ(r.err.find("G samples/s"), std::string::npos) << r.err;

  r = ctl({"rx", "-s", unix_, "--driver-args", sim_args(), "--rate", "1M",
           "--nsamples", "1000", "--start-at",
           std::to_string(static_cast<double>(sdrstream::host_now_ns()) / 1e9 +
                          0.3),
           "-o", (dir_ / "abs").string(), "-q"});
  ASSERT_EQ(r.status, 0) << r.err;
  EXPECT_EQ(sigmf::Reader(dir_ / "abs").samples(), 1000u);
}

TEST_F(CtlTest, RxAnnotatesOverflowsAndRetunes) {
  const auto base = dir_ / "ovf";
  CtlResult r;
  std::thread t([&] {
    r = ctl({"rx", "-s", unix_, "-r", "ovf", "--driver-args",
             sim_args(",overflow_every=40"), "--freq", "100M", "--rate", "1M",
             "--format", "cs8", "--duration", "1", "-o", base.string(), "-q"});
  });
  ASSERT_TRUE(wait_radios(1));
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  const auto tune = ctl({"-s", unix_, "tune", "-r", "ovf", "101M"});
  EXPECT_EQ(tune.status, 0) << tune.err;
  t.join();
  ASSERT_EQ(r.status, 0) << r.err;
  sigmf::Reader rec(base);
  const auto &m = rec.metadata();
  EXPECT_EQ(m.global.datatype, "ci8");
  EXPECT_EQ(rec.samples(), 1000000u);
  ASSERT_FALSE(m.annotations.empty());
  size_t overflows = 0;
  for (const auto &a : m.annotations) {
    overflows += a.label == "overflow";
    EXPECT_EQ(a.generator, "sdrstreamctl");
  }
  EXPECT_GE(overflows, 1u);
  // Each overflow skips samples on the device clock, so a capture follows
  // it, and the retune adds one at the new frequency.
  EXPECT_GT(m.captures.size(), overflows);
  bool retuned = false;
  for (const auto &c : m.captures) {
    retuned |= c.frequency == 101e6;
    EXPECT_TRUE(c.datetime_ns);
  }
  EXPECT_TRUE(retuned);
  EXPECT_EQ(m.captures.front().frequency, 100e6);
}

TEST_F(CtlTest, RxRawStdoutAndTransports) {
  auto r = ctl({"rx", "-s", unix_, "--driver-args", sim_args(), "--format",
                "cu8", "--nsamples", "5000", "--raw", "-o",
                (dir_ / "raw.cu8").string(), "-q"});
  ASSERT_EQ(r.status, 0) << r.err;
  EXPECT_EQ(fs::file_size(dir_ / "raw.cu8"), 10000u);

  r = ctl({"rx", "-s", unix_, "--driver-args", sim_args(), "--format", "cu8",
           "--nsamples", "5000", "-o", "-", "-q"});
  ASSERT_EQ(r.status, 0) << r.err;
  EXPECT_EQ(r.out.size(), 10000u);

  // Over TCP, with the data endpoint on the server's host.
  r = ctl({"rx", "-s", tcp_, "--driver-args", sim_args(), "--format", "cs16",
           "--nsamples", "5000", "--data", "tcp://127.0.0.1:0", "-o",
           (dir_ / "tcp").string(), "-q"});
  ASSERT_EQ(r.status, 0) << r.err;
  EXPECT_EQ(sigmf::Reader(dir_ / "tcp").samples(), 5000u);

  r = ctl({"rx", "-s", tcp_, "--driver-args", sim_args(), "--format", "cf32",
           "--nsamples", "5000", "--socket", "pub", "--no-tags", "-o",
           (dir_ / "pub").string(), "-q"});
  ASSERT_EQ(r.status, 0) << r.err;
  sigmf::Reader pub(dir_ / "pub");
  EXPECT_EQ(pub.samples(), 5000u);
  ASSERT_EQ(pub.metadata().captures.size(), 1u);

  // Two channels interleaved.
  r = ctl({"rx", "-s", unix_, "--driver-args", sim_args(), "--channels", "0,1",
           "--rate", "1M", "--format", "cs16", "--duration", "0.01", "-o",
           (dir_ / "two").string(), "-q"});
  ASSERT_EQ(r.status, 0) << r.err;
  sigmf::Reader two(dir_ / "two");
  EXPECT_EQ(two.metadata().global.num_channels, 2u);
  EXPECT_EQ(two.samples(), 10000u);
  EXPECT_TRUE(wait_radios(0));
}

TEST_F(CtlTest, RxInterrupted) {
  const auto base = dir_ / "int";
  CtlResult r;
  std::thread t([&] {
    r = ctl({"rx", "-s", unix_, "--driver-args", sim_args(), "--rate", "1M",
             "-o", base.string()});
  });
  ASSERT_TRUE(wait_radios(1));
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  sdrstream::ctl::request_stop();
  t.join();
  EXPECT_EQ(r.status, 0) << r.err;
  EXPECT_NE(r.err.find(" samples ["), std::string::npos) << r.err;
  sigmf::Reader rec(base);
  EXPECT_GT(rec.samples(), 0u);
  EXPECT_EQ(rec.metadata().global.datatype, "cf32_le");
  EXPECT_TRUE(wait_radios(0));
}

TEST_F(CtlTest, RxErrors) {
  const auto out = (dir_ / "x").string();
  auto r =
      ctl({"rx", "-s", unix_, "--duration", "1", "--nsamples", "5", "-o", out});
  EXPECT_EQ(r.status, 2);
  EXPECT_NE(r.err.find("exclusive"), std::string::npos);
  r = ctl({"rx", "-s", unix_, "--raw", "-o", "-"});
  EXPECT_EQ(r.status, 2);
  r = ctl({"rx", "-s", unix_, "--format", "f64", "-o", out});
  EXPECT_EQ(r.status, 2);
  r = ctl({"rx", "-s", unix_, "--socket", "dealer", "-o", out});
  EXPECT_EQ(r.status, 2);
  r = ctl(
      {"rx", "-s", unix_, "--driver-args", "driver=nonexistent", "-o", out});
  EXPECT_EQ(r.status, 1);
  EXPECT_NE(r.err.find("radio open"), std::string::npos) << r.err;
  r = ctl({"rx", "-s", unix_, "--driver-args", sim_args(), "--channels", "7",
           "--nsamples", "5", "-o", out});
  EXPECT_EQ(r.status, 1);
  r = ctl({"rx", "-s", unix_, "--driver-args", sim_args(), "--nsamples", "5",
           "-o", (dir_ / "no/such/dir/x").string()});
  EXPECT_EQ(r.status, 1);
  EXPECT_NE(r.err.find("cannot create"), std::string::npos) << r.err;
  r = ctl({"rx", "-s", unix_, "--driver-args", sim_args(), "--nsamples", "5"});
  EXPECT_NE(r.status, 0);
  EXPECT_TRUE(wait_radios(0));
}

TEST_F(CtlTest, RxPipeToAReaderThatExits) {
  const std::string bin = SDRSTREAMCTL_BIN;
  const auto status = dir_ / "status";
  const auto out = dir_ / "out";
  const std::string cmd =
      "(" + bin + " rx -s " + unix_ + " --driver-args " + sim_args() +
      " --rate 2.4M --format cu8 -o - -q; echo $? > " + status.string() +
      ") | head -c 100000 > " + out.string();
  ASSERT_EQ(std::system(cmd.c_str()), 0);
  EXPECT_EQ(fs::file_size(out), 100000u);
  EXPECT_EQ(slurp(status), "0\n");
  EXPECT_TRUE(wait_radios(0));
}

// rx options for a retried cs16 recording of n samples.
std::vector<std::string> retry_args(const std::string &server,
                                    const std::string &args, uint64_t n,
                                    const std::string &output) {
  return {"rx",
          "-s",
          server,
          "--driver-args",
          args,
          "--rate",
          "1M",
          "--format",
          "cs16",
          "--nsamples",
          std::to_string(n),
          "--retry",
          "forever",
          "--retry-delay",
          "0.1",
          "--retry-max-delay",
          "0.5",
          "-o",
          output,
          "-q"};
}

TEST_F(CtlTest, RxRetryResumesAfterServerRestart) {
  const auto base = dir_ / "restart";
  CtlResult r;
  std::thread rx(
      [&] { r = ctl(retry_args(unix_, sim_args(), 2000000, base.string())); });
  ASSERT_TRUE(wait_size(fs::path(base.string() + ".sigmf-data"), 400000));
  server_->shutdown();
  server_.reset();
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  server_ = start_server(dir_ / "run/sdrstream.sock");
  rx.join();
  ASSERT_EQ(r.status, 0) << r.err;
  EXPECT_NE(r.err.find("rx: attempt 1 failed: session ended: "),
            std::string::npos)
      << r.err;
  sigmf::Reader rec(base);
  EXPECT_EQ(rec.samples(), 2000000u);
  EXPECT_GE(rec.metadata().captures.size(), 2u);
  const auto anns = annotations(base);
  ASSERT_FALSE(anns.empty());
  EXPECT_EQ(anns[0].first, "reconnect");
  EXPECT_NE(anns[0].second.find("session ended"), std::string::npos);
}

TEST_F(CtlTest, RxRetryResumesAfterTheRadioReturns) {
  for (const std::string vanish : {"error", "timeout"}) {
    const auto present = dir_ / ("present-" + vanish);
    std::ofstream(present) << "";
    const auto base = dir_ / ("vanish-" + vanish);
    auto args = retry_args(
        unix_, sim_args(",presence=" + present.string() + ",vanish=" + vanish),
        2000000, base.string());
    // Lost radios are reported at once; a stalled one after the timeout.
    args.insert(args.end(),
                {"--stall-timeout", vanish == "error" ? "30" : "1"});
    CtlResult r;
    std::thread rx([&] { r = ctl(args); });
    ASSERT_TRUE(wait_size(fs::path(base.string() + ".sigmf-data"), 400000));
    fs::remove(present);
    std::this_thread::sleep_for(std::chrono::milliseconds(2000));
    std::ofstream(present) << "";
    rx.join();
    ASSERT_EQ(r.status, 0) << r.err;
    sigmf::Reader rec(base);
    EXPECT_EQ(rec.samples(), 2000000u);
    std::vector<std::string> reconnects;
    for (const auto &[label, comment] : annotations(base)) {
      if (label == "reconnect") {
        reconnects.push_back(comment);
      }
    }
    ASSERT_FALSE(reconnects.empty()) << vanish;
    EXPECT_NE(reconnects[0].find(vanish == "error" ? "radio lost: CORRUPTION"
                                                   : "no samples for 1 s"),
              std::string::npos)
        << reconnects[0];
    // While the radio is away, opening it fails and is retried too.
    EXPECT_NE(r.err.find("radio open: "), std::string::npos) << r.err;
  }
}

TEST_F(CtlTest, RxRetryWaitsForTheServer) {
  const auto sock = dir_ / "late/sdrstream.sock";
  CtlResult r;
  std::thread rx([&] {
    r = ctl(retry_args("unix:" + sock.string(), sim_args(), 100000, "-"));
  });
  std::this_thread::sleep_for(std::chrono::milliseconds(800));
  auto late = start_server(sock);
  rx.join();
  ASSERT_EQ(r.status, 0) << r.err;
  EXPECT_EQ(r.out.size(), 100000u * 4);
  EXPECT_NE(r.err.find("rx: attempt 1 failed: radio open: CANCELLED: "
                       "session ended: UNAVAILABLE: "),
            std::string::npos)
      << r.err;

  // A bounded number of retries, then the last error.
  r = ctl({"rx", "-s", "unix:" + (dir_ / "none.sock").string(), "--rate", "1M",
           "--nsamples", "10", "-o", "-", "--retry", "2", "--retry-delay",
           "0.05"});
  EXPECT_EQ(r.status, 1);
  EXPECT_NE(r.err.find("rx: attempt 2 failed"), std::string::npos) << r.err;
  EXPECT_EQ(r.err.find("rx: attempt 3 failed"), std::string::npos) << r.err;
  EXPECT_NE(r.err.find("\nerror: radio open: "), std::string::npos) << r.err;

  // Requests the server rejects as invalid are not retried.
  r = ctl({"rx", "-s", unix_, "--driver-args", sim_args(), "--rate", "1M",
           "--channels", "9", "--nsamples", "10", "-o", "-", "--retry",
           "forever"});
  EXPECT_EQ(r.status, 1);
  EXPECT_EQ(r.err.find("retrying"), std::string::npos) << r.err;
  EXPECT_EQ(ctl({"rx", "-s", unix_, "-o", "-", "--retry", "often"}).status, 2);
}

} // namespace
