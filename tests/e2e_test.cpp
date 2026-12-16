#include "ctl.hpp"
#include "fake_device.hpp"
#include "sdrstream/client.hpp"
#include "sdrstreamd/server.hpp"
#include "test_util.hpp"

#include <grpcpp/grpcpp.h>
#include <gtest/gtest.h>

#include <csignal>
#include <fcntl.h>
#include <filesystem>
#include <fstream>
#include <grp.h>
#include <sstream>
#include <sys/stat.h>
#include <sys/wait.h>
#include <thread>
#include <unistd.h>

namespace fs = std::filesystem;
using namespace sdrstream::test;
using sdrstream::Client;

namespace {

fs::path temp_dir(const std::string &name) {
  auto dir = fs::temp_directory_path() /
             ("sdrstream-" + name + "-" + std::to_string(getpid()));
  fs::remove_all(dir);
  fs::create_directories(dir);
  return dir;
}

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

// Run a shell command; returns its exit status and stdout.
std::pair<int, std::string> shell(const std::string &cmd) {
  FILE *p = popen(cmd.c_str(), "r");
  std::string out;
  char buf[4096];
  size_t n = 0;
  while ((n = fread(buf, 1, sizeof(buf), p)) > 0) {
    out.append(buf, n);
  }
  const int status = pclose(p);
  return {WIFEXITED(status) ? WEXITSTATUS(status) : -1, out};
}

class E2E : public ::testing::Test {
protected:
  void SetUp() override {
    dir_ = temp_dir("e2e");
    sdrstreamd::ServerOptions o;
    o.listen = {"127.0.0.1:0"};
    o.unix_sockets = {(dir_ / "run/sdrstream.sock").string()};
    o.core.backends = fake_backends(fake_);
    o.core.status_interval = std::chrono::milliseconds(0);
    server_ = std::make_unique<sdrstreamd::Server>(std::move(o));
    server_->start();
    ASSERT_EQ(server_->addresses().size(), 2u);
    tcp_ = server_->addresses()[0];
    unix_ = server_->addresses()[1];
  }
  void TearDown() override {
    server_.reset();
    fs::remove_all(dir_);
  }

  void wait_no_radios(Client &client) {
    for (int i = 0; i < 500 && client.status().radios_size() > 0; ++i) {
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
  }

  fs::path dir_;
  std::shared_ptr<FakeShared> fake_ = std::make_shared<FakeShared>();
  std::unique_ptr<sdrstreamd::Server> server_;
  std::string tcp_;
  std::string unix_;
};

TEST_F(E2E, SessionsOverTcpAndUnix) {
  const auto path = unix_.substr(5);
  EXPECT_NE(tcp_.find("127.0.0.1:"), std::string::npos);
  EXPECT_EQ(tcp_.find(":0"), std::string::npos);
  int n = 0;
  for (const auto &target : {tcp_, "unix:" + path, "unix://" + path}) {
    SCOPED_TRACE(target);
    Client client(target);
    EXPECT_EQ(client.target(), target);
    Collector notices;
    auto session = client.session(notices.notice_sink());
    const auto radio = "r" + std::to_string(n++);
    auto open = session->call(
        R("radio_open: {radio_id: " + radio + ", channels: [{freq: 1e9}]}"),
        kWait);
    ASSERT_TRUE(open.has_configure()) << open.DebugString();
    EXPECT_EQ(open.request_id(), 1u);
    auto tune = session->send(R("tune: {radio_id: " + radio + ", freq: 2e9}"));
    auto barrier = session->send(R("barrier: {radio_id: " + radio + "}"));
    EXPECT_TRUE(tune.get().has_tune());
    EXPECT_EQ(barrier.get().barrier().reached(), v1::Barrier::ISSUED);
    EXPECT_TRUE(notices.notice([](const auto &n) { return n.has_vendor(); }));
    const auto st = client.status();
    EXPECT_EQ(st.listen_size(), 2);
    ASSERT_EQ(st.radios_size(), 1);
    EXPECT_EQ(st.radios(0).radio_id(), radio);
    session->close();
    EXPECT_TRUE(session->closed());
    wait_no_radios(client);
    EXPECT_EQ(client.status().radios_size(), 0);
    EXPECT_TRUE(fake_->called(radio + " close"));
  }
}

TEST_F(E2E, ClientIdsAndErrors) {
  Client client(unix_);
  auto session = client.session();
  auto missing = session->call(R("radio_info: {radio_id: x}"), kWait);
  EXPECT_EQ(missing.error().code(), v1::Error::NOT_FOUND);
  session->call(R("radio_open: {radio_id: x}"), kWait);
  auto pending = session->send(R("id: 9\nat: {clock: HOST, rel_ns: 60e9}\n"
                                 "tune: {radio_id: x}"));
  EXPECT_THROW(session->send(R("id: 9\nlist_pending: {}")),
               std::invalid_argument);
  EXPECT_THROW(session->call(R("sequence: {forever: true, steps: [{at: "
                               "{clock: HOST, rel_ns: 1e7}, get_time: "
                               "{radio_id: x}}]}"),
                             std::chrono::milliseconds(30)),
               sdrstream::RpcError);
  session->close(std::chrono::milliseconds(50));
  EXPECT_TRUE(session->closed());
  const auto r = pending.get();
  EXPECT_EQ(r.error().code(), v1::Error::CANCELLED);
  const auto late = session->send(R("list_pending: {}")).get();
  EXPECT_EQ(late.error().code(), v1::Error::CANCELLED);
}

TEST_F(E2E, NoticesAndWatch) {
  Client client(tcp_);
  Collector watched;
  v1::WatchRequest req;
  req.add_radio_ids("w");
  auto watch = client.watch(req, [&](const v1::Event &ev) { watched.add(ev); });
  ASSERT_TRUE(watched.notice([](const auto &n) { return n.has_vendor(); }));
  Collector notices;
  auto session = client.session();
  session->on_notice(notices.notice_sink());
  session->call(R("radio_open: {radio_id: w}"), kWait);
  session->call(R("set_channels: {radio_id: w, channels: [0, 1]}"), kWait);
  auto reopened = [](const v1::Notice &n) {
    return n.has_streamer_reopened() &&
           n.streamer_reopened().channels_size() == 2;
  };
  EXPECT_TRUE(watched.notice(reopened));
  EXPECT_TRUE(notices.notice(reopened));
  EXPECT_FALSE(watch->wait_for(std::chrono::milliseconds(0)));
  watch->stop();
  EXPECT_TRUE(watch->wait_for(std::chrono::milliseconds(0)));
}

TEST_F(E2E, ShutdownEndsStreams) {
  Client client(unix_);
  auto session = client.session();
  session->call(R("radio_open: {radio_id: x, lifetime: PERSISTENT}"), kWait);
  auto pending =
      session->send(R("at: {clock: HOST, rel_ns: 60e9}\ntune: {radio_id: x}"));
  auto watch = client.watch({}, [](const v1::Event &) {});
  server_->shutdown();
  EXPECT_EQ(pending.get().error().code(), v1::Error::CANCELLED);
  EXPECT_TRUE(watch->wait_for(kWait));
  EXPECT_TRUE(fake_->called("x close"));
  EXPECT_FALSE(fs::exists(unix_.substr(5)));
}

TEST_F(E2E, Enumerate) {
  Client client(tcp_);
  v1::EnumerateRequest req;
  req.set_backend(v1::SOAPY);
  req.set_filter("driver=sdrstream_sim,serial=e2e");
  const auto reply = client.enumerate(req);
  ASSERT_EQ(reply.devices_size(), 1);
  EXPECT_EQ(reply.devices(0).backend(), v1::SOAPY);
  EXPECT_EQ(reply.devices(0).args().at("serial"), "e2e");
}

TEST(Client, Unreachable) {
  Client client("unix:/nonexistent/sdrstream.sock");
  EXPECT_THROW(client.status(std::chrono::milliseconds(200)),
               sdrstream::RpcError);
  EXPECT_THROW(client.enumerate({}, std::chrono::milliseconds(200)),
               sdrstream::RpcError);
  try {
    client.status(std::chrono::milliseconds(200));
  } catch (const sdrstream::RpcError &e) {
    EXPECT_EQ(e.code(), static_cast<int>(grpc::StatusCode::UNAVAILABLE));
    EXPECT_EQ(std::string(e.what()).rfind("UNAVAILABLE: ", 0), 0u) << e.what();
  }
  auto session = client.session();
  const auto r = session->send(R("list_pending: {}")).get();
  EXPECT_EQ(r.error().code(), v1::Error::CANCELLED);
  // The session's reply carries the real failure, not a generic one.
  EXPECT_EQ(r.error().message().rfind("session ended: UNAVAILABLE: ", 0), 0u)
      << r.error().message();
  EXPECT_NE(r.error().message().find("No such file"), std::string::npos)
      << r.error().message();
  EXPECT_TRUE(session->closed());
  const auto again = session->send(R("list_pending: {}")).get();
  EXPECT_EQ(again.error().message(), r.error().message());
}

// Run sdrstreamctl in a child process as another user (nobody) when root,
// else as this user; returns its exit status and stderr.
std::pair<int, std::string> ctl_as_other(const std::vector<std::string> &args,
                                         const fs::path &err_file) {
  std::vector<const char *> argv{SDRSTREAMCTL_BIN};
  for (const auto &a : args) {
    argv.push_back(a.c_str());
  }
  argv.push_back(nullptr);
  const pid_t pid = fork();
  if (pid == 0) {
    const int fd = open(err_file.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0666);
    dup2(fd, STDERR_FILENO);
    const int null = open("/dev/null", O_WRONLY);
    dup2(null, STDOUT_FILENO);
    if (geteuid() == 0 && (setgroups(0, nullptr) != 0 || setgid(65534) != 0 ||
                           setuid(65534) != 0)) {
      _exit(126);
    }
    execv(SDRSTREAMCTL_BIN, const_cast<char *const *>(argv.data()));
    _exit(127);
  }
  int status = 0;
  waitpid(pid, &status, 0);
  std::ifstream in(err_file);
  std::stringstream err;
  err << in.rdbuf();
  return {WIFEXITED(status) ? WEXITSTATUS(status) : -1, err.str()};
}

TEST(Server, UnixSocketAccess) {
  const auto dir = temp_dir("access");
  fs::permissions(dir, fs::perms(0755));
  const auto sock = dir / "run/sdrstream.sock";
  sdrstreamd::ServerOptions o;
  o.unix_sockets = {sock.string()};
  o.unix_mode = 0666;
  o.unix_group = getgid();
  o.core.status_interval = std::chrono::milliseconds(0);
  sdrstreamd::Server server(std::move(o));
  server.start();
  struct stat st{};
  ASSERT_EQ(stat(sock.c_str(), &st), 0);
  EXPECT_TRUE(S_ISSOCK(st.st_mode));
  EXPECT_EQ(st.st_mode & 07777, 0666u);
  EXPECT_EQ(st.st_gid, getgid());
  ASSERT_EQ(stat((dir / "run").c_str(), &st), 0);
  EXPECT_EQ(st.st_mode & 07777, 0755u);

  const std::vector<std::string> args{"-s", "unix:" + sock.string(), "status"};
  auto [status, err] = ctl_as_other(args, dir / "allowed.err");
  EXPECT_EQ(status, 0) << err;
  // Samples come over an ipc:// endpoint beside the socket, with its mode.
  std::tie(status, err) =
      ctl_as_other({"-s", "unix:" + sock.string(), "rx", "--driver-args",
                    "driver=sdrstream_sim,serial=access", "--rate", "1M",
                    "--nsamples", "100000", "--timeout", "5", "-o", "-", "-q"},
                   dir / "rx.err");
  EXPECT_EQ(status, 0) << err;

  // Root owns the socket in the denied case and the client runs as nobody;
  // otherwise this user is the owner and only mode 0 keeps it out.
  const mode_t denied = geteuid() == 0 ? 0660 : 0;
  sdrstreamd::set_unix_socket_access(sock.string(), denied, std::nullopt);
  std::tie(status, err) = ctl_as_other(args, dir / "denied.err");
  EXPECT_EQ(status, 1);
  EXPECT_NE(err.find("UNAVAILABLE: "), std::string::npos) << err;
  EXPECT_NE(err.find("Permission denied"), std::string::npos) << err;
  std::tie(status, err) = ctl_as_other(
      {"-s", "unix:" + sock.string(), "pending", "list"}, dir / "session.err");
  EXPECT_EQ(status, 1);
  EXPECT_NE(err.find("session ended: UNAVAILABLE: "), std::string::npos) << err;
  EXPECT_NE(err.find("Permission denied"), std::string::npos) << err;
  server.shutdown();
  fs::remove_all(dir);
}

TEST(Server, BadAddress) {
  sdrstreamd::ServerOptions o;
  o.listen = {"256.1.1.1:1"};
  sdrstreamd::Server server(std::move(o));
  EXPECT_THROW(server.start(), std::runtime_error);
  sdrstreamd::Server none{sdrstreamd::ServerOptions{}};
  EXPECT_THROW(none.start(), std::runtime_error);
}

TEST_F(E2E, CtlInProcess) {
  auto r = ctl({"-s", unix_, "status"});
  EXPECT_EQ(r.status, 0) << r.err;
  EXPECT_NE(r.out.find("version: "), std::string::npos);
  EXPECT_NE(r.out.find(tcp_), std::string::npos);

  const auto good = dir_ / "good.yaml";
  std::ofstream(good) << "- radio_open: {radio_id: c, lifetime: PERSISTENT}\n"
                         "- tune: {radio_id: c, freq: 1e6}\n"
                         "---\n"
                         "barrier: {radio_id: c, level: DEVICE}\n";
  r = ctl({"--server", tcp_, "call", good.string()});
  EXPECT_EQ(r.status, 0) << r.err;
  EXPECT_NE(r.out.find("configure:"), std::string::npos);
  EXPECT_NE(r.out.find("reached: ISSUED"), std::string::npos);

  const auto bad = dir_ / "bad.yaml";
  std::ofstream(bad) << "sequence: {continue_on_error: true, steps: [{tune: "
                        "{radio_id: missing}}]}\n";
  r = ctl({"-s", tcp_, "call", bad.string(), "--timeout", "5"});
  EXPECT_EQ(r.status, 1);
  EXPECT_NE(r.out.find("NOT_FOUND"), std::string::npos);

  const auto typo = dir_ / "typo.yaml";
  std::ofstream(typo) << "tune: {radio_id: c, frequency: 1}\n";
  r = ctl({"-s", tcp_, "call", typo.string()});
  EXPECT_EQ(r.status, 2);
  EXPECT_NE(r.err.find("tune.frequency: unknown field"), std::string::npos);

  r = ctl({"-s", tcp_, "call", (dir_ / "missing.yaml").string()});
  EXPECT_EQ(r.status, 1);
  EXPECT_NE(r.err.find("cannot read"), std::string::npos);

  r = ctl(
      {"-s", tcp_, "devices", "--filter", "driver=sdrstream_sim,serial=ctl"});
  EXPECT_EQ(r.status, 0) << r.err;
  EXPECT_NE(r.out.find("serial: ctl"), std::string::npos);

  r = ctl({"-s", "unix:/nonexistent.sock", "status"});
  EXPECT_EQ(r.status, 1);
  EXPECT_NE(r.err.find("error: unix:/nonexistent.sock: UNAVAILABLE: "),
            std::string::npos)
      << r.err;
  r = ctl({"-s", "unix:/nonexistent.sock", "pending", "list"});
  EXPECT_EQ(r.status, 1);
  EXPECT_NE(r.err.find("error: CANCELLED: session ended: UNAVAILABLE: "),
            std::string::npos)
      << r.err;

  r = ctl({"-s", tcp_, "devices", "--backend", "soapy", "--filter",
           "driver=sdrstream_sim,serial=ctl"});
  EXPECT_EQ(r.status, 0) << r.err;
  EXPECT_NE(r.out.find("serial: ctl"), std::string::npos);
  r = ctl({"-s", tcp_, "devices", "--backend", "usrp"});
  EXPECT_EQ(r.status, 2);

  r = ctl({"bogus"});
  EXPECT_NE(r.status, 0);
  r = ctl({"--help"});
  EXPECT_EQ(r.status, 0);
  EXPECT_NE(r.out.find("events"), std::string::npos);
}

TEST_F(E2E, CtlCallTimeoutAndInterrupt) {
  const auto slow = dir_ / "slow.yaml";
  std::ofstream(slow) << "radio_open: {radio_id: s}\n---\nat: {clock: HOST, "
                         "rel_ns: 60e9}\ntune: {radio_id: s}\n";
  auto r = ctl({"-s", unix_, "call", slow.string(), "--timeout", "0.2"});
  EXPECT_EQ(r.status, 1);
  EXPECT_NE(r.err.find("timed out"), std::string::npos);

  sdrstream::ctl::reset_stop();
  std::thread stopper([] {
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    sdrstream::ctl::request_stop();
  });
  r = ctl({"-s", unix_, "call", slow.string()});
  stopper.join();
  EXPECT_EQ(r.status, 130);
  sdrstream::ctl::reset_stop();
}

TEST_F(E2E, CtlEvents) {
  sdrstream::ctl::reset_stop();
  SyncStream out, out2;
  std::ostringstream err;
  int status = -1;
  auto run_events = [&](const std::vector<std::string> &args, SyncStream &out) {
    return std::thread([&status, &out, &err, args] {
      std::vector<const char *> argv{"sdrstreamctl"};
      for (const auto &a : args) {
        argv.push_back(a.c_str());
      }
      status = sdrstream::ctl::run(static_cast<int>(argv.size()), argv.data(),
                                   out, err);
    });
  };
  const std::vector<std::string> args{"-s", unix_, "events", "--radio", "e"};
  auto events = run_events(args, out);
  ASSERT_TRUE(out.wait_for_text("vendor:"));
  Client client(unix_);
  auto session = client.session();
  session->call(R("radio_open: {radio_id: e}"), kWait);
  session->call(R("set_channels: {radio_id: e, channels: [3]}"), kWait);
  EXPECT_TRUE(out.wait_for_text("streamer_reopened"));
  sdrstream::ctl::request_stop();
  events.join();
  EXPECT_TRUE(sdrstream::ctl::stop_requested());
  sdrstream::ctl::reset_stop();
  EXPECT_EQ(status, 0) << err.str();

  const std::vector<std::string> all{"-s", unix_, "events"};
  auto ended = run_events(all, out2);
  ASSERT_TRUE(out2.wait_for_text("vendor:"));
  server_->shutdown();
  ended.join();
  EXPECT_EQ(status, 1);
  EXPECT_NE(err.str().find("event stream ended"), std::string::npos);
}

TEST_F(E2E, CtlBinary) {
  const std::string bin = SDRSTREAMCTL_BIN;
  auto [status, out] = shell(bin + " -s " + unix_ + " status");
  EXPECT_EQ(status, 0);
  EXPECT_NE(out.find("version: "), std::string::npos);
  const auto file = dir_ / "req.yaml";
  std::ofstream(file) << "list_pending: {}\n";
  std::tie(status, out) =
      shell(bin + " -s " + tcp_ + " call - < " + file.string());
  EXPECT_EQ(status, 0);
  EXPECT_NE(out.find("pending: {}"), std::string::npos) << out;
}

TEST(Daemon, ServesAndStopsOnSignal) {
  const auto dir = temp_dir("daemon");
  fs::create_directories(dir / "vendor/uhd/images");
  const auto sock = (dir / "d.sock").string();
  const pid_t pid = fork();
  ASSERT_GE(pid, 0);
  if (pid == 0) {
    const std::string vendor = (dir / "vendor").string();
    const std::string gid = std::to_string(getgid());
    execl(SDRSTREAMD_BIN, SDRSTREAMD_BIN, "--unix", sock.c_str(), "--vendor",
          vendor.c_str(), "--status-interval", "0.02", "--log-level", "debug",
          "--unix-mode", "0640", "--unix-group", gid.c_str(), nullptr);
    _exit(127);
  }
  Client client("unix:" + sock);
  v1::Status st;
  bool up = false;
  for (int i = 0; i < 200 && !up; ++i) {
    try {
      st = client.status(std::chrono::milliseconds(200));
      up = true;
    } catch (const sdrstream::RpcError &) {
      std::this_thread::sleep_for(std::chrono::milliseconds(20));
    }
  }
  ASSERT_TRUE(up);
  EXPECT_EQ(st.vendor().found().at("uhd_images"),
            (dir / "vendor/uhd/images").string());
  ASSERT_EQ(st.listen_size(), 1);
  EXPECT_EQ(st.listen(0), "unix:" + sock);
  struct stat sst{};
  ASSERT_EQ(stat(sock.c_str(), &sst), 0);
  EXPECT_EQ(sst.st_mode & 07777, 0640u);
  std::this_thread::sleep_for(std::chrono::milliseconds(50));
  kill(pid, SIGTERM);
  int status = 0;
  waitpid(pid, &status, 0);
  ASSERT_TRUE(WIFEXITED(status));
  EXPECT_EQ(WEXITSTATUS(status), 0);
  EXPECT_FALSE(fs::exists(sock));

  const std::string bin = SDRSTREAMD_BIN;
  EXPECT_EQ(shell(bin + " --log-level loud 2>/dev/null").first, 2);
  EXPECT_EQ(shell(bin + " --unix-mode 0999 2>/dev/null").first, 2);
  EXPECT_EQ(
      shell(bin + " --unix-group sdrstream-no-such-group 2>/dev/null").first,
      2);
  EXPECT_EQ(shell(bin + " --listen 256.0.0.1:1 2>/dev/null").first, 1);
  fs::remove_all(dir);
}

} // namespace
