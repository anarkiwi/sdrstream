#include "sdrstream/common/log.hpp"
#include "sdrstreamd/device.hpp"
#include "sdrstreamd/enumerate.hpp"
#include "sdrstreamd/server.hpp"
#include "sdrstreamd/vendor.hpp"

#include <gtest/gtest.h>
#include <spdlog/spdlog.h>

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

namespace fs = std::filesystem;
namespace v1 = sdrstream::v1;

namespace {

fs::path temp_dir(const std::string &name) {
  auto dir = fs::temp_directory_path() /
             ("sdrstream-" + name + "-" + std::to_string(getpid()));
  fs::remove_all(dir);
  fs::create_directories(dir);
  return dir;
}

TEST(Vendor, DetectsAndApplies) {
  const auto dir = temp_dir("vendor");
  fs::create_directories(dir / "uhd/images");
  fs::create_directories(dir / "soapy");
  setenv("SOAPY_SDR_PLUGIN_PATH", "/existing", 1);
  const auto st = sdrstreamd::detect_vendor(dir.string());
  EXPECT_EQ(st.root(), dir.string());
  EXPECT_EQ(st.found().at("uhd_images"), (dir / "uhd/images").string());
  EXPECT_EQ(st.found().count("bladerf"), 0u);
  sdrstreamd::apply_vendor(st);
  EXPECT_EQ(std::string(getenv("UHD_IMAGES_DIR")),
            (dir / "uhd/images").string());
  EXPECT_EQ(std::string(getenv("SOAPY_SDR_PLUGIN_PATH")),
            "/existing:" + (dir / "soapy").string());

  fs::create_directories(dir / "bladerf");
  unsetenv("SOAPY_SDR_PLUGIN_PATH");
  const auto all = sdrstreamd::detect_vendor(dir.string());
  sdrstreamd::apply_vendor(all);
  EXPECT_EQ(std::string(getenv("BLADERF_SEARCH_DIR")),
            (dir / "bladerf").string());
  EXPECT_EQ(std::string(getenv("SOAPY_SDR_PLUGIN_PATH")),
            (dir / "soapy").string());
  fs::remove_all(dir);
}

TEST(Vendor, MissingOrUnset) {
  EXPECT_TRUE(sdrstreamd::detect_vendor("").found().empty());
  EXPECT_TRUE(
      sdrstreamd::detect_vendor("/nonexistent/sdrstream").found().empty());
}

TEST(Logging, Levels) {
  EXPECT_NO_THROW(sdrstream::setup_logging("debug"));
  EXPECT_EQ(spdlog::get_level(), spdlog::level::debug);
  EXPECT_NO_THROW(sdrstream::setup_logging("off"));
  EXPECT_EQ(spdlog::get_level(), spdlog::level::off);
  EXPECT_THROW(sdrstream::setup_logging("loud"), std::invalid_argument);
  sdrstream::setup_logging("warn");
}

TEST(Backends, RegistryAndDefaults) {
  EXPECT_TRUE(sdrstreamd::default_backends().has(v1::SOAPY));
  EXPECT_TRUE(sdrstreamd::default_backends().has(v1::UHD));
  sdrstreamd::BackendRegistry reg;
  EXPECT_FALSE(reg.has(v1::SOAPY));
  v1::RadioOpen open;
  open.set_backend(v1::UHD);
  try {
    reg.open(open);
    FAIL();
  } catch (const sdrstreamd::CommandError &e) {
    EXPECT_EQ(e.code(), v1::Error::UNSUPPORTED);
    EXPECT_STREQ(e.what(), "backend UHD is not available");
  }
  reg.add(v1::BACKEND_UNSPECIFIED, [](const v1::RadioOpen &) {
    return std::unique_ptr<sdrstreamd::Device>();
  });
  EXPECT_TRUE(reg.has(v1::SOAPY));
  open.set_backend(v1::SOAPY);
  try {
    reg.open(open);
    FAIL();
  } catch (const sdrstreamd::CommandError &e) {
    EXPECT_EQ(e.code(), v1::Error::DRIVER_ERROR);
  }
}

TEST(Enumerate, UhdUsbOnly) {
  v1::EnumerateRequest req;
  req.set_backend(v1::UHD);
  req.set_filter("type=b200,serial=sdrstream-none");
  EXPECT_EQ(sdrstreamd::enumerate_devices(req).devices_size(), 0);
}

TEST(UnixSocket, Prepare) {
  const auto dir = temp_dir("sock");
  const auto path = (dir / "sub/dir/s.sock").string();
  sdrstreamd::prepare_unix_socket(path);
  EXPECT_TRUE(fs::is_directory(dir / "sub/dir"));
  const int fd = socket(AF_UNIX, SOCK_STREAM, 0);
  sockaddr_un addr{};
  addr.sun_family = AF_UNIX;
  std::snprintf(addr.sun_path, sizeof(addr.sun_path), "%s", path.c_str());
  ASSERT_EQ(bind(fd, reinterpret_cast<sockaddr *>(&addr), sizeof(addr)), 0);
  close(fd);
  ASSERT_TRUE(fs::exists(path));
  sdrstreamd::prepare_unix_socket(path);
  EXPECT_FALSE(fs::exists(path));
  std::ofstream(dir / "file") << "x";
  EXPECT_THROW(sdrstreamd::prepare_unix_socket((dir / "file").string()),
               std::runtime_error);
  fs::remove_all(dir);
}

} // namespace
