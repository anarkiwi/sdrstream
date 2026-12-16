#include "sdrstreamd/vendor.hpp"

#include <spdlog/spdlog.h>

#include <cstdlib>
#include <filesystem>

namespace sdrstreamd {

namespace fs = std::filesystem;

v1::VendorStatus detect_vendor(const std::string &root) {
  v1::VendorStatus status;
  status.set_root(root);
  if (root.empty()) {
    return status;
  }
  std::error_code ec;
  if (!fs::is_directory(root, ec)) {
    spdlog::warn("vendor directory {} does not exist", root);
    return status;
  }
  const std::pair<const char *, const char *> wanted[] = {
      {"uhd_images", "uhd/images"},
      {"bladerf", "bladerf"},
      {"soapy_modules", "soapy"},
  };
  for (const auto &[what, rel] : wanted) {
    const auto path = fs::path(root) / rel;
    if (fs::is_directory(path, ec)) {
      (*status.mutable_found())[what] = path.string();
      spdlog::info("vendor: {} at {}", what, path.string());
    }
  }
  return status;
}

void apply_vendor(const v1::VendorStatus &vendor) {
  const auto &found = vendor.found();
  if (auto it = found.find("uhd_images"); it != found.end()) {
    setenv("UHD_IMAGES_DIR", it->second.c_str(), 1);
  }
  if (auto it = found.find("bladerf"); it != found.end()) {
    setenv("BLADERF_SEARCH_DIR", it->second.c_str(), 1);
  }
  if (auto it = found.find("soapy_modules"); it != found.end()) {
    const char *old = std::getenv("SOAPY_SDR_PLUGIN_PATH");
    std::string path = old && *old ? std::string(old) + ":" : std::string();
    path += it->second;
    setenv("SOAPY_SDR_PLUGIN_PATH", path.c_str(), 1);
  }
}

} // namespace sdrstreamd
