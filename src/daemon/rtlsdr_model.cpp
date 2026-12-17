#include "sdrstreamd/rtlsdr_model.hpp"

#include <rtl-sdr.h>

#include <algorithm>
#include <array>
#include <cctype>
#include <charconv>

namespace sdrstreamd {

namespace {

const std::array<RtlModel, 1> &models() {
  static const std::array<RtlModel, 1> table = {{
      {"RTLSDRBlog", "Blog V4", "RTL-SDR Blog V4", 500e3, 1766e6},
  }};
  return table;
}

std::string lower(std::string s) {
  std::transform(s.begin(), s.end(), s.begin(),
                 [](unsigned char c) { return std::tolower(c); });
  return s;
}

std::optional<uint32_t> parse_index(const std::string &s) {
  uint32_t v = 0;
  const auto *end = s.data() + s.size();
  const auto [ptr, ec] = std::from_chars(s.data(), end, v);
  if (s.empty() || ec != std::errc() || ptr != end) {
    return std::nullopt;
  }
  return v;
}

} // namespace

std::optional<RtlModel> rtl_model(const UsbStrings &usb) {
  for (const auto &m : models()) {
    if (m.manufacturer == usb.manufacturer && m.product == usb.product) {
      return m;
    }
  }
  return std::nullopt;
}

std::optional<UsbStrings> librtlsdr_usb_strings(uint32_t index) {
  if (index >= rtlsdr_get_device_count()) {
    return std::nullopt;
  }
  std::array<char, 256> manufacturer{};
  std::array<char, 256> product{};
  std::array<char, 256> serial{};
  if (rtlsdr_get_device_usb_strings(index, manufacturer.data(), product.data(),
                                    serial.data()) != 0) {
    return std::nullopt;
  }
  return UsbStrings{manufacturer.data(), product.data(), serial.data()};
}

std::optional<UsbStrings>
rtl_usb_strings(const std::string &driver_key,
                const std::map<std::string, std::string> &hardware_info,
                const UsbStringsLookup &lookup) {
  if (lower(driver_key) != "rtlsdr") {
    return std::nullopt;
  }
  const auto get = [&](const char *key) {
    const auto it = hardware_info.find(key);
    return it == hardware_info.end() ? std::string() : it->second;
  };
  if (hardware_info.contains("manufacturer") ||
      hardware_info.contains("product")) {
    return UsbStrings{get("manufacturer"), get("product"), get("serial")};
  }
  const auto index = parse_index(get("index"));
  return index ? lookup(*index) : std::nullopt;
}

} // namespace sdrstreamd
