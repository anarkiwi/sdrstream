#pragma once

#include <cstdint>
#include <functional>
#include <map>
#include <optional>
#include <string>

namespace sdrstreamd {

// A dongle's USB string descriptors.
struct UsbStrings {
  std::string manufacturer;
  std::string product;
  std::string serial;
};

// An RTL-SDR model whose capabilities differ from what SoapyRTLSDR reports
// for its tuner.
struct RtlModel {
  std::string manufacturer;
  std::string product;
  std::string name;
  // Tunable RF range, Hz.
  double min_freq = 0;
  double max_freq = 0;
};

// The known model with these USB strings, matched exactly as librtlsdr
// matches them, if any.
std::optional<RtlModel> rtl_model(const UsbStrings &usb);

// Reads the USB strings of the librtlsdr device at an index.
using UsbStringsLookup = std::function<std::optional<UsbStrings>(uint32_t)>;

// librtlsdr's USB strings for the device at index, if it is present and
// can be opened.
std::optional<UsbStrings> librtlsdr_usb_strings(uint32_t index);

// The USB strings of a device opened through SoapySDR's rtlsdr driver (its
// driver key, case ignored): the manufacturer and product of its hardware
// info where it reports them, else looked up by its hardware info index.
// None for other drivers.
std::optional<UsbStrings>
rtl_usb_strings(const std::string &driver_key,
                const std::map<std::string, std::string> &hardware_info,
                const UsbStringsLookup &lookup);

} // namespace sdrstreamd
