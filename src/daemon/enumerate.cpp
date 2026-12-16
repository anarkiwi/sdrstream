#include "sdrstreamd/enumerate.hpp"

#include <SoapySDR/Device.hpp>
#include <spdlog/spdlog.h>
#include <uhd/device.hpp>

namespace sdrstreamd {

namespace {

void enumerate_soapy(const std::string &filter, v1::EnumerateReply &out) {
  for (const auto &kwargs : SoapySDR::Device::enumerate(filter)) {
    auto *d = out.add_devices();
    d->set_backend(v1::SOAPY);
    for (const auto &[k, v] : kwargs) {
      (*d->mutable_args())[k] = v;
    }
    if (auto it = kwargs.find("label"); it != kwargs.end()) {
      d->set_label(it->second);
    }
  }
}

void enumerate_uhd(const std::string &filter, v1::EnumerateReply &out) {
  for (const auto &addr : uhd::device::find(uhd::device_addr_t(filter))) {
    auto *d = out.add_devices();
    d->set_backend(v1::UHD);
    for (const auto &key : addr.keys()) {
      (*d->mutable_args())[key] = addr.get(key);
    }
    std::string label = addr.get("product", addr.get("type", "uhd"));
    if (addr.has_key("serial")) {
      label += " " + addr.get("serial");
    }
    d->set_label(label);
  }
}

} // namespace

v1::EnumerateReply enumerate_devices(const v1::EnumerateRequest &req) {
  v1::EnumerateReply out;
  const auto b = req.backend();
  if (b == v1::BACKEND_UNSPECIFIED || b == v1::SOAPY) {
    enumerate_soapy(req.filter(), out);
  }
  if (b == v1::BACKEND_UNSPECIFIED || b == v1::UHD) {
    enumerate_uhd(req.filter(), out);
  }
  spdlog::info("enumerate backend={} filter='{}': {} devices",
               v1::Backend_Name(b), req.filter(), out.devices_size());
  return out;
}

} // namespace sdrstreamd
