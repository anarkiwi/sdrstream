#include "sdrstreamd/device.hpp"
#include "sdrstreamd/soapy_device.hpp"
#include "sdrstreamd/uhd_device.hpp"

namespace sdrstreamd {

v1::Backend effective_backend(v1::Backend b) {
  return b == v1::BACKEND_UNSPECIFIED ? v1::SOAPY : b;
}

void BackendRegistry::add(v1::Backend backend, DeviceFactory factory) {
  factories_[effective_backend(backend)] = std::move(factory);
}

bool BackendRegistry::has(v1::Backend backend) const {
  return factories_.count(effective_backend(backend)) > 0;
}

std::unique_ptr<Device> BackendRegistry::open(const v1::RadioOpen &open) const {
  const auto backend = effective_backend(open.backend());
  const auto it = factories_.find(backend);
  if (it == factories_.end()) {
    throw CommandError(v1::Error::UNSUPPORTED, "backend " +
                                                   v1::Backend_Name(backend) +
                                                   " is not available");
  }
  auto device = it->second(open);
  if (!device) {
    throw CommandError(v1::Error::DRIVER_ERROR, "backend returned no device");
  }
  return device;
}

BackendRegistry default_backends() {
  BackendRegistry reg;
  reg.add(v1::SOAPY, open_soapy);
  reg.add(v1::UHD, open_uhd);
  return reg;
}

} // namespace sdrstreamd
