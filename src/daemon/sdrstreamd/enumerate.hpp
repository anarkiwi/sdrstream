#pragma once

#include "sdrstream/v1/sdrstream.pb.h"

namespace sdrstreamd {

namespace v1 = sdrstream::v1;

// Devices visible to SoapySDR and UHD (or the one backend asked for),
// matching the driver args filter.
v1::EnumerateReply enumerate_devices(const v1::EnumerateRequest &req);

} // namespace sdrstreamd
