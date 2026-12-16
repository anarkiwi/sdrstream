#pragma once

#include "sdrstream/v1/sdrstream.pb.h"

#include <string>

namespace sdrstreamd {

namespace v1 = sdrstream::v1;

// What a vendor directory provides: "uhd_images" (uhd/images), "bladerf"
// (bladerf/) and "soapy_modules" (soapy/). An empty root finds nothing.
v1::VendorStatus detect_vendor(const std::string &root);

// Point the drivers at what was found: UHD_IMAGES_DIR, BLADERF_SEARCH_DIR,
// and soapy/ appended to SOAPY_SDR_PLUGIN_PATH. Must run before any driver
// is loaded.
void apply_vendor(const v1::VendorStatus &vendor);

} // namespace sdrstreamd
