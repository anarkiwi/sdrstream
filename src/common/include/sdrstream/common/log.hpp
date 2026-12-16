#pragma once

#include <string>

namespace sdrstream {

// Configure the default spdlog logger to write to stderr at the given level
// (trace, debug, info, warn, error, critical, off). Throws
// std::invalid_argument for an unknown level.
void setup_logging(const std::string &level);

} // namespace sdrstream
