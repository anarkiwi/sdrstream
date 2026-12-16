#pragma once

#include <chrono>
#include <cstdint>

namespace sdrstream {

// Host CLOCK_REALTIME in nanoseconds since the Unix epoch.
int64_t host_now_ns();

// Monotonic clock in nanoseconds.
int64_t mono_now_ns();

// The steady clock time point at which the host realtime clock is expected
// to read host_ns, assuming no clock step in between.
std::chrono::steady_clock::time_point host_ns_to_steady(int64_t host_ns);

} // namespace sdrstream
