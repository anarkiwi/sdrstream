#include "sdrstream/common/time.hpp"

#include <ctime>

namespace sdrstream {

namespace {
int64_t read_clock(clockid_t id) {
  timespec ts{};
  clock_gettime(id, &ts);
  return static_cast<int64_t>(ts.tv_sec) * 1000000000LL + ts.tv_nsec;
}
} // namespace

int64_t host_now_ns() { return read_clock(CLOCK_REALTIME); }

int64_t mono_now_ns() { return read_clock(CLOCK_MONOTONIC); }

std::chrono::steady_clock::time_point host_ns_to_steady(int64_t host_ns) {
  const auto steady = std::chrono::steady_clock::now();
  return steady + std::chrono::nanoseconds(host_ns - host_now_ns());
}

} // namespace sdrstream
