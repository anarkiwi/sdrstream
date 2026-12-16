#pragma once

#include "sdrstreamd/device.hpp"

#include <algorithm>
#include <cstdint>
#include <string>
#include <vector>

namespace sdrstreamd {

// A driver access value as text: bools as true/false, numbers in full
// precision. INVALID_ARGUMENT for values that are not scalars.
std::string value_string(const v1::Value &v);

// A driver access value as an unsigned integer (strings in any base
// std::stoull accepts). INVALID_ARGUMENT otherwise.
uint64_t value_uint(const v1::Value &v);

// The op, GET when unspecified.
v1::DriverAccess::Op access_op(const v1::DriverAccess &cmd);

// NOT_FOUND naming what unless found.
void require_found(bool found, const std::string &what);

inline bool contains(const std::vector<std::string> &v, const std::string &s) {
  return std::find(v.begin(), v.end(), s) != v.end();
}

// f(), or fallback if it throws.
template <typename F> auto or_default(F f, decltype(f()) fallback) {
  try {
    return f();
  } catch (const std::exception &) {
    return fallback;
  }
}

} // namespace sdrstreamd
