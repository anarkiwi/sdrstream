#include "sdrstreamd/driver_value.hpp"

#include <sstream>

namespace sdrstreamd {

std::string value_string(const v1::Value &v) {
  switch (v.v_case()) {
  case v1::Value::kB:
    return v.b() ? "true" : "false";
  case v1::Value::kI:
    return std::to_string(v.i());
  case v1::Value::kU:
    return std::to_string(v.u());
  case v1::Value::kD: {
    std::ostringstream os;
    os.precision(17);
    os << v.d();
    return os.str();
  }
  case v1::Value::kS:
    return v.s();
  default:
    throw CommandError(v1::Error::INVALID_ARGUMENT,
                       "value must be a bool, number or string");
  }
}

uint64_t value_uint(const v1::Value &v) {
  switch (v.v_case()) {
  case v1::Value::kB:
    return v.b() ? 1 : 0;
  case v1::Value::kI:
    return static_cast<uint64_t>(v.i());
  case v1::Value::kU:
    return v.u();
  case v1::Value::kD:
    return static_cast<uint64_t>(v.d());
  case v1::Value::kS:
    try {
      return std::stoull(v.s(), nullptr, 0);
    } catch (const std::exception &) {
      break;
    }
    break;
  default:
    break;
  }
  throw CommandError(v1::Error::INVALID_ARGUMENT, "value must be an integer");
}

v1::DriverAccess::Op access_op(const v1::DriverAccess &cmd) {
  return cmd.op() == v1::DriverAccess::OP_UNSPECIFIED ? v1::DriverAccess::GET
                                                      : cmd.op();
}

void require_found(bool found, const std::string &what) {
  if (!found) {
    throw CommandError(v1::Error::NOT_FOUND, what + " not found");
  }
}

} // namespace sdrstreamd
