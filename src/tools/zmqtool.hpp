#pragma once

#include "sdrstream/v1/sdrstream.pb.h"
#include "sdrstream/wire/wire.hpp"

#include <nlohmann/json.hpp>

#include <cstdint>
#include <ostream>
#include <string>

namespace sdrstream::zmqtool {

// sdrstream-zmqtool: send a deterministic test pattern as GNU Radio zeromq
// sink messages (pub), or print the messages received (sub).
int run(int argc, const char *const *argv, std::ostream &out,
        std::ostream &err);

// The test pattern: sample k of the stream, as bytes of the format.
// CF32 (k, -k); CS16 (k mod 2^15, -(k mod 2^15)); CS8 (k mod 2^7,
// -(k mod 2^7)); CU8 (k mod 2^8, 255 - k mod 2^8).
std::string pattern(v1::SampleFormat format, uint64_t first, size_t n);

v1::SampleFormat parse_format(const std::string &name);

// Values as JSON with explicit types: {"type": T, "value": V} with T one of
// null, bool, long, uint64, double, symbol, raw (hex), complex ([re, im]),
// tuple (list of typed values) or dict (object of typed values).
nlohmann::json to_json(const v1::Value &value);
v1::Value from_json(const nlohmann::json &j);

// A tag from OFFSET:KEY:TYPE:VALUE. TYPE is bool, long, uint64, double,
// symbol, complex (RE,IM), time (nanoseconds, as an rx_time tuple) or json
// (VALUE is a typed JSON value).
wire::Tag parse_tag(const std::string &spec);

} // namespace sdrstream::zmqtool
