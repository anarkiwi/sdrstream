#pragma once

#include <fstream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>

namespace sdrstream::wire::testing {

inline std::string unhex(const std::string &hex) {
  std::string out;
  for (size_t i = 0; i + 1 < hex.size(); i += 2) {
    out.push_back(static_cast<char>(std::stoi(hex.substr(i, 2), nullptr, 16)));
  }
  return out;
}

// The bytes GNU Radio produced for each named case
// (tools/gen_pmt_fixtures.py).
inline const std::map<std::string, std::string> &golden() {
  static const std::map<std::string, std::string> cases = [] {
    std::map<std::string, std::string> m;
    std::ifstream in(WIRE_FIXTURES "/gr_golden.txt");
    if (!in) {
      throw std::runtime_error("cannot open gr_golden.txt");
    }
    std::string line;
    while (std::getline(in, line)) {
      std::istringstream fields(line);
      std::string name, hex;
      fields >> name >> hex;
      m[name] = unhex(hex);
    }
    return m;
  }();
  return cases;
}

inline const std::string &gold(const std::string &name) {
  return golden().at(name);
}

} // namespace sdrstream::wire::testing
