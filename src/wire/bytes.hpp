#pragma once

#include "sdrstream/wire/wire.hpp"

#include <cstdint>
#include <stdexcept>
#include <string>
#include <string_view>

namespace sdrstream::wire {

// Bounds-checked reads from a byte buffer; throws std::invalid_argument
// when the input ends early.
class ByteReader {
public:
  explicit ByteReader(std::string_view b) : b_(b) {}

  size_t remaining() const { return b_.size() - pos_; }
  size_t position() const { return pos_; }

  std::string_view bytes(size_t n) {
    need(n);
    std::string_view s = b_.substr(pos_, n);
    pos_ += n;
    return s;
  }
  uint8_t peek() const {
    need(1);
    return static_cast<uint8_t>(b_[pos_]);
  }
  uint8_t u8() {
    uint8_t v = peek();
    ++pos_;
    return v;
  }
  uint64_t be(int n) {
    std::string_view s = bytes(static_cast<size_t>(n));
    uint64_t v = 0;
    for (char c : s) {
      v = (v << 8) | static_cast<uint8_t>(c);
    }
    return v;
  }
  uint64_t le(int n) {
    std::string_view s = bytes(static_cast<size_t>(n));
    uint64_t v = 0;
    for (int i = n - 1; i >= 0; --i) {
      v = (v << 8) | static_cast<uint8_t>(s[static_cast<size_t>(i)]);
    }
    return v;
  }

private:
  void need(size_t n) const {
    if (n > remaining()) {
      throw std::invalid_argument("truncated input");
    }
  }

  std::string_view b_;
  size_t pos_ = 0;
};

// Read one serialized PMT at the reader's position.
v1::Value pmt_read(ByteReader &r);
void pmt_serialize_symbol(std::string &out, std::string_view symbol);

} // namespace sdrstream::wire
