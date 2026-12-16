#include "sdrstream/wire/wire.hpp"

#include "bytes.hpp"

#include <stdexcept>

namespace sdrstream::wire {

namespace {

constexpr uint16_t HEADER_MAGIC = 0x5ff0;
constexpr uint8_t HEADER_VERSION = 1;
constexpr size_t HEADER_SIZE = 2 + 1 + 8 + 8;
// A tag's offset and the smallest key, value and srcid PMTs.
constexpr size_t MIN_TAG_SIZE = 8 + 3 + 1 + 1;
constexpr char PMT_FALSE = 0x01;

void put_le(std::string &out, uint64_t v, int bytes) {
  for (int i = 0; i < bytes; ++i) {
    out.push_back(static_cast<char>((v >> (8 * i)) & 0xff));
  }
}

} // namespace

std::string encode_message(uint64_t offset, std::span<const Tag> tags,
                           std::string_view items, bool with_header) {
  std::string out;
  if (with_header) {
    out.reserve(HEADER_SIZE + tags.size() * 32 + items.size());
    put_le(out, HEADER_MAGIC, 2);
    put_le(out, HEADER_VERSION, 1);
    put_le(out, offset, 8);
    put_le(out, tags.size(), 8);
    for (const auto &tag : tags) {
      put_le(out, tag.offset, 8);
      pmt_serialize_symbol(out, tag.key);
      out += pmt_serialize(tag.value);
      out.push_back(PMT_FALSE); // srcid
    }
  }
  out.append(items);
  return out;
}

Message decode_message(std::string_view bytes, bool with_header) {
  Message m;
  if (!with_header) {
    m.items = bytes;
    return m;
  }
  if (bytes.size() < HEADER_SIZE) {
    throw std::invalid_argument("message too short for a tag header");
  }
  ByteReader r(bytes);
  if (r.le(2) != HEADER_MAGIC) {
    throw std::invalid_argument("tag header magic does not match");
  }
  if (r.u8() != HEADER_VERSION) {
    throw std::invalid_argument("unsupported tag header version");
  }
  m.offset = r.le(8);
  uint64_t ntags = r.le(8);
  if (ntags > r.remaining() / MIN_TAG_SIZE) {
    throw std::invalid_argument("tag count larger than the message");
  }
  m.tags.reserve(ntags);
  for (uint64_t i = 0; i < ntags; ++i) {
    Tag tag;
    tag.offset = r.le(8);
    v1::Value key = pmt_read(r);
    if (!key.has_s()) {
      throw std::invalid_argument("tag key is not a symbol");
    }
    tag.key = key.s();
    tag.value = pmt_read(r);
    pmt_read(r); // srcid
    m.tags.push_back(std::move(tag));
  }
  m.items = bytes.substr(r.position());
  return m;
}

} // namespace sdrstream::wire
