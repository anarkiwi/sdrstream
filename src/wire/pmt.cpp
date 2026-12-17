#include "sdrstream/wire/wire.hpp"

#include "bytes.hpp"

#include <algorithm>
#include <bit>
#include <cmath>
#include <stdexcept>

namespace sdrstream::wire {

namespace {

enum : uint8_t {
  PST_TRUE = 0x00,
  PST_FALSE = 0x01,
  PST_SYMBOL = 0x02,
  PST_INT32 = 0x03,
  PST_DOUBLE = 0x04,
  PST_COMPLEX = 0x05,
  PST_NULL = 0x06,
  PST_PAIR = 0x07,
  PST_VECTOR = 0x08,
  PST_DICT = 0x09,
  PST_UNIFORM_VECTOR = 0x0a,
  PST_UINT64 = 0x0b,
  PST_TUPLE = 0x0c,
  PST_INT64 = 0x0d,
};

enum : uint8_t {
  UVI_U8 = 0x00,
  UVI_S8 = 0x01,
  UVI_U16 = 0x02,
  UVI_S16 = 0x03,
  UVI_U32 = 0x04,
  UVI_S32 = 0x05,
  UVI_U64 = 0x06,
  UVI_S64 = 0x07,
  UVI_F32 = 0x08,
  UVI_F64 = 0x09,
  UVI_C32 = 0x0a,
  UVI_C64 = 0x0b,
};

// GNU Radio's deserializer reads symbols into a fixed buffer of this size.
constexpr size_t MAX_SYMBOL = 1024;
constexpr int MAX_DEPTH = 64;

void put_be(std::string &out, uint64_t v, int bytes) {
  for (int i = bytes - 1; i >= 0; --i) {
    out.push_back(static_cast<char>((v >> (8 * i)) & 0xff));
  }
}

void put_symbol(std::string &out, std::string_view s) {
  if (s.size() > MAX_SYMBOL) {
    throw std::invalid_argument("PMT symbol longer than 1024 bytes");
  }
  out.push_back(static_cast<char>(PST_SYMBOL));
  put_be(out, s.size(), 2);
  out.append(s);
}

void put_double(std::string &out, double d) {
  put_be(out, std::bit_cast<uint64_t>(d), 8);
}

void put_value(std::string &out, const v1::Value &value, int depth) {
  if (depth > MAX_DEPTH) {
    throw std::invalid_argument("PMT value nested too deeply");
  }
  switch (value.v_case()) {
  case v1::Value::kB:
    out.push_back(static_cast<char>(value.b() ? PST_TRUE : PST_FALSE));
    return;
  case v1::Value::kI: {
    int64_t i = value.i();
    if (i < INT32_MIN || i > INT32_MAX) {
      out.push_back(static_cast<char>(PST_INT64));
      put_be(out, static_cast<uint64_t>(i), 8);
    } else {
      out.push_back(static_cast<char>(PST_INT32));
      put_be(out, static_cast<uint32_t>(i), 4);
    }
    return;
  }
  case v1::Value::kU:
    out.push_back(static_cast<char>(PST_UINT64));
    put_be(out, value.u(), 8);
    return;
  case v1::Value::kD:
    out.push_back(static_cast<char>(PST_DOUBLE));
    put_double(out, value.d());
    return;
  case v1::Value::kS:
    put_symbol(out, value.s());
    return;
  case v1::Value::kRaw:
    if (value.raw().empty()) {
      // GNU Radio's deserializer indexes the first element unchecked.
      throw std::invalid_argument("empty u8vector");
    }
    out.push_back(static_cast<char>(PST_UNIFORM_VECTOR));
    out.push_back(static_cast<char>(UVI_U8));
    put_be(out, value.raw().size(), 4);
    out.push_back(1); // one byte of padding
    out.push_back(0);
    out.append(value.raw());
    return;
  case v1::Value::kC:
    out.push_back(static_cast<char>(PST_COMPLEX));
    put_double(out, value.c().re());
    put_double(out, value.c().im());
    return;
  case v1::Value::kTuple:
    out.push_back(static_cast<char>(PST_TUPLE));
    put_be(out, static_cast<uint32_t>(value.tuple().items_size()), 4);
    for (const auto &item : value.tuple().items()) {
      put_value(out, item, depth + 1);
    }
    return;
  case v1::Value::kDict: {
    // A dict is a chain of dict cells, each holding a (key . value) pair,
    // ending in nil. Keys are written in sorted order.
    std::vector<const std::string *> keys;
    for (const auto &[k, _] : value.dict().items()) {
      keys.push_back(&k);
    }
    std::sort(keys.begin(), keys.end(),
              [](const auto *a, const auto *b) { return *a < *b; });
    for (const auto *k : keys) {
      out.push_back(static_cast<char>(PST_DICT));
      out.push_back(static_cast<char>(PST_PAIR));
      put_symbol(out, *k);
      put_value(out, value.dict().items().at(*k), depth + 1);
    }
    out.push_back(static_cast<char>(PST_NULL));
    return;
  }
  case v1::Value::kNil:
  case v1::Value::V_NOT_SET:
    out.push_back(static_cast<char>(PST_NULL));
    return;
  }
  throw std::invalid_argument("unsupported value type");
}

// A deserialized PMT, before conversion to a Value.
struct Pmt {
  enum Kind { NIL, BOOL, SYMBOL, INT, UINT, REAL, COMPLEX, PAIR, DICT, SEQ };
  Kind kind = NIL;
  bool b = false;
  int64_t i = 0;
  uint64_t u = 0;
  double re = 0, im = 0;
  std::string s;          // symbol name
  std::string raw;        // u8 uniform vector contents
  bool is_raw = false;    // SEQ is a u8 uniform vector
  std::vector<Pmt> items; // PAIR/DICT: car, cdr; SEQ: elements
};

class Parser {
public:
  explicit Parser(ByteReader &r) : r_(r) {}

  Pmt parse(int depth) {
    if (depth > MAX_DEPTH) {
      throw std::invalid_argument("PMT nested too deeply");
    }
    uint8_t tag = r_.u8();
    Pmt p;
    switch (tag) {
    case PST_TRUE:
    case PST_FALSE:
      p.kind = Pmt::BOOL;
      p.b = tag == PST_TRUE;
      return p;
    case PST_NULL:
      return p;
    case PST_SYMBOL: {
      uint16_t len = static_cast<uint16_t>(r_.be(2));
      p.kind = Pmt::SYMBOL;
      p.s = std::string(r_.bytes(len));
      return p;
    }
    case PST_INT32:
      p.kind = Pmt::INT;
      p.i = static_cast<int32_t>(static_cast<uint32_t>(r_.be(4)));
      return p;
    case PST_INT64:
      p.kind = Pmt::INT;
      p.i = static_cast<int64_t>(r_.be(8));
      return p;
    case PST_UINT64:
      p.kind = Pmt::UINT;
      p.u = r_.be(8);
      return p;
    case PST_DOUBLE:
      p.kind = Pmt::REAL;
      p.re = std::bit_cast<double>(r_.be(8));
      return p;
    case PST_COMPLEX:
      p.kind = Pmt::COMPLEX;
      p.re = std::bit_cast<double>(r_.be(8));
      p.im = std::bit_cast<double>(r_.be(8));
      return p;
    case PST_PAIR:
    case PST_DICT:
      return parse_pair(tag == PST_DICT ? Pmt::DICT : Pmt::PAIR, depth);
    case PST_TUPLE:
    case PST_VECTOR: {
      uint32_t n = static_cast<uint32_t>(r_.be(4));
      if (n > r_.remaining()) {
        throw std::invalid_argument("PMT sequence longer than its input");
      }
      p.kind = Pmt::SEQ;
      p.items.reserve(n);
      for (uint32_t k = 0; k < n; ++k) {
        p.items.push_back(parse(depth + 1));
      }
      return p;
    }
    case PST_UNIFORM_VECTOR:
      return parse_uniform();
    default:
      throw std::invalid_argument("malformed PMT: unknown type tag " +
                                  std::to_string(tag));
    }
  }

private:
  // A chain of cells: each car, then the cdr's tag. PAIR continues the
  // chain with the same cell kind, NULL ends it, anything else is the
  // final cdr.
  Pmt parse_pair(Pmt::Kind kind, int depth) {
    std::vector<Pmt> cars;
    Pmt tail;
    for (;;) {
      cars.push_back(parse(depth + 1));
      uint8_t next = r_.peek();
      if (next == PST_PAIR) {
        r_.u8();
        continue;
      }
      if (next == PST_NULL) {
        r_.u8();
        break;
      }
      tail = parse(depth + 1);
      break;
    }
    for (auto it = cars.rbegin(); it != cars.rend(); ++it) {
      Pmt cell;
      cell.kind = kind;
      cell.items.push_back(std::move(*it));
      cell.items.push_back(std::move(tail));
      tail = std::move(cell);
    }
    return tail;
  }

  Pmt parse_uniform() {
    uint8_t type = r_.u8();
    uint32_t n = static_cast<uint32_t>(r_.be(4));
    uint8_t npad = r_.u8();
    r_.bytes(npad);
    Pmt p;
    p.kind = Pmt::SEQ;
    size_t width;
    switch (type) {
    case UVI_U8:
    case UVI_S8:
      width = 1;
      break;
    case UVI_U16:
    case UVI_S16:
      width = 2;
      break;
    case UVI_U32:
    case UVI_S32:
    case UVI_F32:
      width = 4;
      break;
    case UVI_U64:
    case UVI_S64:
    case UVI_F64:
    case UVI_C32:
      width = 8;
      break;
    case UVI_C64:
      width = 16;
      break;
    default:
      throw std::invalid_argument("malformed PMT: unknown uniform vector type");
    }
    if (n > r_.remaining() / width) {
      throw std::invalid_argument("PMT uniform vector longer than its input");
    }
    if (type == UVI_U8) {
      p.is_raw = true;
      p.raw = std::string(r_.bytes(n));
      return p;
    }
    p.items.resize(n);
    for (auto &e : p.items) {
      switch (type) {
      case UVI_S8:
        e.kind = Pmt::INT;
        e.i = static_cast<int8_t>(r_.u8());
        break;
      case UVI_U16:
        e.kind = Pmt::UINT;
        e.u = r_.be(2);
        break;
      case UVI_S16:
        e.kind = Pmt::INT;
        e.i = static_cast<int16_t>(r_.be(2));
        break;
      case UVI_U32:
        e.kind = Pmt::UINT;
        e.u = r_.be(4);
        break;
      case UVI_S32:
        e.kind = Pmt::INT;
        e.i = static_cast<int32_t>(r_.be(4));
        break;
      case UVI_U64:
        e.kind = Pmt::UINT;
        e.u = r_.be(8);
        break;
      case UVI_S64:
        e.kind = Pmt::INT;
        e.i = static_cast<int64_t>(r_.be(8));
        break;
      case UVI_F32:
        e.kind = Pmt::REAL;
        e.re = std::bit_cast<float>(static_cast<uint32_t>(r_.be(4)));
        break;
      case UVI_F64:
        e.kind = Pmt::REAL;
        e.re = std::bit_cast<double>(r_.be(8));
        break;
      case UVI_C32:
        e.kind = Pmt::COMPLEX;
        e.re = std::bit_cast<float>(static_cast<uint32_t>(r_.be(4)));
        e.im = std::bit_cast<float>(static_cast<uint32_t>(r_.be(4)));
        break;
      default: // UVI_C64
        e.kind = Pmt::COMPLEX;
        e.re = std::bit_cast<double>(r_.be(8));
        e.im = std::bit_cast<double>(r_.be(8));
        break;
      }
    }
    return p;
  }

  ByteReader &r_;
};

v1::Value to_value(const Pmt &p) {
  v1::Value v;
  switch (p.kind) {
  case Pmt::NIL:
    v.mutable_nil();
    break;
  case Pmt::BOOL:
    v.set_b(p.b);
    break;
  case Pmt::SYMBOL:
    v.set_s(p.s);
    break;
  case Pmt::INT:
    v.set_i(p.i);
    break;
  case Pmt::UINT:
    v.set_u(p.u);
    break;
  case Pmt::REAL:
    v.set_d(p.re);
    break;
  case Pmt::COMPLEX:
    v.mutable_c()->set_re(p.re);
    v.mutable_c()->set_im(p.im);
    break;
  case Pmt::SEQ:
    if (p.is_raw) {
      v.set_raw(p.raw);
      break;
    }
    v.mutable_tuple();
    for (const auto &e : p.items) {
      *v.mutable_tuple()->add_items() = to_value(e);
    }
    break;
  case Pmt::PAIR: {
    // A list, proper or not, becomes a tuple of its elements, with a
    // non-nil final cdr as the last element.
    auto *items = v.mutable_tuple()->mutable_items();
    const Pmt *cell = &p;
    while (cell->kind == Pmt::PAIR) {
      *items->Add() = to_value(cell->items[0]);
      cell = &cell->items[1];
    }
    if (cell->kind != Pmt::NIL) {
      *items->Add() = to_value(*cell);
    }
    break;
  }
  case Pmt::DICT: {
    auto *items = v.mutable_dict()->mutable_items();
    const Pmt *cell = &p;
    while (cell->kind == Pmt::DICT) {
      const Pmt &entry = cell->items[0];
      if (entry.kind != Pmt::PAIR || entry.items[0].kind != Pmt::SYMBOL) {
        throw std::invalid_argument(
            "PMT dict entry is not a (symbol . value) pair");
      }
      (*items)[entry.items[0].s] = to_value(entry.items[1]);
      cell = &cell->items[1];
    }
    if (cell->kind != Pmt::NIL) {
      throw std::invalid_argument("PMT dict does not end in nil");
    }
    break;
  }
  }
  return v;
}

} // namespace

std::string pmt_serialize(const v1::Value &value) {
  std::string out;
  put_value(out, value, 0);
  return out;
}

void pmt_serialize_symbol(std::string &out, std::string_view symbol) {
  put_symbol(out, symbol);
}

v1::Value pmt_read(ByteReader &r) {
  Parser parser(r);
  return to_value(parser.parse(0));
}

v1::Value pmt_deserialize(std::string_view bytes) {
  ByteReader r(bytes);
  v1::Value v = pmt_read(r);
  if (r.remaining() != 0) {
    throw std::invalid_argument("trailing bytes after PMT");
  }
  return v;
}

v1::Value time_value(int64_t ns) {
  if (ns < 0) {
    throw std::invalid_argument("time before the epoch");
  }
  v1::Value v;
  auto *items = v.mutable_tuple()->mutable_items();
  items->Add()->set_u(static_cast<uint64_t>(ns / 1000000000));
  items->Add()->set_d(static_cast<double>(ns % 1000000000) / 1e9);
  return v;
}

int64_t time_ns(const v1::Value &value) {
  if (!value.has_tuple() || value.tuple().items_size() != 2) {
    throw std::invalid_argument("time is not a (seconds, fraction) tuple");
  }
  const auto &secs = value.tuple().items(0);
  const auto &frac = value.tuple().items(1);
  int64_t whole;
  if (secs.has_u()) {
    whole = static_cast<int64_t>(secs.u());
  } else if (secs.has_i()) {
    whole = secs.i();
  } else {
    throw std::invalid_argument("time seconds is not an integer");
  }
  if (!frac.has_d()) {
    throw std::invalid_argument("time fraction is not a double");
  }
  return whole * 1000000000 + std::llround(frac.d() * 1e9);
}

} // namespace sdrstream::wire
