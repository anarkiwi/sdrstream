#include "fixtures.hpp"
#include "values.hpp"

#include "sdrstream/wire/wire.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>

namespace sdrstream::wire {
namespace {

using testing::gold;

struct Case {
  const char *name;
  v1::Value value;
};

std::vector<Case> serializable_cases() {
  v1::Value rx_time = tuple({U(1700000000), D(0.25)});
  return {
      {"true", B(true)},
      {"false", B(false)},
      {"null", Nil()},
      {"long_zero", I(0)},
      {"long_neg", I(-5)},
      {"long_i32max", I(INT32_MAX)},
      {"long_i32min", I(INT32_MIN)},
      {"long_big", I(int64_t{1} << 40)},
      {"long_bigneg", I(-(int64_t{1} << 40) - 3)},
      {"uint64_zero", U(0)},
      {"uint64_max", U(std::numeric_limits<uint64_t>::max())},
      {"double", D(1.5)},
      {"double_neg", D(-2.0e9)},
      {"symbol", S("rx_freq")},
      {"symbol_empty", S("")},
      {"u8vector", Raw(std::string("\x00\x01\x7f\xff", 4))},
      {"complex", C(1.25, -0.5)},
      {"rx_time", rx_time},
      {"tuple_empty", tuple({})},
      {"tuple_nested", tuple({I(1), tuple({S("a"), B(true)})})},
      {"dict", dict({{"kind", S("overflow")}, {"time", rx_time}})},
      {"dict_one", dict({{"a", D(3.0)}})},
      {"tuple_nil", tuple({Nil(), I(1)})},
  };
}

TEST(Pmt, SerializeMatchesGnuRadio) {
  for (const auto &c : serializable_cases()) {
    EXPECT_EQ(pmt_serialize(c.value), gold(c.name)) << c.name;
  }
}

TEST(Pmt, DeserializeGnuRadioBytes) {
  for (const auto &c : serializable_cases()) {
    EXPECT_PRED2(same, pmt_deserialize(gold(c.name)), c.value) << c.name;
  }
}

TEST(Pmt, RoundTrip) {
  for (const auto &c : serializable_cases()) {
    EXPECT_PRED2(same, pmt_deserialize(pmt_serialize(c.value)), c.value)
        << c.name;
  }
  v1::Value nan = pmt_deserialize(pmt_serialize(D(std::nan(""))));
  EXPECT_TRUE(std::isnan(nan.d()));
}

TEST(Pmt, TypesWithoutAValueEquivalent) {
  // Lists, PMT vectors and uniform vectors other than u8 become tuples.
  EXPECT_PRED2(same, pmt_deserialize(gold("list")),
               tuple({I(1), S("b"), B(false)}));
  EXPECT_PRED2(same, pmt_deserialize(gold("pair")), tuple({S("a"), I(2)}));
  EXPECT_PRED2(same, pmt_deserialize(gold("pmt_vector")), tuple({I(7), I(7)}));
  EXPECT_PRED2(same, pmt_deserialize(gold("s8vector")), tuple({I(-1), I(1)}));
  EXPECT_PRED2(same, pmt_deserialize(gold("u16vector")),
               tuple({U(1), U(65535)}));
  EXPECT_PRED2(same, pmt_deserialize(gold("s16vector")), tuple({I(-2), I(3)}));
  EXPECT_PRED2(same, pmt_deserialize(gold("u32vector")),
               tuple({U(4000000000)}));
  EXPECT_PRED2(same, pmt_deserialize(gold("s32vector")), tuple({I(-4)}));
  EXPECT_PRED2(same, pmt_deserialize(gold("u64vector")),
               tuple({U(uint64_t{1} << 63)}));
  EXPECT_PRED2(same, pmt_deserialize(gold("s64vector")),
               tuple({I(-(int64_t{1} << 40))}));
  EXPECT_PRED2(same, pmt_deserialize(gold("f32vector")),
               tuple({D(0.5), D(-1.0)}));
  EXPECT_PRED2(same, pmt_deserialize(gold("f64vector")), tuple({D(0.125)}));
  EXPECT_PRED2(same, pmt_deserialize(gold("c32vector")), tuple({C(1, 2)}));
  EXPECT_PRED2(same, pmt_deserialize(gold("c64vector")), tuple({C(-1, -0.5)}));
}

TEST(Pmt, DictValueThatIsAList) {
  // (key a b) is the dict entry key -> (a b).
  std::string bytes =
      testing::unhex("09070200016b0703000000010703000000020606");
  EXPECT_PRED2(same, pmt_deserialize(bytes),
               dict({{"k", tuple({I(1), I(2)})}}));
}

TEST(Pmt, DictEntryWithNilValue) {
  v1::Value d = dict({{"k", Nil()}});
  EXPECT_PRED2(same, pmt_deserialize(pmt_serialize(d)), d);
}

TEST(Pmt, UnsetValueIsNil) {
  EXPECT_EQ(pmt_serialize(v1::Value()), gold("null"));
  EXPECT_EQ(pmt_serialize(tuple({v1::Value(), I(1)})), gold("tuple_nil"));
  EXPECT_PRED2(same, pmt_deserialize(pmt_serialize(v1::Value())), Nil());
}

TEST(Pmt, SymbolLimit) {
  EXPECT_NO_THROW(pmt_serialize(S(std::string(1024, 'x'))));
  EXPECT_THROW(pmt_serialize(S(std::string(1025, 'x'))), std::invalid_argument);
  v1::Value too_long;
  (*too_long.mutable_dict()->mutable_items())[std::string(1025, 'k')] = I(1);
  EXPECT_THROW(pmt_serialize(too_long), std::invalid_argument);
}

TEST(Pmt, EmptyRawRejected) {
  EXPECT_THROW(pmt_serialize(Raw("")), std::invalid_argument);
  EXPECT_PRED2(same, pmt_deserialize(testing::unhex("0a00000000000100")),
               Raw(""));
}

TEST(Pmt, NestingLimit) {
  v1::Value v = I(1);
  for (int i = 0; i < 100; ++i) {
    v = tuple({v});
  }
  EXPECT_THROW(pmt_serialize(v), std::invalid_argument);
  std::string deep;
  for (int i = 0; i < 100; ++i) {
    deep += testing::unhex("0c00000001");
  }
  deep += testing::unhex("00");
  EXPECT_THROW(pmt_deserialize(deep), std::invalid_argument);
}

TEST(Pmt, MalformedInput) {
  const char *bad[] = {
      "",                                  // empty
      "ff",                                // unknown tag
      "3b",                                // comment
      "03000000",                          // truncated int32
      "0d00",                              // truncated int64
      "0b00",                              // truncated uint64
      "04",                                // truncated double
      "0500000000000000",                  // truncated complex
      "020005616263",                      // symbol shorter than its length
      "0c00000002",                        // tuple shorter than its count
      "0cffffffff00",                      // tuple count larger than the input
      "0a0000000004010000",                // u8vector shorter than its length
      "0a0c0000000001000000",              // unknown uniform vector type
      "0a0b00000002010000",                // c64vector longer than its input
      "07030000000107",                    // pair chain cut short
      "09030000000106",                    // dict entry not a pair
      "090703000000010300000002 06",       // dict key not a symbol
      "0907020001610300000001 0300000005", // dict not ending in nil
      "0000",                              // trailing bytes
  };
  for (const char *hex : bad) {
    std::string h(hex);
    std::erase(h, ' ');
    EXPECT_THROW(pmt_deserialize(testing::unhex(h)), std::invalid_argument)
        << hex;
  }
}

TEST(Time, RoundTrip) {
  for (int64_t ns : {int64_t{0}, int64_t{1}, int64_t{999999999},
                     int64_t{1700000000250000000}, int64_t{5500000000}}) {
    EXPECT_EQ(time_ns(time_value(ns)), ns);
  }
  EXPECT_PRED2(same, time_value(1700000000250000000),
               tuple({U(1700000000), D(0.25)}));
  EXPECT_EQ(pmt_serialize(time_value(1700000000250000000)), gold("rx_time"));
}

TEST(Time, Invalid) {
  EXPECT_THROW(time_value(-1), std::invalid_argument);
  EXPECT_THROW(time_ns(D(1.0)), std::invalid_argument);
  EXPECT_THROW(time_ns(tuple({U(1)})), std::invalid_argument);
  EXPECT_THROW(time_ns(tuple({D(1), D(0.5)})), std::invalid_argument);
  EXPECT_THROW(time_ns(tuple({U(1), U(0)})), std::invalid_argument);
  EXPECT_EQ(time_ns(tuple({I(2), D(0.5)})), 2500000000);
}

} // namespace
} // namespace sdrstream::wire
