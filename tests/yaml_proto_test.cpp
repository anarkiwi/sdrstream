#include "sdrstream/common/yaml_proto.hpp"
#include "sdrstream/v1/sdrstream.pb.h"

#include <google/protobuf/util/message_differencer.h>
#include <google/protobuf/wrappers.pb.h>
#include <gtest/gtest.h>

#include <cmath>

namespace v1 = sdrstream::v1;
using sdrstream::message_to_yaml_text;
using sdrstream::yaml_text_to_message;
using sdrstream::yaml_text_to_messages;
using sdrstream::YamlError;

namespace {

template <typename M> M parse(const std::string &text) {
  M m;
  yaml_text_to_message(text, m);
  return m;
}

// The error message parsing text into M produces.
template <typename M> std::string error_of(const std::string &text) {
  try {
    parse<M>(text);
  } catch (const YamlError &e) {
    return e.what();
  }
  return "<no error>";
}

TEST(YamlProto, RadioConfig) {
  const auto open = parse<v1::RadioOpen>(R"(
radio_id: adsb
backend: SOAPY
driver_args: driver=rtlsdr,serial=00000001
lifetime: PERSISTENT
channels:
  - channel: 0
    freq: 1090e6
    rate: 2400000
    gain: 49.6
    agc: false
    antenna: RX
    gains: {LNA: 10, VGA: 2.5}
    settings: {biastee: "true"}
settings:
  serial: 00000001
)");
  EXPECT_EQ(open.radio_id(), "adsb");
  EXPECT_EQ(open.backend(), v1::SOAPY);
  EXPECT_EQ(open.lifetime(), v1::PERSISTENT);
  ASSERT_EQ(open.channels_size(), 1);
  const auto &c = open.channels(0);
  EXPECT_DOUBLE_EQ(c.freq(), 1090e6);
  EXPECT_DOUBLE_EQ(c.rate(), 2.4e6);
  EXPECT_DOUBLE_EQ(c.gain(), 49.6);
  EXPECT_TRUE(c.has_agc());
  EXPECT_FALSE(c.agc());
  EXPECT_FALSE(c.has_bandwidth());
  EXPECT_DOUBLE_EQ(c.gains().at("VGA"), 2.5);
  EXPECT_EQ(c.settings().at("biastee"), "true");
  EXPECT_EQ(open.settings().at("serial"), "00000001");
}

TEST(YamlProto, IntegersAndSpecials) {
  const auto t = parse<v1::Timing>("clock: DEVICE\nabs_ns: 1.5e9\n");
  EXPECT_EQ(t.abs_ns(), 1500000000);
  EXPECT_EQ(parse<v1::Timing>("rel_ns: -0x10").rel_ns(), -16);
  EXPECT_EQ(parse<v1::Timing>("abs_ns: -9223372036854775808").abs_ns(),
            INT64_MIN);
  EXPECT_EQ(parse<v1::StreamCommand>("num_samples: 18446744073709551615")
                .num_samples(),
            UINT64_MAX);
  EXPECT_EQ(parse<v1::StreamCommand>("num_samples: +12").num_samples(), 12u);
  EXPECT_TRUE(std::isinf(parse<v1::Range>("max: .inf").max()));
  EXPECT_TRUE(std::isinf(parse<v1::Range>("min: -.inf").min()));
  EXPECT_TRUE(std::isnan(parse<v1::Range>("step: .nan").step()));
  EXPECT_TRUE(parse<v1::Value>("b: True").b());
  EXPECT_FALSE(parse<v1::Value>("b: FALSE").b());
  EXPECT_EQ(parse<v1::Value>("raw: !!binary aGVsbG8=").raw(), "hello");
  EXPECT_EQ(parse<v1::Value>("raw: plain").raw(), "plain");
}

TEST(YamlProto, NestedRequestsAndEmptyMessages) {
  const auto reqs = yaml_text_to_messages<v1::Request>(R"(
- id: 1
  list_pending:
- id: 2
  sequence:
    repeat: 2
    steps:
      - get_time: {radio_id: a}
      - at: {clock: HOST, rel_ns: 1e6}
        tags: [{key: k, value: {d: 1.5}}]
        driver_access: {radio_id: a, kind: SETTING, op: SET, name: x,
                        value: {s: "1"}, restore: SEQUENCE_END}
---
id: 3
barrier: {scope: ALL, level: DEVICE}
)");
  ASSERT_EQ(reqs.size(), 3u);
  EXPECT_TRUE(reqs[0].has_list_pending());
  const auto &seq = reqs[1].sequence();
  EXPECT_EQ(seq.repeat(), 2u);
  ASSERT_EQ(seq.steps_size(), 2);
  EXPECT_EQ(seq.steps(1).at().rel_ns(), 1000000);
  EXPECT_DOUBLE_EQ(seq.steps(1).tags(0).value().d(), 1.5);
  EXPECT_EQ(seq.steps(1).driver_access().restore(),
            v1::DriverAccess::SEQUENCE_END);
  EXPECT_EQ(reqs[2].barrier().scope(), v1::Barrier::ALL);
  EXPECT_TRUE(yaml_text_to_messages<v1::Request>("").empty());
}

TEST(YamlProto, OverlayKeepsExistingFields) {
  v1::RadioOpen open;
  open.set_radio_id("keep");
  open.set_driver_args("old");
  yaml_text_to_message("driver_args: new", open);
  EXPECT_EQ(open.radio_id(), "keep");
  EXPECT_EQ(open.driver_args(), "new");
}

TEST(YamlProto, Errors) {
  EXPECT_EQ(error_of<v1::RadioOpen>("radio_id: a\nbogus: 1\n"),
            "line 2: bogus: unknown field of sdrstream.v1.RadioOpen");
  EXPECT_EQ(error_of<v1::RadioOpen>("channels:\n  - freq: fast\n"),
            "line 2: channels[0].freq: expected a number, got 'fast'");
  EXPECT_EQ(error_of<v1::RadioOpen>("backend: HACKRF"),
            "line 1: backend: 'HACKRF' is not a Backend "
            "(BACKEND_UNSPECIFIED, SOAPY, UHD)");
  EXPECT_EQ(error_of<v1::ChannelConfig>("channel: -1"),
            "line 1: channel: '-1' is out of range for uint32");
  EXPECT_EQ(error_of<v1::ChannelConfig>("channel: 4294967296"),
            "line 1: channel: '4294967296' is out of range for uint32");
  EXPECT_EQ(error_of<v1::StreamCommand>("num_samples: 18446744073709551616"),
            "line 1: num_samples: '18446744073709551616' is out of range "
            "for uint64");
  EXPECT_EQ(error_of<v1::Timing>("abs_ns: 1.5"),
            "line 1: abs_ns: expected an integer, got '1.5'");
  EXPECT_EQ(error_of<v1::Timing>("abs_ns: 1e300"),
            "line 1: abs_ns: '1e300' is not exactly representable");
  EXPECT_EQ(error_of<v1::Timing>("abs_ns: \"5\""),
            "line 1: abs_ns: expected an integer, got a string");
  EXPECT_EQ(error_of<v1::Timing>("abs_ns: 1\nrel_ns: 2"),
            "line 2: rel_ns: only one of 'when' may be set, already have "
            "'abs_ns'");
  EXPECT_EQ(error_of<v1::Timing>("abs_ns: 1\nabs_ns: 2"),
            "line 2: abs_ns: duplicate field");
  EXPECT_EQ(error_of<v1::Value>("b: yes"),
            "line 1: b: expected true or false, got 'yes'");
  EXPECT_EQ(error_of<v1::Value>("s: ~"),
            "line 1: s: expected a string, got null (quote it: \"\")");
  EXPECT_EQ(error_of<v1::Value>("s: [1]"), "line 1: s: expected a string");
  EXPECT_EQ(error_of<v1::RadioOpen>("channels: {a: 1}"),
            "line 1: channels: expected a sequence");
  EXPECT_EQ(error_of<v1::ChannelConfig>("gains: [1]"),
            "line 1: gains: expected a mapping");
  EXPECT_EQ(error_of<v1::ChannelConfig>("gains: {a: x}"),
            "line 1: gains[a]: expected a number, got 'x'");
  EXPECT_EQ(error_of<v1::ChannelConfig>("gains: {a: 1, a: 2}"),
            "line 1: gains[a]: duplicate key");
  EXPECT_EQ(error_of<v1::RadioOpen>("- 1"),
            "line 1: expected a mapping for RadioOpen");
  EXPECT_EQ(error_of<v1::RadioOpen>("[a]: 1"),
            "line 1: field names must be scalars");
  EXPECT_EQ(error_of<v1::Value>("raw: !!binary '%%%'"),
            "line 1: raw: invalid base64");
  EXPECT_EQ(error_of<v1::RadioOpen>("radio_id: [unclosed"),
            "line 1: end of sequence flow not found");
  EXPECT_EQ(error_of<v1::Range>("min: 1x"),
            "line 1: min: expected a number, got '1x'");
  EXPECT_THROW(yaml_text_to_messages<v1::Request>("- id: [\n"), YamlError);
}

TEST(YamlProto, WellKnownScalarTypes) {
  EXPECT_FLOAT_EQ(parse<google::protobuf::FloatValue>("value: 2.5").value(),
                  2.5f);
  EXPECT_EQ(error_of<google::protobuf::FloatValue>("value: 1e39"),
            "line 1: value: '1e39' is out of range for float");
  EXPECT_EQ(parse<google::protobuf::Int32Value>("value: -2147483648").value(),
            INT32_MIN);
  EXPECT_EQ(error_of<google::protobuf::Int32Value>("value: 2147483648"),
            "line 1: value: '2147483648' is out of range for int32");
  EXPECT_EQ(parse<google::protobuf::UInt32Value>("value: 0x10").value(), 16u);
  EXPECT_EQ(parse<google::protobuf::BytesValue>("value: abc").value(), "abc");
  google::protobuf::FloatValue f;
  f.set_value(0.5f);
  EXPECT_EQ(message_to_yaml_text(f), "value: 0.5\n");
  google::protobuf::Int32Value i;
  i.set_value(-4);
  EXPECT_EQ(message_to_yaml_text(i), "value: -4\n");
  google::protobuf::UInt32Value u;
  u.set_value(4);
  EXPECT_EQ(message_to_yaml_text(u), "value: 4\n");
}

TEST(YamlProto, RoundTrip) {
  v1::Request req;
  req.set_id(7);
  req.mutable_at()->set_clock(v1::Timing::DEVICE);
  req.mutable_at()->set_abs_ns(-5);
  auto *tag = req.add_tags();
  tag->set_key("note");
  tag->mutable_value()->set_s("00000001");
  auto *t2 = req.add_tags();
  t2->set_key("bin");
  t2->mutable_value()->set_raw(std::string("\x00\x01\xff", 3));
  auto *t3 = req.add_tags();
  t3->set_key("tuple");
  auto *items = t3->mutable_value()->mutable_tuple();
  items->add_items()->set_u(UINT64_MAX);
  items->add_items()->set_d(0.1);
  items->add_items()->set_b(true);
  items->add_items()->set_s("");
  items->add_items()->set_s("true");
  items->add_items()->set_d(-std::numeric_limits<double>::infinity());
  (*t3->mutable_value()
        ->mutable_tuple()
        ->add_items()
        ->mutable_dict()
        ->mutable_items())["z"]
      .set_i(-3);
  auto *open = req.mutable_radio_open();
  open->set_radio_id("r");
  auto *ch = open->add_channels();
  ch->set_freq(1090e6);
  ch->set_agc(false);
  (*ch->mutable_gains())["b"] = 2;
  (*ch->mutable_gains())["a"] = 1;
  (*open->mutable_settings())["123"] = "456";

  const auto text = message_to_yaml_text(req);
  EXPECT_NE(text.find("note"), std::string::npos);
  EXPECT_LT(text.find("a: 1"), text.find("b: 2"));
  v1::Request back;
  yaml_text_to_message(text, back);
  EXPECT_TRUE(google::protobuf::util::MessageDifferencer::Equals(req, back))
      << text << "\nvs\n"
      << back.DebugString();
  EXPECT_EQ(message_to_yaml_text(v1::Ok{}), "{}\n");
  EXPECT_EQ(sdrstream::message_to_yaml(req)["id"].as<int>(), 7);
}

TEST(YamlProto, ErrorAccessors) {
  try {
    parse<v1::RadioOpen>("\n\nradio_id: [1]");
    FAIL();
  } catch (const YamlError &e) {
    EXPECT_EQ(e.path(), "radio_id");
    EXPECT_EQ(e.line(), 3);
  }
  YamlError plain("", 0, "bad");
  EXPECT_STREQ(plain.what(), "bad");
}

} // namespace
