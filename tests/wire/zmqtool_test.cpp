#include "values.hpp"
#include "zmqtool.hpp"

#include <gtest/gtest.h>

#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <future>
#include <sstream>
#include <thread>
#include <zlib.h>

namespace sdrstream::zmqtool {
namespace {

using json = nlohmann::json;
using wire::B;
using wire::C;
using wire::D;
using wire::dict;
using wire::I;
using wire::Nil;
using wire::Raw;
using wire::S;
using wire::tuple;
using wire::U;

class ZmqTool : public ::testing::Test {
protected:
  void SetUp() override {
    std::string tmpl =
        (std::filesystem::temp_directory_path() / "ztXXXXXX").string();
    ASSERT_NE(mkdtemp(tmpl.data()), nullptr);
    dir_ = tmpl;
  }
  void TearDown() override { std::filesystem::remove_all(dir_); }
  std::string endpoint() const { return "ipc://" + (dir_ / "s").string(); }
  // Wait until a binding peer has created the ipc endpoint.
  bool
  bound(std::chrono::milliseconds timeout = std::chrono::seconds(10)) const {
    const auto until = std::chrono::steady_clock::now() + timeout;
    while (!std::filesystem::exists(dir_ / "s")) {
      if (std::chrono::steady_clock::now() > until) {
        return false;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    return true;
  }
  std::string path(const std::string &name) const {
    return (dir_ / name).string();
  }

  struct Result {
    int code;
    std::string out;
    std::string err;
  };
  static Result tool(std::vector<std::string> args) {
    args.insert(args.begin(), "sdrstream-zmqtool");
    std::vector<const char *> argv;
    for (const auto &a : args) {
      argv.push_back(a.c_str());
    }
    std::ostringstream out, err;
    int code = run(static_cast<int>(argv.size()), argv.data(), out, err);
    return {code, out.str(), err.str()};
  }
  static std::vector<json> lines(const std::string &out) {
    std::vector<json> v;
    std::istringstream in(out);
    std::string line;
    while (std::getline(in, line)) {
      v.push_back(json::parse(line));
    }
    return v;
  }

  std::filesystem::path dir_;
};

TEST_F(ZmqTool, PushToPullWithTags) {
  auto sub = std::async(std::launch::async, [&] {
    return tool({"sub", endpoint(), "--socket", "pull", "--bind", "--tags",
                 "--format", "cs16", "--count", "5", "--output",
                 path("payload")});
  });
  ASSERT_TRUE(bound());
  Result p = tool({"pub",
                   endpoint(),
                   "--socket",
                   "push",
                   "--connect",
                   "--tags",
                   "--format",
                   "cs16",
                   "--items",
                   "250",
                   "--per-message",
                   "100",
                   "--start",
                   "1000",
                   "--tag",
                   "1000:rx_time:time:1500000000",
                   "--tag",
                   "1150:rx_freq:double:2.5e9",
                   "--tag-only",
                   "1200:rx_error:json:{\"type\":\"dict\",\"value\":{\"kind\":"
                   "{\"type\":\"symbol\",\"value\":\"overflow\"}}}",
                   "--tag",
                   "1300:late:uint64:7"});
  EXPECT_EQ(p.code, 0) << p.err;
  Result s = sub.get();
  EXPECT_EQ(s.code, 0) << s.err;
  auto msgs = lines(s.out);
  ASSERT_EQ(msgs.size(), 5u);
  EXPECT_EQ(msgs[0]["offset"], 1000);
  EXPECT_EQ(msgs[0]["n"], 100);
  EXPECT_EQ(msgs[0]["tags"][0]["key"], "rx_time");
  EXPECT_EQ(msgs[0]["tags"][0]["value"],
            json::parse(R"({"type":"tuple","value":[{"type":"uint64","value":1},
                {"type":"double","value":0.5}]})"));
  EXPECT_EQ(msgs[1]["tags"][0]["offset"], 1150);
  EXPECT_EQ(msgs[2]["offset"], 1200);
  EXPECT_EQ(msgs[2]["n"], 0);
  EXPECT_EQ(msgs[2]["tags"][0]["value"]["value"]["kind"]["value"], "overflow");
  EXPECT_EQ(msgs[3]["offset"], 1200);
  EXPECT_EQ(msgs[3]["n"], 50);
  EXPECT_EQ(msgs[4]["offset"], 1250);
  EXPECT_EQ(msgs[4]["n"], 0);
  EXPECT_EQ(msgs[4]["tags"][0]["key"], "late");

  std::string want = pattern(v1::CS16, 1000, 250);
  std::ifstream in(path("payload"), std::ios::binary);
  std::string got((std::istreambuf_iterator<char>(in)), {});
  EXPECT_EQ(got, want);
  std::string first = pattern(v1::CS16, 1000, 100);
  EXPECT_EQ(msgs[0]["crc32"],
            crc32(0, reinterpret_cast<const Bytef *>(first.data()),
                  static_cast<uInt>(first.size())));
  EXPECT_FLOAT_EQ(msgs[0]["first"][2].get<float>(), 1001 / 32767.0f);
  EXPECT_NE(s.err.find("sub: 5 messages, 250 items"), std::string::npos);
}

TEST_F(ZmqTool, PubWaitsForSubscriber) {
  auto sub = std::async(std::launch::async, [&] {
    return tool({"sub", endpoint(), "--items", "20", "--format", "cu8"});
  });
  Result p = tool({"pub", endpoint(), "--format", "cu8", "--items", "20",
                   "--per-message", "10", "--wait-subscriber-ms", "5000"});
  EXPECT_EQ(p.code, 0) << p.err;
  Result s = sub.get();
  EXPECT_EQ(s.code, 0) << s.err;
  auto msgs = lines(s.out);
  ASSERT_EQ(msgs.size(), 2u);
  // Without the header, offsets are not known.
  EXPECT_EQ(msgs[1]["offset"], 0);
  EXPECT_EQ(msgs[1]["n"], 10);
  EXPECT_TRUE(msgs[1]["tags"].empty());
}

TEST_F(ZmqTool, CompressedPushToPull) {
  auto sub = std::async(std::launch::async, [&] {
    return tool({"sub", endpoint(), "--socket", "pull", "--bind", "--tags",
                 "--format", "cs8", "--count", "3", "--compress", "zstd",
                 "--output", path("payload")});
  });
  ASSERT_TRUE(bound());
  Result p = tool({"pub", endpoint(), "--socket", "push", "--connect", "--tags",
                   "--format", "cs8", "--items", "300", "--compress", "zstd:7",
                   "--tag", "10:rx_freq:double:2.5e9"});
  EXPECT_EQ(p.code, 0) << p.err;
  Result s = sub.get();
  EXPECT_EQ(s.code, 0) << s.err;
  auto msgs = lines(s.out);
  ASSERT_EQ(msgs.size(), 3u);
  EXPECT_EQ(msgs[2]["offset"], 200);
  EXPECT_EQ(msgs[2]["n"], 100);
  EXPECT_EQ(msgs[0]["tags"][0]["offset"], 10);
  std::ifstream in(path("payload"), std::ios::binary);
  std::string got((std::istreambuf_iterator<char>(in)), {});
  EXPECT_EQ(got, pattern(v1::CS8, 0, 300));
}

TEST_F(ZmqTool, Failures) {
  EXPECT_EQ(tool({"pub", endpoint(), "--compress", "lz4"}).code, 2);
  EXPECT_EQ(tool({"sub", endpoint(), "--compress", "zstd:0"}).code, 2);
  EXPECT_EQ(tool({"pub", endpoint(), "--wait-subscriber-ms", "50"}).code, 1);
  EXPECT_EQ(
      tool({"sub", endpoint(), "--count", "1", "--timeout-ms", "50"}).code, 1);
  EXPECT_EQ(
      tool({"sub", endpoint(), "--items", "1", "--timeout-ms", "50"}).code, 1);
  EXPECT_EQ(tool({"sub", endpoint(), "--timeout-ms", "10"}).code, 0);
  EXPECT_EQ(tool({"pub", endpoint(), "--socket", "dealer"}).code, 2);
  EXPECT_EQ(tool({"sub", endpoint(), "--socket", "dealer"}).code, 2);
  EXPECT_EQ(tool({"sub", endpoint(), "--channels", "0"}).code, 2);
  EXPECT_EQ(tool({"pub", endpoint(), "--per-message", "0"}).code, 2);
  EXPECT_EQ(tool({"pub", endpoint(), "--format", "f64"}).code, 2);
  EXPECT_EQ(tool({"pub", endpoint(), "--tag", "0:a:bool:true"}).code, 2);
  EXPECT_EQ(tool({"sub", endpoint(), "--output", "/nonexistent/x"}).code, 2);
  EXPECT_NE(tool({}).code, 0);
  EXPECT_EQ(tool({"--help"}).code, 0);
}

TEST(Pattern, Formats) {
  std::string cf = pattern(v1::CF32, 3, 1);
  float f[2];
  std::memcpy(f, cf.data(), 8);
  EXPECT_EQ(f[0], 3.0f);
  EXPECT_EQ(f[1], -3.0f);
  std::string cs = pattern(v1::CS16, 32769, 1);
  int16_t s[2];
  std::memcpy(s, cs.data(), 4);
  EXPECT_EQ(s[0], 1);
  EXPECT_EQ(s[1], -1);
  EXPECT_EQ(pattern(v1::CS8, 130, 1), std::string("\x02\xfe", 2));
  EXPECT_EQ(pattern(v1::CU8, 257, 1), std::string("\x01\xfe", 2));
}

TEST(Json, RoundTrip) {
  for (const auto &v :
       {B(true), I(-3), U(18446744073709551615ull), D(0.25), S("x"),
        Raw(std::string("\x00\xff", 2)), C(1, -2), tuple({I(1), tuple({})}),
        dict({{"a", S("b")}, {"n", Nil()}}), Nil()}) {
    EXPECT_PRED2(wire::same, from_json(to_json(v)), v) << to_json(v).dump();
  }
  EXPECT_EQ(to_json(v1::Value()), to_json(Nil()));
  EXPECT_THROW(from_json(json::parse(R"({"type":"f32","value":1})")),
               std::invalid_argument);
  EXPECT_THROW(from_json(json::parse(R"({"type":"raw","value":"abc"})")),
               std::invalid_argument);
}

TEST(ParseTag, Types) {
  EXPECT_PRED2(wire::same, parse_tag("1:k:bool:false").value, B(false));
  EXPECT_PRED2(wire::same, parse_tag("1:k:long:-4").value, I(-4));
  EXPECT_PRED2(wire::same, parse_tag("1:k:uint64:4").value, U(4));
  EXPECT_PRED2(wire::same, parse_tag("1:k:double:0.5").value, D(0.5));
  EXPECT_PRED2(wire::same, parse_tag("1:k:symbol:a:b").value, S("a:b"));
  EXPECT_PRED2(wire::same, parse_tag("1:k:complex:1,-2").value, C(1, -2));
  wire::Tag t = parse_tag("12:rx_time:time:2250000000");
  EXPECT_EQ(t.offset, 12u);
  EXPECT_EQ(t.key, "rx_time");
  EXPECT_PRED2(wire::same, t.value, tuple({U(2), D(0.25)}));
  for (const char *bad : {"1:k:bool", "1:k:bool:yes", "1:k:complex:1",
                          "1:k:f32:1", "x:k:long:1"}) {
    EXPECT_ANY_THROW(parse_tag(bad)) << bad;
  }
}

TEST(ParseFormat, Names) {
  EXPECT_EQ(parse_format("cf32"), v1::CF32);
  EXPECT_EQ(parse_format("cs16"), v1::CS16);
  EXPECT_EQ(parse_format("cs8"), v1::CS8);
  EXPECT_EQ(parse_format("cu8"), v1::CU8);
  EXPECT_THROW(parse_format("CF32"), std::invalid_argument);
}

} // namespace
} // namespace sdrstream::zmqtool
