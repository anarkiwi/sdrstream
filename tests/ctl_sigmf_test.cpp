#include "sdrstream/common/sigmf.hpp"

#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <functional>
#include <sstream>
#include <unistd.h>

namespace fs = std::filesystem;
namespace sigmf = sdrstream::sigmf;
using json = nlohmann::json;

namespace {

constexpr int64_t kT0 = 1700000000LL * 1000000000LL + 123456789LL;

class SigmfTest : public ::testing::Test {
protected:
  void SetUp() override {
    const auto *info = ::testing::UnitTest::GetInstance()->current_test_info();
    dir_ = fs::temp_directory_path() /
           ("sdrstream-sigmf-" + std::string(info->name()) + "-" +
            std::to_string(getpid()));
    fs::remove_all(dir_);
    fs::create_directories(dir_);
  }
  void TearDown() override { fs::remove_all(dir_); }

  std::string slurp(const fs::path &p) {
    std::ifstream in(p);
    std::ostringstream s;
    s << in.rdbuf();
    return s.str();
  }

  // A recording with valid data of n ci16 samples and the given metadata.
  fs::path recording(const json &meta, size_t n = 4) {
    const auto base = dir_ / "r";
    std::ofstream(sigmf::data_path(base), std::ios::binary)
        << std::string(n * 4, '\0');
    std::ofstream(sigmf::meta_path(base)) << meta.dump();
    return base;
  }

  json valid() {
    return json::parse(R"({
      "global": {"core:datatype": "ci16_le", "core:version": "1.2.0",
                 "core:sample_rate": 1e6, "other:thing": [1, 2]},
      "captures": [{"core:sample_start": 0, "core:frequency": 1e8},
                   {"core:sample_start": 2,
                    "core:datetime": "2023-11-14T22:13:20.5Z"}],
      "annotations": [{"core:sample_start": 1, "core:sample_count": 1,
                       "core:label": "x", "core:freq_lower_edge": 1,
                       "core:uuid": "u"}]
    })");
  }

  std::string error_of(const json &meta, size_t n = 4) {
    try {
      sigmf::Reader r(recording(meta, n));
    } catch (const sigmf::Error &e) {
      return e.what();
    }
    return "";
  }

  fs::path dir_;
};

TEST(SigmfDatetime, FormatsAndParses) {
  EXPECT_EQ(sigmf::format_datetime(kT0), "2023-11-14T22:13:20.123456789Z");
  EXPECT_EQ(sigmf::format_datetime(0), "1970-01-01T00:00:00.000000000Z");
  EXPECT_EQ(sigmf::format_datetime(-1), "1969-12-31T23:59:59.999999999Z");
  EXPECT_EQ(sigmf::parse_datetime("2023-11-14T22:13:20.123456789Z"), kT0);
  EXPECT_EQ(sigmf::parse_datetime(sigmf::format_datetime(-1)), -1);
  EXPECT_EQ(sigmf::parse_datetime("2023-11-14T22:13:20Z"), kT0 - 123456789LL);
  EXPECT_EQ(sigmf::parse_datetime("2023-11-14T22:13:20.5Z"),
            kT0 - 123456789LL + 500000000LL);
  // Digits past nanoseconds are dropped.
  EXPECT_EQ(sigmf::parse_datetime("2023-11-14T22:13:20.1234567891Z"), kT0);
  EXPECT_EQ(sigmf::parse_datetime("2023-11-15T00:13:20.123456789+02:00"), kT0);
  EXPECT_EQ(sigmf::parse_datetime("2023-11-14T21:13:20.123456789-01:00"), kT0);
  for (const char *bad : {"", "2023-11-14", "2023-11-14T22:13:20",
                          "2023-13-14T22:13:20Z", "2023-11-14T22:13:20.Z",
                          "2023-11-14T22:13:20Zx", "2023-11-14 22:13:20Z",
                          "2023-11-14T22:13:2xZ", "2023-11-14T22:13:20+0200"}) {
    EXPECT_THROW(sigmf::parse_datetime(bad), sigmf::Error) << bad;
  }
}

TEST(SigmfPaths, BaseAndFormat) {
  EXPECT_EQ(sigmf::base_path("a/cap.sigmf-meta"), fs::path("a/cap"));
  EXPECT_EQ(sigmf::base_path("a/cap.sigmf-data"), fs::path("a/cap"));
  EXPECT_EQ(sigmf::base_path("a/cap.v2"), fs::path("a/cap.v2"));
  EXPECT_EQ(sigmf::data_path("a/cap.v2"), fs::path("a/cap.v2.sigmf-data"));
  EXPECT_EQ(sigmf::meta_path("cap"), fs::path("cap.sigmf-meta"));
  EXPECT_EQ(sigmf::format_of("cf32_le"), sdrstream::v1::CF32);
  EXPECT_EQ(sigmf::format_of("ci16_le"), sdrstream::v1::CS16);
  EXPECT_EQ(sigmf::format_of("ci8"), sdrstream::v1::CS8);
  EXPECT_EQ(sigmf::format_of("cu8"), sdrstream::v1::CU8);
  EXPECT_THROW(sigmf::format_of("rf32_le"), sigmf::Error);
}

TEST_F(SigmfTest, WriterGoldenMetadata) {
  sigmf::Global g;
  g.datatype = "ci16_le";
  g.sample_rate = 2.4e6;
  g.hw = "sdrstream_sim (sim)";
  g.recorder = "sdrstream";
  g.description = "test capture";
  g.author = "tester";
  sigmf::Writer w(dir_ / "cap.sigmf-meta", g);
  // The metadata exists from the start.
  EXPECT_TRUE(fs::exists(dir_ / "cap.sigmf-meta"));
  const int16_t samples[] = {1, -1, 2, -2, 3, -3};
  w.capture({.sample_start = 0, .frequency = 1.09e9, .datetime_ns = kT0});
  w.write(samples, 3);
  w.capture({.sample_start = 3, .frequency = 1.0905e9, .datetime_ns = {}});
  w.annotate({.sample_start = 2,
              .sample_count = {},
              .label = "overflow",
              .comment = "rx_error overflow",
              .generator = "sdrstreamctl"});
  w.annotate({.sample_start = 1,
              .sample_count = 1,
              .label = "dropped",
              .comment = {},
              .generator = {}});
  // A capture at an index already holding one updates it.
  w.capture({.sample_start = 3, .frequency = {}, .datetime_ns = kT0 + 1250});
  w.write(samples, 1);
  EXPECT_EQ(w.samples(), 4u);
  w.close();
  w.close();
  const std::string golden = R"json({
  "global": {
    "core:datatype": "ci16_le",
    "core:sample_rate": 2400000.0,
    "core:version": "1.2.0",
    "core:hw": "sdrstream_sim (sim)",
    "core:recorder": "sdrstream",
    "core:description": "test capture",
    "core:author": "tester"
  },
  "captures": [
    {
      "core:sample_start": 0,
      "core:frequency": 1090000000.0,
      "core:datetime": "2023-11-14T22:13:20.123456789Z"
    },
    {
      "core:sample_start": 3,
      "core:frequency": 1090500000.0,
      "core:datetime": "2023-11-14T22:13:20.123458039Z"
    }
  ],
  "annotations": [
    {
      "core:sample_start": 1,
      "core:sample_count": 1,
      "core:label": "dropped"
    },
    {
      "core:sample_start": 2,
      "core:label": "overflow",
      "core:comment": "rx_error overflow",
      "core:generator": "sdrstreamctl"
    }
  ]
}
)json";
  EXPECT_EQ(slurp(dir_ / "cap.sigmf-meta"), golden);
  EXPECT_EQ(fs::file_size(dir_ / "cap.sigmf-data"), 16u);
  EXPECT_FALSE(fs::exists(dir_ / "cap.sigmf-meta.tmp"));

  sigmf::Reader r(dir_ / "cap");
  EXPECT_EQ(r.format(), sdrstream::v1::CS16);
  EXPECT_EQ(r.samples(), 4u);
  EXPECT_EQ(r.item_size(), 4u);
  const auto &m = r.metadata();
  EXPECT_EQ(m.global.sample_rate, 2.4e6);
  EXPECT_EQ(m.global.hw, "sdrstream_sim (sim)");
  EXPECT_EQ(m.global.recorder, "sdrstream");
  EXPECT_EQ(m.global.description, "test capture");
  EXPECT_EQ(m.global.author, "tester");
  ASSERT_EQ(m.captures.size(), 2u);
  EXPECT_EQ(m.captures[1].datetime_ns, kT0 + 1250);
  ASSERT_EQ(m.annotations.size(), 2u);
  EXPECT_EQ(m.annotations[1].generator, "sdrstreamctl");
  EXPECT_EQ(r.capture_at(2)->sample_start, 0u);
  EXPECT_EQ(r.capture_at(3)->frequency, 1.0905e9);
  int16_t back[8] = {};
  EXPECT_EQ(r.read(back, 3), 3u);
  EXPECT_EQ(back[4], 3);
  EXPECT_EQ(back[5], -3);
  EXPECT_EQ(r.read(back, 3), 1u);
  EXPECT_EQ(back[0], 1);
  EXPECT_EQ(r.read(back, 3), 0u);
}

TEST_F(SigmfTest, MultiChannelRoundTrip) {
  sigmf::Global g;
  g.datatype = "cu8";
  g.num_channels = 2;
  {
    sigmf::Writer w(dir_ / "two", g);
    const uint8_t items[] = {1, 2, 3, 4, 5, 6, 7, 8};
    w.write(items, 2);
  }
  const auto meta = json::parse(slurp(dir_ / "two.sigmf-meta"));
  EXPECT_EQ(meta["global"]["core:num_channels"], 2);
  EXPECT_FALSE(meta["global"].contains("core:sample_rate"));
  sigmf::Reader r(dir_ / "two.sigmf-data");
  EXPECT_EQ(r.metadata().global.num_channels, 2u);
  EXPECT_EQ(r.item_size(), 4u);
  EXPECT_EQ(r.samples(), 2u);
  EXPECT_EQ(r.capture_at(0), nullptr);
}

TEST_F(SigmfTest, WriterErrors) {
  sigmf::Global g;
  g.datatype = "ri16_le";
  EXPECT_THROW(sigmf::Writer(dir_ / "x", g), sigmf::Error);
  g.datatype = "cf32_le";
  g.num_channels = 0;
  EXPECT_THROW(sigmf::Writer(dir_ / "x", g), sigmf::Error);
  g.num_channels = 1;
  EXPECT_THROW(sigmf::Writer(dir_ / "missing/dir/x", g), sigmf::Error);
}

TEST_F(SigmfTest, ReaderAcceptsValid) {
  sigmf::Reader r(recording(valid()));
  const auto &m = r.metadata();
  EXPECT_EQ(m.global.version, "1.2.0");
  ASSERT_EQ(m.captures.size(), 2u);
  EXPECT_EQ(m.captures[0].frequency, 1e8);
  EXPECT_FALSE(m.captures[0].datetime_ns);
  EXPECT_EQ(m.captures[1].datetime_ns, kT0 - 123456789LL + 500000000LL);
  ASSERT_EQ(m.annotations.size(), 1u);
  EXPECT_EQ(m.annotations[0].sample_count, 1u);
  EXPECT_EQ(m.annotations[0].label, "x");
}

TEST_F(SigmfTest, ReaderIsStrict) {
  struct Case {
    std::string why;
    std::function<void(json &)> edit;
    std::string error;
  };
  const std::vector<Case> cases = {
      {"top-level field", [](json &j) { j["extra"] = 1; }, "unknown field"},
      {"no annotations", [](json &j) { j.erase("annotations"); },
       "missing annotations"},
      {"global not an object", [](json &j) { j["global"] = 1; },
       "expected an object"},
      {"unknown core global",
       [](json &j) { j["global"]["core:sample_rat"] = 1; },
       "unknown field core:sample_rat"},
      {"no datatype", [](json &j) { j["global"].erase("core:datatype"); },
       "missing core:datatype"},
      {"datatype type", [](json &j) { j["global"]["core:datatype"] = 3; },
       "expected a string"},
      {"unsupported datatype",
       [](json &j) { j["global"]["core:datatype"] = "ri8"; },
       "unsupported ri8"},
      {"no version", [](json &j) { j["global"].erase("core:version"); },
       "missing core:version"},
      {"version", [](json &j) { j["global"]["core:version"] = "0.0.1"; },
       "unsupported 0.0.1"},
      {"rate type", [](json &j) { j["global"]["core:sample_rate"] = "1"; },
       "expected a number"},
      {"rate value", [](json &j) { j["global"]["core:sample_rate"] = 0; },
       "must be positive"},
      {"channels", [](json &j) { j["global"]["core:num_channels"] = 0; },
       "at least 1"},
      {"negative channels",
       [](json &j) { j["global"]["core:num_channels"] = -1; },
       "non-negative integer"},
      {"offset", [](json &j) { j["global"]["core:offset"] = 8; },
       "not supported"},
      {"captures type", [](json &j) { j["captures"] = json::object(); },
       "captures: expected an array"},
      {"capture start",
       [](json &j) { j["captures"][0].erase("core:sample_start"); },
       "captures[0]: missing core:sample_start"},
      {"capture start type",
       [](json &j) { j["captures"][0]["core:sample_start"] = 0.5; },
       "non-negative integer"},
      {"capture order",
       [](json &j) { j["captures"][1]["core:sample_start"] = 0; },
       "captures[1]: sample_start not after"},
      {"capture field", [](json &j) { j["captures"][0]["core:freq"] = 1; },
       "captures[0]: unknown field core:freq"},
      {"header bytes",
       [](json &j) { j["captures"][0]["core:header_bytes"] = 4; },
       "header bytes"},
      {"datetime",
       [](json &j) { j["captures"][1]["core:datetime"] = "yesterday"; },
       "captures[1].core:datetime"},
      {"capture past end",
       [](json &j) { j["captures"][1]["core:sample_start"] = 4; },
       "past the end"},
      {"annotations type", [](json &j) { j["annotations"] = 1; },
       "annotations: expected an array"},
      {"annotation order",
       [](json &j) { j["annotations"].push_back({{"core:sample_start", 0}}); },
       "not in sample order"},
      {"annotation field",
       [](json &j) { j["annotations"][0]["core:labels"] = "x"; },
       "unknown field core:labels"},
      {"annotation label type",
       [](json &j) { j["annotations"][0]["core:label"] = 1; },
       "expected a string"},
  };
  for (const auto &c : cases) {
    SCOPED_TRACE(c.why);
    auto meta = valid();
    c.edit(meta);
    EXPECT_NE(error_of(meta).find(c.error), std::string::npos)
        << error_of(meta);
  }
  EXPECT_NE(error_of(valid(), 0).find("past the end"), std::string::npos);
  // Data that is not whole samples.
  const auto base = recording(valid());
  std::ofstream(sigmf::data_path(base), std::ios::app) << "x";
  EXPECT_THROW(sigmf::Reader{base}, sigmf::Error);
  fs::remove(sigmf::data_path(base));
  EXPECT_THROW(sigmf::Reader{base}, sigmf::Error);
  std::ofstream(sigmf::meta_path(base)) << "{not json";
  EXPECT_THROW(sigmf::Reader{base}, sigmf::Error);
  EXPECT_THROW(sigmf::Reader{dir_ / "nothing"}, sigmf::Error);
  EXPECT_THROW(sigmf::from_json(json::array()), sigmf::Error);
}

} // namespace
