#include "sdrstreamd/rtlsdr_model.hpp"
#include "sdrstreamd/soapy_device.hpp"
#include "test_util.hpp"

#include <gtest/gtest.h>

#include <optional>
#include <vector>

using namespace sdrstream::test;
using sdrstreamd::rtl_model;
using sdrstreamd::rtl_usb_strings;
using sdrstreamd::SoapyDevice;
using sdrstreamd::UsbStrings;

namespace {

// A simulator presenting what SoapyRTLSDR reports for an RTL-SDR Blog V4.
const std::string kV4Args =
    "driver=sdrstream_sim,driver_key=RTLSDR,hardware_key=R828D,"
    "freq_range=24e6:1764e6,tune_range=0:1766e6,rx_channels=1,tx_channels=0";

v1::RadioOpen open_args(const std::string &args) {
  v1::RadioOpen o;
  o.set_driver_args(args);
  return o;
}

std::optional<UsbStrings> no_lookup(uint32_t) {
  ADD_FAILURE() << "unexpected USB string lookup";
  return std::nullopt;
}

} // namespace

TEST(RtlModel, MatchesManufacturerAndProductExactly) {
  const auto v4 = rtl_model({"RTLSDRBlog", "Blog V4", "00000001"});
  ASSERT_TRUE(v4);
  EXPECT_EQ(v4->name, "RTL-SDR Blog V4");
  EXPECT_DOUBLE_EQ(v4->min_freq, 500e3);
  EXPECT_DOUBLE_EQ(v4->max_freq, 1766e6);
  EXPECT_FALSE(rtl_model({"RTLSDRBlog", "Blog V3", "1"}));
  EXPECT_FALSE(rtl_model({"Realtek", "RTL2838UHIDIR", "00000001"}));
  EXPECT_FALSE(rtl_model({"rtlsdrblog", "blog v4", ""}));
  EXPECT_FALSE(rtl_model({}));
}

TEST(RtlUsbStrings, FromHardwareInfoOrIndexLookup) {
  EXPECT_FALSE(rtl_usb_strings("uhd", {{"product", "Blog V4"}}, no_lookup));
  EXPECT_FALSE(rtl_usb_strings("sdrstream_sim", {{"index", "0"}}, no_lookup));

  const auto reported = rtl_usb_strings(
      "RTLSDR", {{"manufacturer", "RTLSDRBlog"}, {"product", "Blog V4"}},
      no_lookup);
  ASSERT_TRUE(reported);
  EXPECT_EQ(reported->manufacturer, "RTLSDRBlog");
  EXPECT_EQ(reported->product, "Blog V4");
  EXPECT_EQ(reported->serial, "");

  std::vector<uint32_t> asked;
  const auto lookup = [&](uint32_t index) -> std::optional<UsbStrings> {
    asked.push_back(index);
    if (index == 3) {
      return UsbStrings{"RTLSDRBlog", "Blog V4", "42"};
    }
    return std::nullopt;
  };
  const auto looked_up = rtl_usb_strings(
      "RTLSDR", {{"origin", "https://example.invalid"}, {"index", "3"}},
      lookup);
  ASSERT_TRUE(looked_up);
  EXPECT_EQ(looked_up->serial, "42");
  EXPECT_FALSE(rtl_usb_strings("rtlsdr", {{"index", "1"}}, lookup));
  EXPECT_EQ(asked, (std::vector<uint32_t>{3, 1}));
  for (const auto *bad : {"", "x", "1x", "-1"}) {
    EXPECT_FALSE(rtl_usb_strings("rtlsdr", {{"index", bad}}, lookup)) << bad;
  }
  EXPECT_FALSE(rtl_usb_strings("rtlsdr", {}, lookup));
  EXPECT_EQ(asked.size(), 2u);
}

TEST(RtlUsbStrings, LibrtlsdrReportsNoDeviceAtAnAbsentIndex) {
  EXPECT_FALSE(sdrstreamd::librtlsdr_usb_strings(1000));
}

TEST(RtlModelDevice, BlogV4ReportsItsTunableRange) {
  SoapyDevice dev(open_args(kV4Args + ",serial=v4-info,manufacturer=RTLSDRBlog,"
                                      "product=Blog V4"),
                  no_lookup);
  const auto info = dev.info();
  EXPECT_EQ(info.hardware_key(), "R828D");
  EXPECT_EQ(info.hardware_info().at("model"), "RTL-SDR Blog V4");
  EXPECT_EQ(info.hardware_info().at("product"), "Blog V4");
  EXPECT_EQ(info.hardware_info().at("serial"), "v4-info");
  ASSERT_EQ(info.channels_size(), 1);
  ASSERT_EQ(info.channels(0).freq_ranges_size(), 1);
  EXPECT_DOUBLE_EQ(info.channels(0).freq_ranges(0).min(), 500e3);
  EXPECT_DOUBLE_EQ(info.channels(0).freq_ranges(0).max(), 1766e6);

  v1::Tune t;
  t.set_freq(7.1e6);
  const auto r = dev.tune(t, std::nullopt);
  ASSERT_EQ(r.results_size(), 1);
  EXPECT_DOUBLE_EQ(r.results(0).centre(), 7.1e6);
  dev.close();
}

TEST(RtlModelDevice, WithoutUsbStringsTheDriverRangeStands) {
  std::vector<uint32_t> asked;
  SoapyDevice dev(open_args(kV4Args + ",serial=v4-lookup"),
                  [&](uint32_t index) -> std::optional<UsbStrings> {
                    asked.push_back(index);
                    return std::nullopt;
                  });
  EXPECT_TRUE(asked.empty());
  const auto info = dev.info();
  EXPECT_EQ(info.hardware_info().count("model"), 0u);
  EXPECT_DOUBLE_EQ(info.channels(0).freq_ranges(0).min(), 24e6);
  dev.close();
}

TEST(RtlModelDevice, OtherRtlDonglesKeepTheDriverRange) {
  SoapyDevice dev(open_args(kV4Args + ",serial=v3,manufacturer=RTLSDRBlog,"
                                      "product=Blog V3"),
                  no_lookup);
  const auto info = dev.info();
  EXPECT_EQ(info.hardware_info().count("model"), 0u);
  EXPECT_EQ(info.hardware_info().at("manufacturer"), "RTLSDRBlog");
  EXPECT_DOUBLE_EQ(info.channels(0).freq_ranges(0).min(), 24e6);
  EXPECT_DOUBLE_EQ(info.channels(0).freq_ranges(0).max(), 1764e6);
  dev.close();
}
