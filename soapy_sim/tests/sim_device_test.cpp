#include "sim_signal.hpp"

#include <SoapySDR/Device.hpp>
#include <SoapySDR/Errors.hpp>
#include <SoapySDR/Formats.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <chrono>
#include <complex>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <stdexcept>
#include <string>
#include <thread>
#include <unistd.h>
#include <vector>

using namespace sdrstream::sim;
using Clock = std::chrono::steady_clock;

namespace {

constexpr double kRate = 10e6;
constexpr size_t kMtu = 2040;
constexpr long kTimeoutUs = 200000;
constexpr long long kMs = 1000000;

using Samples = std::vector<std::complex<float>>;

struct Read {
  int ret = 0;
  int flags = 0;
  long long timeNs = 0;
  std::vector<Samples> channels;
};

class SimDeviceTest : public ::testing::Test {
protected:
  void SetUp() override { dev = make(""); }

  void TearDown() override {
    for (auto *s : streams) {
      dev->closeStream(s);
    }
    SoapySDR::Device::unmake(dev);
  }

  static SoapySDR::Device *make(const std::string &extra) {
    return SoapySDR::Device::make("driver=sdrstream_sim" +
                                  (extra.empty() ? "" : "," + extra));
  }

  SoapySDR::Stream *rx(const std::vector<size_t> &channels = {0},
                       const std::string &format = SOAPY_SDR_CF32) {
    for (const auto ch : channels) {
      dev->setSampleRate(SOAPY_SDR_RX, ch, kRate);
    }
    auto *s = dev->setupStream(SOAPY_SDR_RX, format, channels);
    streams.push_back(s);
    return s;
  }

  SoapySDR::Stream *tx(const std::vector<size_t> &channels = {0}) {
    for (const auto ch : channels) {
      dev->setSampleRate(SOAPY_SDR_TX, ch, kRate);
    }
    auto *s = dev->setupStream(SOAPY_SDR_TX, SOAPY_SDR_CS16, channels);
    streams.push_back(s);
    return s;
  }

  Read read(SoapySDR::Stream *s, size_t nch, size_t n = kMtu,
            long timeoutUs = kTimeoutUs) {
    Read r;
    r.channels.assign(nch, Samples(n));
    std::vector<void *> buffs;
    for (auto &c : r.channels) {
      buffs.push_back(c.data());
    }
    r.ret = dev->readStream(s, buffs.data(), n, r.flags, r.timeNs, timeoutUs);
    for (auto &c : r.channels) {
      c.resize(std::max(r.ret, 0));
    }
    return r;
  }

  // Reads a whole burst, checking timestamps are contiguous.
  std::vector<Read> readBurst(SoapySDR::Stream *s, size_t nch) {
    std::vector<Read> reads;
    while (true) {
      auto r = read(s, nch);
      if (r.ret <= 0) {
        reads.push_back(std::move(r));
        return reads;
      }
      if (!reads.empty()) {
        const auto &p = reads.back();
        EXPECT_EQ(sampleIndexAt(r.timeNs, kRate),
                  sampleIndexAt(p.timeNs, kRate) + p.ret);
      }
      const bool end = (r.flags & SOAPY_SDR_END_BURST) != 0;
      reads.push_back(std::move(r));
      if (end) {
        return reads;
      }
    }
  }

  static size_t total(const std::vector<Read> &reads) {
    size_t n = 0;
    for (const auto &r : reads) {
      n += static_cast<size_t>(std::max(r.ret, 0));
    }
    return n;
  }

  static void expectTone(const Read &r, size_t pos, size_t channel,
                         std::int64_t lag = 0, double tone = 100e3) {
    const auto n0 = sampleIndexAt(r.timeNs, kRate);
    for (size_t i = 0; i < r.channels[pos].size(); ++i) {
      const auto want = toneSample(
          channel, n0 + static_cast<std::int64_t>(i) - lag, kRate, tone);
      ASSERT_NEAR(r.channels[pos][i].real(), want.real(), 1e-5) << i;
      ASSERT_NEAR(r.channels[pos][i].imag(), want.imag(), 1e-5) << i;
    }
  }

  long long now() { return dev->getHardwareTime(""); }

  SoapySDR::Device *dev = nullptr;
  std::vector<SoapySDR::Stream *> streams;
};

TEST_F(SimDeviceTest, EnumeratesAndAppliesArgs) {
  const auto found = SoapySDR::Device::enumerate("driver=sdrstream_sim");
  ASSERT_EQ(found.size(), 1U);
  EXPECT_EQ(found[0].at("serial"), "sim0");
  EXPECT_EQ(SoapySDR::Device::enumerate("driver=sdrstream_sim,serial=x")[0].at(
                "serial"),
            "x");
  EXPECT_EQ(dev->getDriverKey(), "sdrstream_sim");
  EXPECT_EQ(dev->getHardwareKey(), "sim");
  EXPECT_EQ(dev->getNumChannels(SOAPY_SDR_RX), 2U);
  EXPECT_EQ(dev->getNumChannels(SOAPY_SDR_TX), 2U);
  EXPECT_TRUE(dev->getFullDuplex(SOAPY_SDR_RX, 0));
  EXPECT_EQ(dev->getChannelInfo(SOAPY_SDR_TX, 1).at("name"), "TX1");
  auto *other =
      make("rx_channels=4,tx_channels=1,serial=abc,self_test=true,pair_skew=1");
  EXPECT_EQ(other->getNumChannels(SOAPY_SDR_RX), 4U);
  EXPECT_EQ(other->getNumChannels(SOAPY_SDR_TX), 1U);
  EXPECT_EQ(other->getHardwareInfo().at("serial"), "abc");
  EXPECT_EQ(other->readSetting("self_test"), "true");
  EXPECT_EQ(other->readSetting("pair_skew"), "1");
  SoapySDR::Device::unmake(other);
}

TEST_F(SimDeviceTest, FrequencyIsQuantisedAndSplit) {
  dev->setFrequency(SOAPY_SDR_RX, 0, 433.92e6 + 0.4);
  EXPECT_EQ(dev->getFrequency(SOAPY_SDR_RX, 0), 433.92e6);
  dev->setFrequency(SOAPY_SDR_RX, 1, 100e6 + 0.3, {{"OFFSET", "250e3"}});
  EXPECT_EQ(dev->getFrequency(SOAPY_SDR_RX, 1, "RF"), 100.25e6);
  EXPECT_EQ(dev->getFrequency(SOAPY_SDR_RX, 1, "BB"), -250e3);
  EXPECT_EQ(dev->getFrequency(SOAPY_SDR_RX, 1), 100e6);
  dev->setFrequency(SOAPY_SDR_TX, 0, "RF", 915e6);
  dev->setFrequency(SOAPY_SDR_TX, 0, "BB", 250e3);
  EXPECT_EQ(dev->getFrequency(SOAPY_SDR_TX, 0), 915.25e6);
  dev->setFrequency(SOAPY_SDR_TX, 0, 1e3);
  EXPECT_EQ(dev->getFrequency(SOAPY_SDR_TX, 0, "RF"), 10e6);
  EXPECT_THROW(dev->setFrequency(SOAPY_SDR_RX, 0, "LO", 1e6),
               std::invalid_argument);
  EXPECT_THROW(dev->getFrequency(SOAPY_SDR_RX, 0, "LO"), std::invalid_argument);
  EXPECT_THROW(dev->getFrequencyRange(SOAPY_SDR_RX, 0, "LO"),
               std::invalid_argument);
  const auto names = dev->listFrequencies(SOAPY_SDR_RX, 0);
  EXPECT_EQ(names, (std::vector<std::string>{"RF", "BB"}));
  EXPECT_EQ(dev->getFrequencyRange(SOAPY_SDR_RX, 0, "RF")[0].maximum(), 6e9);
  dev->setSampleRate(SOAPY_SDR_RX, 0, 2e6);
  EXPECT_EQ(dev->getFrequencyRange(SOAPY_SDR_RX, 0, "BB")[0].maximum(), 1e6);
  EXPECT_THROW(dev->setFrequency(SOAPY_SDR_RX, 2, 1e9), std::out_of_range);
}

TEST_F(SimDeviceTest, EmulatesAnotherDriversIdentityAndRanges) {
  EXPECT_EQ(dev->getHardwareInfo().count("manufacturer"), 0U);
  auto *rtl = make("serial=v4,driver_key=RTLSDR,hardware_key=R828D,"
                   "manufacturer=RTLSDRBlog,product=Blog V4,"
                   "freq_range=24e6:1764e6,tune_range=0:1766e6");
  EXPECT_EQ(rtl->getDriverKey(), "RTLSDR");
  EXPECT_EQ(rtl->getHardwareKey(), "R828D");
  const auto info = rtl->getHardwareInfo();
  EXPECT_EQ(info.at("manufacturer"), "RTLSDRBlog");
  EXPECT_EQ(info.at("product"), "Blog V4");
  const auto range = rtl->getFrequencyRange(SOAPY_SDR_RX, 0);
  ASSERT_EQ(range.size(), 1U);
  EXPECT_EQ(range[0].minimum(), 24e6);
  EXPECT_EQ(range[0].maximum(), 1764e6);
  rtl->setFrequency(SOAPY_SDR_RX, 0, 7.1e6);
  EXPECT_EQ(rtl->getFrequency(SOAPY_SDR_RX, 0), 7.1e6);
  rtl->setFrequency(SOAPY_SDR_RX, 0, "RF", 2e9);
  EXPECT_EQ(rtl->getFrequency(SOAPY_SDR_RX, 0, "RF"), 1766e6);
  SoapySDR::Device::unmake(rtl);

  auto *narrow = make("serial=narrow,freq_range=50e6:60e6");
  narrow->setFrequency(SOAPY_SDR_RX, 0, 1e6);
  EXPECT_EQ(narrow->getFrequency(SOAPY_SDR_RX, 0, "RF"), 50e6);
  SoapySDR::Device::unmake(narrow);
  EXPECT_THROW(make("serial=bad,freq_range=24e6"), std::exception);
  EXPECT_THROW(make("serial=bad,tune_range=2e6:1e6"), std::exception);
}

TEST_F(SimDeviceTest, RateBandwidthAndClocks) {
  dev->setSampleRate(SOAPY_SDR_RX, 0, 1234567);
  EXPECT_EQ(dev->getSampleRate(SOAPY_SDR_RX, 0), 1235000);
  dev->setSampleRate(SOAPY_SDR_RX, 0, 1e9);
  EXPECT_EQ(dev->getSampleRate(SOAPY_SDR_RX, 0), 61.44e6);
  EXPECT_EQ(dev->getSampleRateRange(SOAPY_SDR_RX, 0)[0].step(), 1e3);
  EXPECT_FALSE(dev->listSampleRates(SOAPY_SDR_RX, 0).empty());
  EXPECT_EQ(dev->getBandwidth(SOAPY_SDR_RX, 0), 61.44e6);
  dev->setBandwidth(SOAPY_SDR_RX, 0, 5e6);
  EXPECT_EQ(dev->getBandwidth(SOAPY_SDR_RX, 0), 5e6);
  dev->setBandwidth(SOAPY_SDR_RX, 0, 1);
  EXPECT_EQ(dev->getBandwidth(SOAPY_SDR_RX, 0), 200e3);
  EXPECT_EQ(dev->getBandwidthRange(SOAPY_SDR_RX, 0)[0].maximum(), 56e6);
  dev->setMasterClockRate(16e6);
  EXPECT_EQ(dev->getMasterClockRate(), 16e6);
  dev->setClockSource("external");
  EXPECT_EQ(dev->getClockSource(), "external");
  dev->setTimeSource("external");
  EXPECT_EQ(dev->getTimeSource(), "external");
  EXPECT_THROW(dev->setClockSource("gpsdo"), std::invalid_argument);
  EXPECT_THROW(dev->setTimeSource("gpsdo"), std::invalid_argument);
  EXPECT_EQ(dev->listClockSources().size(), 2U);
  EXPECT_EQ(dev->listTimeSources().size(), 2U);
}

TEST_F(SimDeviceTest, GainsAntennasAndCorrections) {
  dev->setGain(SOAPY_SDR_RX, 0, 50.3);
  EXPECT_EQ(dev->getGain(SOAPY_SDR_RX, 0), 50.5);
  EXPECT_EQ(dev->getGain(SOAPY_SDR_RX, 0, "LNA"), 30.0);
  EXPECT_EQ(dev->getGain(SOAPY_SDR_RX, 0, "VGA"), 20.5);
  dev->setGain(SOAPY_SDR_RX, 0, "VGA", 100);
  EXPECT_EQ(dev->getGain(SOAPY_SDR_RX, 0, "VGA"), 40.0);
  dev->setGain(SOAPY_SDR_RX, 0, "LNA", 3.1);
  EXPECT_EQ(dev->getGain(SOAPY_SDR_RX, 0), 43.0);
  EXPECT_THROW(dev->setGain(SOAPY_SDR_RX, 0, "PGA", 1), std::invalid_argument);
  EXPECT_THROW(dev->getGain(SOAPY_SDR_RX, 0, "PGA"), std::invalid_argument);
  EXPECT_EQ(dev->getGainRange(SOAPY_SDR_RX, 0).maximum(), 70.0);
  EXPECT_EQ(dev->getGainRange(SOAPY_SDR_RX, 0, "LNA").maximum(), 30.0);
  EXPECT_EQ(dev->listGains(SOAPY_SDR_RX, 0),
            (std::vector<std::string>{"LNA", "VGA"}));
  EXPECT_TRUE(dev->hasGainMode(SOAPY_SDR_RX, 0));
  dev->setGainMode(SOAPY_SDR_RX, 0, true);
  EXPECT_TRUE(dev->getGainMode(SOAPY_SDR_RX, 0));
  EXPECT_FALSE(dev->getGainMode(SOAPY_SDR_RX, 1));
  EXPECT_EQ(dev->getAntenna(SOAPY_SDR_RX, 0), "RX1");
  dev->setAntenna(SOAPY_SDR_RX, 0, "RX2");
  EXPECT_EQ(dev->getAntenna(SOAPY_SDR_RX, 0), "RX2");
  EXPECT_EQ(dev->getAntenna(SOAPY_SDR_TX, 0), "TX1");
  EXPECT_THROW(dev->setAntenna(SOAPY_SDR_TX, 0, "RX2"), std::invalid_argument);
  EXPECT_TRUE(dev->hasFrequencyCorrection(SOAPY_SDR_RX, 0));
  dev->setFrequencyCorrection(SOAPY_SDR_RX, 0, 1.5);
  EXPECT_EQ(dev->getFrequencyCorrection(SOAPY_SDR_RX, 0), 1.5);
}

TEST_F(SimDeviceTest, HardwareTimeAdvancesAndSets) {
  EXPECT_TRUE(dev->hasHardwareTime());
  EXPECT_TRUE(dev->hasHardwareTime("PPS"));
  EXPECT_FALSE(dev->hasHardwareTime("GPS"));
  dev->setHardwareTime(5000 * kMs);
  const auto a = now();
  EXPECT_GE(a, 5000 * kMs);
  EXPECT_LT(a, 5100 * kMs);
  std::this_thread::sleep_for(std::chrono::milliseconds(20));
  EXPECT_GE(now() - a, 20 * kMs);
  EXPECT_THROW(dev->setHardwareTime(0, "GPS"), std::invalid_argument);
}

TEST_F(SimDeviceTest, PpsSetsTimeAtNextWholeSecond) {
  dev->setHardwareTime(1000 * kMs - 50 * kMs);
  dev->setHardwareTime(7000 * kMs, "PPS");
  EXPECT_LT(now(), 1000 * kMs);
  std::this_thread::sleep_for(std::chrono::milliseconds(100));
  const auto t = now();
  EXPECT_GE(t, 7000 * kMs);
  EXPECT_LT(t, 7200 * kMs);
}

TEST_F(SimDeviceTest, CommandTime) {
  dev->setHardwareTime(123, "CMD");
  EXPECT_EQ(dev->getHardwareTime("CMD"), 123);
  dev->setCommandTime(0);
  EXPECT_EQ(dev->getHardwareTime("CMD"), 0);
}

TEST_F(SimDeviceTest, StreamFormats) {
  double fullScale = 0;
  EXPECT_EQ(dev->getNativeStreamFormat(SOAPY_SDR_RX, 0, fullScale),
            SOAPY_SDR_CS16);
  EXPECT_EQ(fullScale, 32767.0);
  EXPECT_EQ(dev->getStreamFormats(SOAPY_SDR_RX, 0).size(), 3U);
  EXPECT_THROW(dev->setupStream(SOAPY_SDR_RX, SOAPY_SDR_CU8, {0}),
               std::invalid_argument);
  EXPECT_THROW(dev->setupStream(SOAPY_SDR_RX, SOAPY_SDR_CF32, {5}),
               std::out_of_range);
  auto *s = rx();
  EXPECT_EQ(dev->getStreamMTU(s), kMtu);
}

TEST_F(SimDeviceTest, ContinuousStreamIsContiguousAndDeterministic) {
  auto *s = rx();
  EXPECT_EQ(read(s, 1, kMtu, 10000).ret, SOAPY_SDR_TIMEOUT);
  ASSERT_EQ(dev->activateStream(s), 0);
  const auto t0 = now();
  Read prev;
  for (int i = 0; i < 20; ++i) {
    auto r = read(s, 1, 3 * kMtu);
    ASSERT_GT(r.ret, 0);
    EXPECT_LE(static_cast<size_t>(r.ret), kMtu);
    EXPECT_EQ(r.flags, SOAPY_SDR_HAS_TIME);
    if (i == 0) {
      EXPECT_NEAR(static_cast<double>(r.timeNs), static_cast<double>(t0),
                  50.0 * kMs);
    } else {
      EXPECT_EQ(sampleIndexAt(r.timeNs, kRate),
                sampleIndexAt(prev.timeNs, kRate) + prev.ret);
    }
    EXPECT_LE(r.timeNs, now());
    expectTone(r, 0, 0);
    prev = std::move(r);
  }
  EXPECT_EQ(dev->deactivateStream(s), 0);
  EXPECT_EQ(read(s, 1, kMtu, 10000).ret, SOAPY_SDR_TIMEOUT);
}

TEST_F(SimDeviceTest, IntegerFormatsMatchSignal) {
  for (const auto *format : {SOAPY_SDR_CS16, SOAPY_SDR_CS8}) {
    const bool cs8 = std::string(format) == SOAPY_SDR_CS8;
    dev->setSampleRate(SOAPY_SDR_RX, 0, kRate);
    auto *s = dev->setupStream(SOAPY_SDR_RX, format, {0});
    dev->activateStream(s, SOAPY_SDR_END_BURST, 0, 500);
    std::vector<std::int16_t> wide(1000);
    std::vector<std::int8_t> narrow(1000);
    void *buf = cs8 ? static_cast<void *>(narrow.data()) : wide.data();
    int flags = 0;
    long long t = 0;
    const int ret = dev->readStream(s, &buf, 500, flags, t, kTimeoutUs);
    ASSERT_EQ(ret, 500);
    const auto fmt = parseFormat(format);
    const double tol = cs8 ? 1.0 / 127 : 1.0 / 32767;
    for (int i = 0; i < ret; ++i) {
      const auto want =
          toneSample(0, sampleIndexAt(t, kRate) + i, kRate, 100e3);
      const auto got = loadSample(fmt, buf, static_cast<size_t>(i));
      ASSERT_NEAR(got.real(), want.real(), tol);
      ASSERT_NEAR(got.imag(), want.imag(), tol);
    }
    dev->closeStream(s);
  }
}

TEST_F(SimDeviceTest, TimedStartBeginsAtRequestedSample) {
  auto *s = rx();
  const long long start = now() + 20 * kMs;
  dev->activateStream(s, SOAPY_SDR_HAS_TIME, start, 0);
  EXPECT_EQ(read(s, 1, kMtu, 1000).ret, SOAPY_SDR_TIMEOUT);
  const auto r = read(s, 1);
  ASSERT_GT(r.ret, 0);
  EXPECT_EQ(r.timeNs, sampleTime(sampleIndexAt(start, kRate), kRate));
  EXPECT_GE(now(), r.timeNs);
}

TEST_F(SimDeviceTest, NewContinuousCommandRestartsStream) {
  auto *s = rx();
  dev->activateStream(s);
  ASSERT_GT(read(s, 1).ret, 0);
  const long long start = now() + 10 * kMs;
  dev->activateStream(s, SOAPY_SDR_HAS_TIME, start, 0);
  const auto r = read(s, 1);
  ASSERT_GT(r.ret, 0);
  EXPECT_EQ(r.timeNs, sampleTime(sampleIndexAt(start, kRate), kRate));
}

TEST_F(SimDeviceTest, NumSampsAndDone) {
  auto *s = rx();
  dev->activateStream(s, SOAPY_SDR_END_BURST, 0, 5000);
  const auto reads = readBurst(s, 1);
  EXPECT_EQ(total(reads), 5000U);
  EXPECT_TRUE(reads.back().flags & SOAPY_SDR_END_BURST);
  for (size_t i = 0; i + 1 < reads.size(); ++i) {
    EXPECT_FALSE(reads[i].flags & SOAPY_SDR_END_BURST);
  }
  EXPECT_EQ(read(s, 1, kMtu, 10000).ret, SOAPY_SDR_TIMEOUT);
}

TEST_F(SimDeviceTest, QueuedBurstsRunInOrder) {
  auto *s = rx();
  const long long start = now() + 10 * kMs;
  dev->activateStream(s, SOAPY_SDR_END_BURST | SOAPY_SDR_HAS_TIME, start, 100);
  dev->activateStream(s, SOAPY_SDR_END_BURST | SOAPY_SDR_HAS_TIME,
                      start + 5 * kMs, 100);
  const auto a = readBurst(s, 1);
  const auto b = readBurst(s, 1);
  EXPECT_EQ(a.front().timeNs, sampleTime(sampleIndexAt(start, kRate), kRate));
  EXPECT_EQ(b.front().timeNs,
            sampleTime(sampleIndexAt(start + 5 * kMs, kRate), kRate));
}

TEST_F(SimDeviceTest, ChainedBurstsAreGapless) {
  auto *s = rx();
  dev->activateStream(s, 0, 0, 3000);
  dev->activateStream(s, 0, 0, 3000);
  dev->activateStream(s, SOAPY_SDR_END_BURST, 0, 3000);
  const auto reads = readBurst(s, 1);
  EXPECT_EQ(total(reads), 9000U);
  EXPECT_TRUE(reads.back().flags & SOAPY_SDR_END_BURST);
  EXPECT_EQ(dev->readSetting("last_error"), "");
}

TEST_F(SimDeviceTest, BrokenChainIsReported) {
  auto *s = rx();
  dev->activateStream(s, 0, 0, 3000);
  const auto reads = readBurst(s, 1);
  EXPECT_EQ(total(reads), 3000U);
  EXPECT_EQ(reads.back().ret, SOAPY_SDR_STREAM_ERROR);
  EXPECT_EQ(dev->readSetting("last_error"), "broken_chain");
  size_t mask = 0;
  int flags = 0;
  long long t = 0;
  EXPECT_EQ(dev->readStreamStatus(s, mask, flags, t, 1000),
            SOAPY_SDR_STREAM_ERROR);
  EXPECT_EQ(dev->readStreamStatus(s, mask, flags, t, 1000), SOAPY_SDR_TIMEOUT);
  EXPECT_EQ(read(s, 1, kMtu, 10000).ret, SOAPY_SDR_TIMEOUT);
}

TEST_F(SimDeviceTest, LateCommandIsReported) {
  auto *s = rx();
  const long long late = now() - kMs;
  dev->activateStream(s, SOAPY_SDR_HAS_TIME | SOAPY_SDR_END_BURST, late, 100);
  const auto r = read(s, 1);
  EXPECT_EQ(r.ret, SOAPY_SDR_TIME_ERROR);
  EXPECT_EQ(r.flags, SOAPY_SDR_HAS_TIME);
  EXPECT_EQ(r.timeNs, late);
  EXPECT_EQ(dev->readSetting("last_error"), "late");
  EXPECT_EQ(read(s, 1, kMtu, 10000).ret, SOAPY_SDR_TIMEOUT);
}

TEST_F(SimDeviceTest, FinishEndsChainAtLastRequestedSample) {
  auto *s = rx();
  dev->activateStream(s, 0, 0, 4000);
  dev->activateStream(s, 0, 0, 4000);
  ASSERT_GT(read(s, 1).ret, 0);
  dev->deactivateStream(s, SOAPY_SDR_END_BURST, 0);
  auto reads = readBurst(s, 1);
  EXPECT_EQ(total(reads) + kMtu, 4000U);
  EXPECT_TRUE(reads.back().flags & SOAPY_SDR_END_BURST);
  EXPECT_EQ(read(s, 1, kMtu, 10000).ret, SOAPY_SDR_TIMEOUT);
  EXPECT_EQ(dev->readSetting("last_error"), "");
}

TEST_F(SimDeviceTest, MultiChannelIsSampleAligned) {
  auto *s = rx({0, 1});
  dev->activateStream(s, SOAPY_SDR_END_BURST, 0, 3000);
  for (const auto &r : readBurst(s, 2)) {
    expectTone(r, 0, 0);
    expectTone(r, 1, 1);
  }
}

TEST_F(SimDeviceTest, PairSkewDelaysSecondChannel) {
  dev->writeSetting("pair_skew", "1");
  auto *s = rx({0, 1});
  dev->activateStream(s, SOAPY_SDR_END_BURST, 0, 1000);
  const auto r = read(s, 2);
  ASSERT_EQ(r.ret, 1000);
  expectTone(r, 0, 0);
  expectTone(r, 1, 1, 1);
}

TEST_F(SimDeviceTest, SelfTestIsIdenticalAcrossChannels) {
  dev->writeSetting("self_test", "true");
  auto *s = rx({0, 1});
  dev->activateStream(s, SOAPY_SDR_END_BURST, 0, 1000);
  const auto r = read(s, 2);
  ASSERT_EQ(r.ret, 1000);
  EXPECT_EQ(r.channels[0], r.channels[1]);
  const auto n0 = sampleIndexAt(r.timeNs, kRate);
  for (size_t i = 0; i < r.channels[0].size(); ++i) {
    ASSERT_EQ(r.channels[0][i].real() > 0,
              prbs15Bit(n0 + static_cast<std::int64_t>(i)));
  }
  dev->writeSetting("pair_skew", "-1");
  auto *t = rx({0, 1});
  dev->activateStream(t, SOAPY_SDR_END_BURST, 0, 1000);
  const auto q = read(t, 2);
  ASSERT_EQ(q.ret, 1000);
  EXPECT_TRUE(std::equal(q.channels[0].begin() + 1, q.channels[0].end(),
                         q.channels[1].begin()));
}

TEST_F(SimDeviceTest, RandomSkewIsSeededPerSetup) {
  auto skews = [](SoapySDR::Device *d) {
    std::vector<std::string> out;
    for (int i = 0; i < 16; ++i) {
      auto *s = d->setupStream(SOAPY_SDR_RX, SOAPY_SDR_CF32, {0, 1});
      out.push_back(d->readSetting("pair_skew"));
      d->closeStream(s);
    }
    return out;
  };
  // SoapySDR caches devices by serial, so each needs its own.
  auto *a = make("serial=ra,pair_skew_random=true,skew_seed=7");
  auto *b = make("serial=rb,pair_skew_random=true,skew_seed=7");
  const auto sa = skews(a);
  EXPECT_EQ(sa, skews(b));
  EXPECT_NE(std::count(sa.begin(), sa.end(), "0"), 0);
  EXPECT_NE(std::count(sa.begin(), sa.end(), "1"), 0);
  SoapySDR::Device::unmake(a);
  SoapySDR::Device::unmake(b);

  dev->writeSetting("pair_skew_random", "true");
  dev->writeSetting("self_test", "true");
  auto *s = rx({0, 1});
  const auto skew = std::stoll(dev->readSetting("pair_skew"));
  dev->activateStream(s, SOAPY_SDR_END_BURST, 0, 500);
  const auto r = read(s, 2);
  ASSERT_EQ(r.ret, 500);
  const auto n0 = sampleIndexAt(r.timeNs, kRate);
  for (size_t i = 0; i < r.channels[1].size(); ++i) {
    ASSERT_EQ(r.channels[1][i].real() > 0,
              prbs15Bit(n0 + static_cast<std::int64_t>(i) - skew));
  }
}

TEST_F(SimDeviceTest, TimedFrequencyChangeAppliesAtCommandTime) {
  dev->writeSetting("tone_freq", "100100000");
  dev->setFrequency(SOAPY_SDR_RX, 0, 100e6);
  auto *s = rx();
  dev->activateStream(s);
  const long long at = now() + 5 * kMs;
  dev->setHardwareTime(at, "CMD");
  dev->setFrequency(SOAPY_SDR_RX, 0, 100.05e6);
  dev->setHardwareTime(0, "CMD");
  EXPECT_EQ(dev->getFrequency(SOAPY_SDR_RX, 0), 100.05e6);
  const auto change = sampleIndexAt(at, kRate);
  bool before = false;
  bool after = false;
  while (!after) {
    const auto r = read(s, 1);
    ASSERT_GT(r.ret, 0);
    const auto n0 = sampleIndexAt(r.timeNs, kRate);
    for (size_t i = 0; i < r.channels[0].size(); ++i) {
      const auto n = n0 + static_cast<std::int64_t>(i);
      const double tone = n < change ? 100e3 : 50e3;
      before |= n < change;
      after |= n >= change;
      const auto want = toneSample(0, n, kRate, tone);
      ASSERT_NEAR(r.channels[0][i].real(), want.real(), 1e-5) << n - change;
    }
  }
  EXPECT_TRUE(before);
}

TEST_F(SimDeviceTest, OverflowInjection) {
  dev->writeSetting("overflow_every", "3");
  auto *s = rx();
  dev->activateStream(s);
  const auto a = read(s, 1);
  const auto b = read(s, 1);
  const auto c = read(s, 1);
  const auto d = read(s, 1);
  ASSERT_GT(a.ret, 0);
  ASSERT_GT(b.ret, 0);
  EXPECT_EQ(c.ret, SOAPY_SDR_OVERFLOW);
  EXPECT_EQ(c.timeNs,
            sampleTime(sampleIndexAt(b.timeNs, kRate) + b.ret, kRate));
  ASSERT_GT(d.ret, 0);
  EXPECT_EQ(sampleIndexAt(d.timeNs, kRate),
            sampleIndexAt(c.timeNs, kRate) + static_cast<std::int64_t>(kMtu));
  expectTone(d, 0, 0);
  EXPECT_EQ(dev->readSetting("last_error"), "overflow");
  size_t mask = 0;
  int flags = 0;
  long long t = 0;
  EXPECT_EQ(dev->readStreamStatus(s, mask, flags, t, 1000), SOAPY_SDR_OVERFLOW);
  EXPECT_EQ(mask, 1U);
}

TEST_F(SimDeviceTest, CommandDelayHoldsReadbackAndMakesStartsLate) {
  dev->writeSetting("command_delay_us", "30000");
  auto *s = rx();
  const long long start = now() + 10 * kMs;
  const auto host0 = Clock::now();
  dev->activateStream(s, SOAPY_SDR_HAS_TIME | SOAPY_SDR_END_BURST, start, 100);
  const long long readback = now();
  EXPECT_GE(Clock::now() - host0, std::chrono::milliseconds(29));
  EXPECT_GT(readback, start);
  EXPECT_EQ(read(s, 1).ret, SOAPY_SDR_TIME_ERROR);
}

TEST_F(SimDeviceTest, SettingTimeResyncsActiveStream) {
  auto *s = rx();
  dev->activateStream(s);
  ASSERT_GT(read(s, 1).ret, 0);
  dev->setHardwareTime(50000 * kMs);
  const auto r = read(s, 1);
  ASSERT_GT(r.ret, 0);
  EXPECT_GE(r.timeNs, 50000 * kMs);
  EXPECT_LT(r.timeNs, 50100 * kMs);
}

TEST_F(SimDeviceTest, WrongDirectionIsNotSupported) {
  auto *r = rx();
  auto *t = tx();
  int flags = 0;
  long long ts = 0;
  std::vector<std::int16_t> buf(2 * kMtu);
  void *rb = buf.data();
  const void *wb = buf.data();
  EXPECT_EQ(dev->readStream(t, &rb, 10, flags, ts, 1000),
            SOAPY_SDR_NOT_SUPPORTED);
  EXPECT_EQ(dev->writeStream(r, &wb, 10, flags, 0, 1000),
            SOAPY_SDR_NOT_SUPPORTED);
}

class SimTxTest : public SimDeviceTest {
protected:
  void SetUp() override {
    SimDeviceTest::SetUp();
    path =
        std::filesystem::path(::testing::TempDir()) /
        ("sim_tx_" + std::to_string(Clock::now().time_since_epoch().count()));
    dev->writeSetting("tx_capture_path", path.string());
  }

  void TearDown() override {
    SimDeviceTest::TearDown();
    std::filesystem::remove(path);
    std::filesystem::remove(path.string() + ".1");
    std::filesystem::remove(path.string() + ".log");
  }

  static std::vector<std::int16_t> ramp(size_t n, int base) {
    std::vector<std::int16_t> v(2 * n);
    for (size_t i = 0; i < v.size(); ++i) {
      v[i] = static_cast<std::int16_t>(base + static_cast<int>(i));
    }
    return v;
  }

  static std::vector<std::int16_t> captured(const std::string &file) {
    std::ifstream in(file, std::ios::binary);
    std::vector<char> bytes((std::istreambuf_iterator<char>(in)),
                            std::istreambuf_iterator<char>());
    std::vector<std::int16_t> v(bytes.size() / 2);
    std::copy(bytes.begin(), bytes.begin() + 2 * v.size(),
              reinterpret_cast<char *>(v.data()));
    return v;
  }

  int status(SoapySDR::Stream *s, int &flags, long long &t,
             long timeoutUs = kTimeoutUs) {
    size_t mask = 0;
    return dev->readStreamStatus(s, mask, flags, t, timeoutUs);
  }

  std::filesystem::path path;
};

TEST_F(SimTxTest, BurstIsCapturedAndAcknowledged) {
  // A buffer longer than the lead lets every write complete before the burst
  // starts, so neither a slow host nor the write timeout affects it.
  const long long lead = 2000000000LL;
  dev->writeSetting("tx_buffer",
                    std::to_string(static_cast<long long>(4 * kRate)));
  auto *s = tx();
  dev->activateStream(s);
  const auto data = ramp(3 * kMtu + 10, 0);
  const long long start = dev->getHardwareTime() + lead;
  size_t sent = 0;
  while (sent < data.size() / 2) {
    const void *buf = data.data() + 2 * sent;
    int flags = SOAPY_SDR_END_BURST | (sent == 0 ? SOAPY_SDR_HAS_TIME : 0);
    const int ret = dev->writeStream(s, &buf, data.size() / 2 - sent, flags,
                                     start, kTimeoutUs);
    ASSERT_GT(ret, 0);
    EXPECT_LE(static_cast<size_t>(ret), kMtu);
    sent += static_cast<size_t>(ret);
  }
  int flags = 0;
  long long t = 0;
  EXPECT_EQ(status(s, flags, t, 500000), 0);
  EXPECT_EQ(flags, SOAPY_SDR_END_BURST | SOAPY_SDR_HAS_TIME);
  EXPECT_EQ(status(s, flags, t, 20000), SOAPY_SDR_TIMEOUT);
  EXPECT_EQ(captured(path.string()), data);
  dev->deactivateStream(s);
}

TEST_F(SimTxTest, TimedBurstStartsAtTimeAndLateIsDropped) {
  auto *s = tx();
  const auto data = ramp(100, 7);
  const void *buf = data.data();
  int flags = SOAPY_SDR_HAS_TIME | SOAPY_SDR_END_BURST;
  const long long at = now() + 5 * kMs;
  EXPECT_EQ(dev->writeStream(s, &buf, 100, flags, at, kTimeoutUs), 100);
  long long t = 0;
  EXPECT_EQ(status(s, flags, t), 0);
  EXPECT_EQ(t, sampleTime(sampleIndexAt(at, kRate) + 100, kRate));

  flags = SOAPY_SDR_HAS_TIME;
  const long long late = now() - kMs;
  EXPECT_EQ(dev->writeStream(s, &buf, 100, flags, late, kTimeoutUs), 100);
  flags = SOAPY_SDR_END_BURST;
  EXPECT_EQ(dev->writeStream(s, &buf, 100, flags, 0, kTimeoutUs), 100);
  EXPECT_EQ(status(s, flags, t), SOAPY_SDR_TIME_ERROR);
  EXPECT_EQ(t, late);
  EXPECT_EQ(dev->readSetting("last_error"), "late");
  EXPECT_EQ(captured(path.string()), data);
}

TEST_F(SimTxTest, StarvedStreamUnderflows) {
  auto *s = tx();
  dev->activateStream(s);
  const auto data = ramp(kMtu, 0);
  const void *buf = data.data();
  int flags = 0;
  EXPECT_EQ(dev->writeStream(s, &buf, kMtu, flags, 0, kTimeoutUs),
            static_cast<int>(kMtu));
  long long t = 0;
  EXPECT_EQ(status(s, flags, t), SOAPY_SDR_UNDERFLOW);
  EXPECT_EQ(flags, SOAPY_SDR_HAS_TIME);
  EXPECT_EQ(dev->readSetting("last_error"), "underflow");
  EXPECT_EQ(dev->writeStream(s, &buf, kMtu, flags, 0, kTimeoutUs),
            static_cast<int>(kMtu));
  dev->deactivateStream(s);
}

TEST_F(SimTxTest, WriterIsPacedByBuffer) {
  auto *s = tx();
  const auto data = ramp(kMtu, 0);
  const void *buf = data.data();
  int flags = SOAPY_SDR_HAS_TIME;
  const long long at = now() + 1000 * kMs;
  EXPECT_EQ(dev->writeStream(s, &buf, kMtu, flags, at, 10000),
            SOAPY_SDR_TIMEOUT);
}

TEST_F(SimTxTest, BurstAndFrequencyLogs) {
  dev->setFrequency(SOAPY_SDR_TX, 0, 915e6);
  auto *s = tx();
  const auto data = ramp(1000, 0);
  const void *buf = data.data();
  const long long at = now() + 50 * kMs;
  // A retune at the 300th sample of the burst.
  const long long retune = sampleTime(sampleIndexAt(at, kRate) + 300, kRate);
  dev->setHardwareTime(retune, "CMD");
  dev->setFrequency(SOAPY_SDR_TX, 0, 916e6);
  dev->setHardwareTime(0, "CMD");
  int flags = SOAPY_SDR_HAS_TIME | SOAPY_SDR_END_BURST;
  EXPECT_EQ(dev->writeStream(s, &buf, 1000, flags, at, kTimeoutUs), 1000);
  flags = SOAPY_SDR_END_BURST;
  EXPECT_EQ(dev->writeStream(s, &buf, 500, flags, 0, kTimeoutUs), 500);
  const auto bursts = dev->readSetting("tx_bursts");
  const auto split = bursts.find(';');
  ASSERT_NE(split, std::string::npos) << bursts;
  EXPECT_EQ(bursts.substr(0, split),
            std::to_string(sampleTime(sampleIndexAt(at, kRate), kRate)) +
                ":1000");
  EXPECT_EQ(bursts.substr(bursts.size() - 4), ":500") << bursts;
  EXPECT_EQ(dev->readSetting("tx_freq_log"), "0:915000000;300:916000000");
  const auto log = dev->readSetting("tx_bursts");
  dev->closeStream(s);
  std::ifstream in(path.string() + ".log");
  const std::string text((std::istreambuf_iterator<char>(in)),
                         std::istreambuf_iterator<char>());
  EXPECT_EQ(text,
            "tx_bursts=" + log + "\ntx_freq_log=0:915000000;300:916000000\n");
  dev->writeSetting("tx_bursts", "");
  dev->writeSetting("tx_freq_log", "");
  EXPECT_EQ(dev->readSetting("tx_bursts"), "");
  EXPECT_EQ(dev->readSetting("tx_freq_log"), "");
}

TEST_F(SimTxTest, LargerBufferRunsFurtherAhead) {
  dev->writeSetting("tx_buffer", std::to_string(20 * kMtu));
  auto *s = tx();
  const auto data = ramp(kMtu, 0);
  const void *buf = data.data();
  // 10 MTUs ahead of the device time fit the buffer at once.
  const long long at = now() + sampleTime(10 * kMtu, kRate);
  int flags = SOAPY_SDR_HAS_TIME;
  EXPECT_EQ(dev->writeStream(s, &buf, kMtu, flags, at, 1000),
            static_cast<int>(kMtu));
}

TEST_F(SimTxTest, MultiChannelCapture) {
  auto *s = tx({0, 1});
  const auto a = ramp(100, 0);
  const auto b = ramp(100, 1000);
  const void *bufs[] = {a.data(), b.data()};
  int flags = SOAPY_SDR_END_BURST;
  EXPECT_EQ(dev->writeStream(s, bufs, 100, flags, 0, kTimeoutUs), 100);
  EXPECT_EQ(captured(path.string()), a);
  EXPECT_EQ(captured(path.string() + ".1"), b);
}

TEST_F(SimDeviceTest, RegistersGpioAndSensors) {
  EXPECT_EQ(dev->listRegisterInterfaces(), (std::vector<std::string>{"sim"}));
  EXPECT_EQ(dev->readRegister("sim", 0x10), 0U);
  dev->writeRegister("sim", 0x10, 0xabcd);
  EXPECT_EQ(dev->readRegister("sim", 0x10), 0xabcdU);
  dev->writeRegister(0x20, 5);
  EXPECT_EQ(dev->readRegister(0x20), 5U);
  EXPECT_THROW(dev->writeRegister("fpga", 0, 0), std::invalid_argument);
  EXPECT_THROW(dev->readRegister("fpga", 0), std::invalid_argument);

  EXPECT_EQ(dev->listGPIOBanks(), (std::vector<std::string>{"MAIN"}));
  dev->writeGPIO("MAIN", 0xff);
  dev->writeGPIO("MAIN", 0x00, 0x0f);
  EXPECT_EQ(dev->readGPIO("MAIN"), 0xf0U);
  dev->writeGPIODir("MAIN", 0x3);
  dev->writeGPIODir("MAIN", 0x4, 0x6);
  EXPECT_EQ(dev->readGPIODir("MAIN"), 0x5U);
  EXPECT_THROW(dev->writeGPIO("AUX", 1), std::invalid_argument);
  EXPECT_THROW(dev->readGPIO("AUX"), std::invalid_argument);

  EXPECT_EQ(dev->listSensors(),
            (std::vector<std::string>{"temp", "lo_locked"}));
  EXPECT_EQ(dev->readSensor("temp"), "45.0");
  EXPECT_EQ(dev->readSensor("lo_locked"), "true");
  EXPECT_EQ(dev->getSensorInfo("temp").type, SoapySDR::ArgInfo::FLOAT);
  EXPECT_EQ(dev->getSensorInfo("lo_locked").type, SoapySDR::ArgInfo::BOOL);
  EXPECT_THROW(dev->readSensor("volts"), std::invalid_argument);
  EXPECT_EQ(dev->listSensors(SOAPY_SDR_RX, 1),
            (std::vector<std::string>{"lo_locked"}));
  EXPECT_EQ(dev->readSensor(SOAPY_SDR_RX, 1, "lo_locked"), "true");
  EXPECT_EQ(dev->getSensorInfo(SOAPY_SDR_RX, 0, "lo_locked").value, "true");
  EXPECT_THROW(dev->readSensor(SOAPY_SDR_RX, 0, "temp"), std::invalid_argument);
}

TEST_F(SimDeviceTest, SettingsRoundTrip) {
  const auto info = dev->getSettingInfo();
  ASSERT_EQ(info.size(), 20U);
  for (const auto &arg : info) {
    EXPECT_EQ(dev->readSetting(arg.key).empty(), arg.value.empty()) << arg.key;
  }
  const std::vector<std::pair<std::string, std::string>> values{
      {"overflow_every", "4"},   {"self_test", "true"},
      {"pair_skew", "-1"},       {"pair_skew_random", "true"},
      {"skew_seed", "9"},        {"command_delay_us", "5"},
      {"tx_capture_path", "/x"}, {"last_error", ""},
      {"biastee", "true"},       {"direct_samp", "2"},
      {"offset_tune", "true"},   {"digital_agc", "true"},
      {"tx_buffer", "50000"},    {"tx_bursts", ""},
      {"tx_freq_log", ""}};
  for (const auto &[k, v] : values) {
    dev->writeSetting(k, v);
    EXPECT_EQ(dev->readSetting(k), v) << k;
  }
  dev->writeSetting("self_test", "0");
  EXPECT_EQ(dev->readSetting("self_test"), "false");
  dev->writeSetting("pair_skew_random", "1");
  EXPECT_EQ(dev->readSetting("pair_skew_random"), "true");
  dev->writeSetting("tone_offset", "2500");
  EXPECT_EQ(std::stod(dev->readSetting("tone_offset")), 2500.0);
  dev->writeSetting("tone_freq", "1e9");
  EXPECT_EQ(std::stod(dev->readSetting("tone_freq")), 1e9);
  EXPECT_THROW(dev->writeSetting("self_test", "maybe"), std::invalid_argument);
  EXPECT_THROW(dev->writeSetting("direct_samp", "3"), std::invalid_argument);
  EXPECT_THROW(dev->writeSetting("tx_buffer", "10"), std::invalid_argument);
  EXPECT_THROW(dev->writeSetting("tx_bursts", "1:2"), std::invalid_argument);
  EXPECT_THROW(dev->writeSetting("nope", "1"), std::invalid_argument);
  EXPECT_THROW(dev->readSetting("nope"), std::invalid_argument);
}

TEST_F(SimDeviceTest, ToneOffsetSetsBasebandTone) {
  dev->writeSetting("tone_offset", "-250000");
  auto *s = rx();
  dev->activateStream(s, SOAPY_SDR_END_BURST, 0, 500);
  const auto r = read(s, 1);
  ASSERT_EQ(r.ret, 500);
  expectTone(r, 0, 0, 0, -250e3);
}

TEST(SimPresence, VanishesAndReturns) {
  const auto file = std::filesystem::temp_directory_path() /
                    ("sim-presence-" + std::to_string(::getpid()));
  std::filesystem::remove(file);
  const std::string args = "driver=sdrstream_sim,presence=" + file.string();
  EXPECT_TRUE(SoapySDR::Device::enumerate(args).empty());
  EXPECT_THROW(SoapySDR::Device::make(args), std::runtime_error);
  EXPECT_THROW(SoapySDR::Device::make(args + ",vanish=maybe"), std::exception);
  std::ofstream(file) << "";
  EXPECT_EQ(SoapySDR::Device::enumerate(args).size(), 1u);
  for (const auto *mode : {"error", "timeout"}) {
    std::ofstream(file) << "";
    auto *dev = SoapySDR::Device::make(args + ",vanish=" + mode);
    dev->setSampleRate(SOAPY_SDR_RX, 0, kRate);
    auto *s = dev->setupStream(SOAPY_SDR_RX, SOAPY_SDR_CF32, {0});
    ASSERT_EQ(dev->activateStream(s), 0);
    Samples buf(kMtu);
    void *buffs[] = {buf.data()};
    int flags = 0;
    long long t = 0;
    EXPECT_GT(dev->readStream(s, buffs, kMtu, flags, t, kTimeoutUs), 0);
    std::filesystem::remove(file);
    EXPECT_EQ(dev->readStream(s, buffs, kMtu, flags, t, 1000),
              std::string(mode) == "error" ? SOAPY_SDR_CORRUPTION
                                           : SOAPY_SDR_TIMEOUT);
    std::ofstream(file) << "";
    EXPECT_GT(dev->readStream(s, buffs, kMtu, flags, t, kTimeoutUs), 0);
    dev->closeStream(s);
    auto *tx = dev->setupStream(SOAPY_SDR_TX, SOAPY_SDR_CF32, {0});
    const void *out[] = {buf.data()};
    std::filesystem::remove(file);
    flags = 0;
    EXPECT_EQ(dev->writeStream(tx, out, 10, flags, 0, 1000),
              std::string(mode) == "error" ? SOAPY_SDR_CORRUPTION
                                           : SOAPY_SDR_TIMEOUT);
    std::ofstream(file) << "";
    EXPECT_EQ(dev->writeStream(tx, out, 10, flags, 0, kTimeoutUs), 10);
    dev->closeStream(tx);
    SoapySDR::Device::unmake(dev);
  }
  std::filesystem::remove(file);
}

} // namespace
