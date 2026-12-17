// SoapySDR device simulating a multi-channel timed radio for sdrstream tests.
#pragma once

#include "sim_adsb.hpp"
#include "sim_signal.hpp"

#include <SoapySDR/Device.hpp>

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <fstream>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace sdrstream::sim {

inline constexpr const char *kDriverKey = "sdrstream_sim";
inline constexpr std::size_t kMtu = 2040;
inline constexpr std::size_t kTxBufferSamples = 8 * kMtu;
// Entries kept in the tx_bursts and tx_freq_log settings.
inline constexpr std::size_t kTxLogEntries = 256;

// False if args name a presence file that does not exist.
bool simPresent(const SoapySDR::Kwargs &args);

class SimDevice : public SoapySDR::Device {
public:
  explicit SimDevice(const SoapySDR::Kwargs &args);
  ~SimDevice() override;

  std::string getDriverKey() const override;
  std::string getHardwareKey() const override;
  SoapySDR::Kwargs getHardwareInfo() const override;

  size_t getNumChannels(const int direction) const override;
  SoapySDR::Kwargs getChannelInfo(const int direction,
                                  const size_t channel) const override;
  bool getFullDuplex(const int direction, const size_t channel) const override;

  std::vector<std::string>
  getStreamFormats(const int direction, const size_t channel) const override;
  std::string getNativeStreamFormat(const int direction, const size_t channel,
                                    double &fullScale) const override;
  SoapySDR::Stream *setupStream(const int direction, const std::string &format,
                                const std::vector<size_t> &channels,
                                const SoapySDR::Kwargs &args) override;
  void closeStream(SoapySDR::Stream *stream) override;
  size_t getStreamMTU(SoapySDR::Stream *stream) const override;
  int activateStream(SoapySDR::Stream *stream, const int flags,
                     const long long timeNs, const size_t numElems) override;
  int deactivateStream(SoapySDR::Stream *stream, const int flags,
                       const long long timeNs) override;
  int readStream(SoapySDR::Stream *stream, void *const *buffs,
                 const size_t numElems, int &flags, long long &timeNs,
                 const long timeoutUs) override;
  int writeStream(SoapySDR::Stream *stream, const void *const *buffs,
                  const size_t numElems, int &flags, const long long timeNs,
                  const long timeoutUs) override;
  int readStreamStatus(SoapySDR::Stream *stream, size_t &chanMask, int &flags,
                       long long &timeNs, const long timeoutUs) override;

  std::vector<std::string> listAntennas(const int direction,
                                        const size_t channel) const override;
  void setAntenna(const int direction, const size_t channel,
                  const std::string &name) override;
  std::string getAntenna(const int direction,
                         const size_t channel) const override;

  bool hasFrequencyCorrection(const int direction,
                              const size_t channel) const override;
  void setFrequencyCorrection(const int direction, const size_t channel,
                              const double value) override;
  double getFrequencyCorrection(const int direction,
                                const size_t channel) const override;

  std::vector<std::string> listGains(const int direction,
                                     const size_t channel) const override;
  bool hasGainMode(const int direction, const size_t channel) const override;
  void setGainMode(const int direction, const size_t channel,
                   const bool automatic) override;
  bool getGainMode(const int direction, const size_t channel) const override;
  void setGain(const int direction, const size_t channel,
               const double value) override;
  void setGain(const int direction, const size_t channel,
               const std::string &name, const double value) override;
  double getGain(const int direction, const size_t channel) const override;
  double getGain(const int direction, const size_t channel,
                 const std::string &name) const override;
  SoapySDR::Range getGainRange(const int direction,
                               const size_t channel) const override;
  SoapySDR::Range getGainRange(const int direction, const size_t channel,
                               const std::string &name) const override;

  void setFrequency(const int direction, const size_t channel,
                    const double frequency,
                    const SoapySDR::Kwargs &args) override;
  void setFrequency(const int direction, const size_t channel,
                    const std::string &name, const double frequency,
                    const SoapySDR::Kwargs &args) override;
  double getFrequency(const int direction, const size_t channel) const override;
  double getFrequency(const int direction, const size_t channel,
                      const std::string &name) const override;
  std::vector<std::string> listFrequencies(const int direction,
                                           const size_t channel) const override;
  SoapySDR::RangeList getFrequencyRange(const int direction,
                                        const size_t channel) const override;
  SoapySDR::RangeList getFrequencyRange(const int direction,
                                        const size_t channel,
                                        const std::string &name) const override;

  void setSampleRate(const int direction, const size_t channel,
                     const double rate) override;
  double getSampleRate(const int direction,
                       const size_t channel) const override;
  std::vector<double> listSampleRates(const int direction,
                                      const size_t channel) const override;
  SoapySDR::RangeList getSampleRateRange(const int direction,
                                         const size_t channel) const override;

  void setBandwidth(const int direction, const size_t channel,
                    const double bw) override;
  double getBandwidth(const int direction, const size_t channel) const override;
  SoapySDR::RangeList getBandwidthRange(const int direction,
                                        const size_t channel) const override;

  void setMasterClockRate(const double rate) override;
  double getMasterClockRate() const override;
  std::vector<std::string> listClockSources() const override;
  void setClockSource(const std::string &source) override;
  std::string getClockSource() const override;
  std::vector<std::string> listTimeSources() const override;
  void setTimeSource(const std::string &source) override;
  std::string getTimeSource() const override;

  bool hasHardwareTime(const std::string &what) const override;
  long long getHardwareTime(const std::string &what) const override;
  void setHardwareTime(const long long timeNs,
                       const std::string &what) override;
  void setCommandTime(const long long timeNs, const std::string &what) override;

  std::vector<std::string> listSensors() const override;
  SoapySDR::ArgInfo getSensorInfo(const std::string &key) const override;
  std::string readSensor(const std::string &key) const override;
  std::vector<std::string> listSensors(const int direction,
                                       const size_t channel) const override;
  SoapySDR::ArgInfo getSensorInfo(const int direction, const size_t channel,
                                  const std::string &key) const override;
  std::string readSensor(const int direction, const size_t channel,
                         const std::string &key) const override;

  std::vector<std::string> listRegisterInterfaces() const override;
  void writeRegister(const std::string &name, const unsigned addr,
                     const unsigned value) override;
  unsigned readRegister(const std::string &name,
                        const unsigned addr) const override;
  void writeRegister(const unsigned addr, const unsigned value) override;
  unsigned readRegister(const unsigned addr) const override;

  SoapySDR::ArgInfoList getSettingInfo() const override;
  void writeSetting(const std::string &key, const std::string &value) override;
  std::string readSetting(const std::string &key) const override;

  std::vector<std::string> listGPIOBanks() const override;
  void writeGPIO(const std::string &bank, const unsigned value) override;
  void writeGPIO(const std::string &bank, const unsigned value,
                 const unsigned mask) override;
  unsigned readGPIO(const std::string &bank) const override;
  void writeGPIODir(const std::string &bank, const unsigned dir) override;
  void writeGPIODir(const std::string &bank, const unsigned dir,
                    const unsigned mask) override;
  unsigned readGPIODir(const std::string &bank) const override;

private:
  using Clock = std::chrono::steady_clock;

  struct Channel {
    double rf = 100e6;
    double bb = 0.0;
    double rate = 1e6;
    double bandwidth = 0.0;
    double lna = 0.0;
    double vga = 0.0;
    bool agc = false;
    double ppm = 0.0;
    std::string antenna;
    // (device time ns, centre frequency) in time order.
    std::vector<std::pair<long long, double>> freqTimeline;
  };

  struct RxCommand {
    bool timed = false;
    long long timeNs = 0;
    std::uint64_t numElems = 0;
    bool continuous = false;
    bool more = false;
    Clock::time_point arrival;
  };

  struct StatusEvent {
    int code = 0;
    int flags = 0;
    long long timeNs = 0;
  };

  struct Stream {
    int direction = SOAPY_SDR_RX;
    std::vector<size_t> channels;
    Format format = Format::CS16;
    double rate = 1e6;
    std::int64_t skew = 0;
    std::deque<StatusEvent> events;
    // RX state.
    std::deque<RxCommand> queue;
    bool active = false;
    bool continuous = false;
    bool more = false;
    std::uint64_t remaining = 0;
    std::int64_t nextN = 0;
    std::uint64_t reads = 0;
    std::optional<StatusEvent> pendingError;
    // TX state.
    bool inBurst = false;
    bool dropping = false;
    std::int64_t txN = 0;
    std::vector<std::unique_ptr<std::ofstream>> capture;
  };

  Channel &chan(int direction, size_t channel);
  const Channel &chan(int direction, size_t channel) const;
  Stream &stream(SoapySDR::Stream *handle) const;

  long long hostNs(Clock::time_point tp) const;
  long long devAt(Clock::time_point tp) const;
  long long devNow() const;
  Clock::time_point hostOf(long long devNs) const;

  void recordFrequency(Channel &c);
  double toneHzAt(size_t channel, long long devNs) const;
  void generate(const Stream &s, void *const *buffs, std::int64_t n0,
                size_t count) const;
  void fail(Stream &s, int code, int flags, long long timeNs,
            const std::string &what);
  bool startNextRx(Stream &s, Clock::time_point now);
  bool checkUnderflow(Stream &s);
  static double freqAt(const Channel &c, long long devNs);
  // Record where the first channel's frequency changes within k samples
  // written from device sample n0.
  void logTxFrequency(const Stream &s, std::int64_t n0, size_t k);
  // The tx_bursts and tx_freq_log settings; under mu_.
  std::string txBurstsText() const;
  std::string txFreqLogText() const;

  mutable std::mutex mu_;
  mutable std::condition_variable cv_;
  Clock::time_point ref_ = Clock::now();
  mutable long long offsetNs_ = 0;
  mutable std::optional<std::pair<long long, long long>> pps_;
  mutable Clock::time_point lastArrival_ = Clock::now();
  long long cmdTime_ = 0;

  std::string serial_;
  // Identity and frequency ranges, settable to emulate another driver.
  std::string driverKey_;
  std::string hardwareKey_;
  std::string manufacturer_;
  std::string product_;
  // Reported RF range, and the range tunes are clamped to.
  SoapySDR::Range freqRange_;
  SoapySDR::Range tuneRange_;
  // With presence=PATH the device exists only while PATH does; while it is
  // missing reads fail (vanish=error) or time out (vanish=timeout).
  std::string presence_;
  bool vanish_timeout_ = false;
  bool absent() const;
  double masterClock_ = 32e6;
  std::string clockSource_ = "internal";
  std::string timeSource_ = "internal";
  std::vector<Channel> rx_;
  std::vector<Channel> tx_;
  std::map<SoapySDR::Stream *, std::unique_ptr<Stream>> streams_;

  long long overflowEvery_ = 0;
  bool selfTest_ = false;
  long long pairSkew_ = 0;
  bool pairSkewRandom_ = false;
  long long skewSeed_ = 0;
  std::uint64_t setupCount_ = 0;
  long long commandDelayUs_ = 0;
  std::string txCapturePath_;
  long long txBuffer_ = static_cast<long long>(kTxBufferSamples);
  // (device time of the first sample, samples) of recent transmit bursts.
  std::deque<std::pair<long long, std::uint64_t>> txBursts_;
  // (samples transmitted before it, frequency) where the transmitted
  // frequency changed, counting from the device's open.
  std::deque<std::pair<std::uint64_t, double>> txFreqLog_;
  std::uint64_t txWritten_ = 0;
  std::optional<double> txLastFreq_;
  double toneOffset_ = 100e3;
  double toneFreq_ = 0.0;
  std::string signal_ = "tone";
  bool biasTee_ = false;
  int directSamp_ = 0;
  bool offsetTune_ = false;
  bool digitalAgc_ = false;
  AdsbSignal adsb_;
  std::string lastError_;

  std::map<unsigned, unsigned> registers_;
  unsigned gpio_ = 0;
  unsigned gpioDir_ = 0;
};

} // namespace sdrstream::sim
