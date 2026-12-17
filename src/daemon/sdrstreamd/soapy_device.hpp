#pragma once

#include "sdrstreamd/device.hpp"
#include "sdrstreamd/rtlsdr_model.hpp"
#include "sdrstreamd/rx_path.hpp"
#include "sdrstreamd/tx_path.hpp"

#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace SoapySDR {
class Device;
class Stream;
} // namespace SoapySDR

namespace sdrstreamd {

// What a SoapySDR module is known to implement beyond what the Soapy API
// reports, by module name.
struct SoapyDriverTraits {
  bool timed_commands = false;
  bool chained_bursts = false;
  bool device_barrier = false;
  // False where the module's hardware time is not a device clock that
  // stream timestamps and timed stream commands can rely on.
  bool hardware_time = true;
};
SoapyDriverTraits soapy_driver_traits(const std::string &module);

// The module a device was opened through: the driver= key of its args, else
// its driver key. SoapyUHD's driver key is the USRP type (b200, x300), not
// the module.
std::string soapy_module(const std::string &driver_args,
                         const std::string &driver_key);

// SoapySDR format name for a sample format, and back (FORMAT_UNSPECIFIED
// for formats sdrstream does not carry).
std::string soapy_format(v1::SampleFormat format);
v1::SampleFormat from_soapy_format(const std::string &name);

// A radio driven through SoapySDR.
class SoapyDevice : public Device, private RxSource, private TxTarget {
public:
  explicit SoapyDevice(const v1::RadioOpen &open);
  // Reads an rtlsdr device's USB strings through usb_lookup when its
  // hardware info does not report them.
  SoapyDevice(const v1::RadioOpen &open, const UsbStringsLookup &usb_lookup);
  ~SoapyDevice() override;

  v1::RadioInfoReply info() override;
  v1::Capabilities capabilities() override;
  v1::ConfigureReply configure(const v1::RadioConfigure &cfg,
                               const At &at) override;
  v1::TuneReply tune(const v1::Tune &tune, const At &at) override;
  void stream_command(const v1::StreamCommand &cmd, const At &at) override;
  v1::SetChannelsReply set_channels(const v1::SetChannels &cmd) override;
  v1::TimeReply get_time(const std::string &what) override;
  void set_time(const v1::SetTime &cmd) override;
  v1::TimeReply readback_time() override;
  v1::DriverAccessReply driver_access(const v1::DriverAccess &cmd,
                                      const At &at) override;
  void mark_streams(uint64_t marker_id) override;
  void emit_tags(const std::vector<v1::Tag> &tags, const At &at) override;
  RxPath *rx_path() override { return &rx_; }
  TxPath *tx_path() override { return &tx_; }
  void close() override;

private:
  RxRead read(void *const *buffs, size_t max, int64_t timeout_us) override;
  TxWrite write(const void *const *buffs, size_t n, const TxMeta &meta,
                int64_t timeout_us) override;
  TxStatus status(int64_t timeout_us) override;

  std::vector<std::string> open_rx(const std::vector<uint32_t> &channels);
  std::vector<std::string> open_tx(const std::vector<uint32_t> &channels);
  void close_tx();
  std::vector<uint32_t> default_rx_channels() const;
  void check_channel(int dir, uint32_t channel) const;
  bool has_time(const std::string &what) const;
  void apply_channel(const v1::ChannelConfig &c, const At &at);
  v1::ChannelState state(int dir, uint32_t channel) const;
  v1::DriverAccessReply setting(const v1::DriverAccess &cmd, const At &at);
  v1::DriverAccessReply reg(const v1::DriverAccess &cmd, const At &at);
  v1::DriverAccessReply gpio(const v1::DriverAccess &cmd, const At &at);
  v1::DriverAccessReply sensor(const v1::DriverAccess &cmd);

  SoapySDR::Device *dev_ = nullptr;
  const v1::RadioOpen open_;
  std::string driver_;
  std::string module_;
  SoapyDriverTraits traits_;
  std::optional<UsbStrings> usb_;
  std::optional<RtlModel> model_;
  v1::SampleFormat format_ = v1::CS16;
  SoapySDR::Stream *rx_stream_ = nullptr;
  std::vector<uint32_t> rx_channels_;
  size_t rx_mtu_ = 0;
  bool rx_continuous_ = false;
  SoapySDR::Stream *tx_stream_ = nullptr;
  std::vector<uint32_t> tx_channels_;
  size_t tx_mtu_ = 0;
  RxPath rx_;
  TxPath tx_;
};

std::unique_ptr<Device> open_soapy(const v1::RadioOpen &open);

} // namespace sdrstreamd
