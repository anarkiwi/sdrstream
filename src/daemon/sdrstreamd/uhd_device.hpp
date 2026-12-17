#pragma once

#include "sdrstreamd/device.hpp"
#include "sdrstreamd/rx_path.hpp"
#include "sdrstreamd/tx_path.hpp"
#include "sdrstreamd/usrp_ops.hpp"

#include <memory>
#include <optional>
#include <string>
#include <vector>

namespace sdrstreamd {

// UHD CPU format name for a host sample format ("" for formats UHD does not
// stream).
std::string uhd_format(v1::SampleFormat format);

// driver_args without a backend= key, as multi_usrp::make takes them.
std::string uhd_device_args(const std::string &driver_args);

// A radio driven through uhd::usrp::multi_usrp.
//
// UHD refuses an untimed start on a streamer of more than one channel, since
// the channels could not be aligned. Such a start is issued at the device
// time kMultiChannelLeadNs ahead, and an untimed continuation of a chain at
// the device time the chain's previous burst ends.
//
// Transmit likewise starts an untimed burst on more than one channel at the
// device time kMultiChannelLeadNs ahead.
//
// FINISH is a STOP_CONTINUOUS, which a radio that chains stream commands
// takes after the burst in progress; an RFNoC radio ends every burst at its
// count and would cut it short on a stop, so there FINISH issues nothing.
class UhdDevice : public Device, private RxSource, private TxTarget {
public:
  static constexpr int64_t kMultiChannelLeadNs = 100000000;
  static constexpr const char *kWireFormat = "sc16";

  UhdDevice(const v1::RadioOpen &open, std::unique_ptr<UsrpOps> ops);
  ~UhdDevice() override;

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
  class CommandTime;

  RxRead read(void *const *buffs, size_t max, int64_t timeout_us) override;
  TxWrite write(const void *const *buffs, size_t n, const TxMeta &meta,
                int64_t timeout_us) override;
  TxStatus status(int64_t timeout_us) override;
  std::vector<std::string> open_tx(const std::vector<uint32_t> &channels);

  UsrpOps &ops() const;
  uhd::time_spec_t device_time(const At &at);
  std::vector<std::string> open_rx(const std::vector<uint32_t> &channels);
  uhd::time_spec_t multi_channel_start();
  std::vector<uint32_t> default_rx_channels() const;
  void check_channel(UsrpOps::Dir dir, uint32_t channel) const;
  void apply_channel(const v1::ChannelConfig &c, const At &at);
  v1::ChannelState state(UsrpOps::Dir dir, uint32_t channel);
  void write_property(const std::string &path, const v1::Value &value);
  v1::DriverAccessReply property(const v1::DriverAccess &cmd, const At &at);
  v1::DriverAccessReply gpio(const v1::DriverAccess &cmd, const At &at);
  v1::DriverAccessReply sensor(const v1::DriverAccess &cmd);

  std::unique_ptr<UsrpOps> ops_;
  const v1::RadioOpen open_;
  std::string mboard_;
  v1::SampleFormat format_ = v1::CS16;
  uhd::rx_streamer::sptr rx_stream_;
  std::vector<uint32_t> rx_channels_;
  size_t rx_mtu_ = 0;
  bool rx_continuous_ = false;
  bool rfnoc_ = false;
  // Device time at which the chain in progress continues, where known.
  std::optional<int64_t> chain_next_ns_;
  uhd::tx_streamer::sptr tx_stream_;
  std::vector<uint32_t> tx_channels_;
  // Writer thread state: a burst is in progress on the device.
  bool tx_in_burst_ = false;
  std::vector<bool> agc_;
  RxPath rx_;
  TxPath tx_;
};

std::unique_ptr<Device> open_uhd(const v1::RadioOpen &open);

} // namespace sdrstreamd
