#pragma once

#include "sdrstream/v1/sdrstream.pb.h"

#include <functional>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace sdrstreamd {

class RxPath;
class TxPath;

namespace v1 = sdrstream::v1;

// A command failure carrying the reply's error code.
class CommandError : public std::runtime_error {
public:
  CommandError(v1::Error::Code code, const std::string &message)
      : std::runtime_error(message), code_(code) {}
  v1::Error::Code code() const { return code_; }

private:
  v1::Error::Code code_;
};

// A device clock instant for a timed command.
struct DeviceTime {
  int64_t ns = 0;
  bool next_pps = false;
};
using At = std::optional<DeviceTime>;

// One radio as a backend drives it. Calls are made from the radio's
// executor thread only, one at a time. Methods throw CommandError (or any
// std::exception, reported as DRIVER_ERROR). A method given an At must
// queue the change on the device to take effect at that device time; it is
// only given one where capabilities() says the device can.
class Device {
public:
  virtual ~Device() = default;

  // Without radio_id and backend, which the server fills in.
  virtual v1::RadioInfoReply info() = 0;
  virtual v1::Capabilities capabilities() = 0;
  virtual v1::ConfigureReply configure(const v1::RadioConfigure &cfg,
                                       const At &at) = 0;
  virtual v1::TuneReply tune(const v1::Tune &tune, const At &at) = 0;
  virtual void stream_command(const v1::StreamCommand &cmd, const At &at) = 0;
  virtual v1::SetChannelsReply set_channels(const v1::SetChannels &cmd) = 0;
  virtual v1::TimeReply get_time(const std::string &what) = 0;
  virtual void set_time(const v1::SetTime &cmd) = 0;
  // A blocking time read through the same control path as commands, so
  // that it returns only after every earlier command reached the device.
  virtual v1::TimeReply readback_time() = 0;
  virtual v1::DriverAccessReply driver_access(const v1::DriverAccess &cmd,
                                              const At &at) = 0;
  // Insert an sdrstream_marker tag into every data stream of this radio.
  virtual void mark_streams(uint64_t /*marker_id*/) {}
  // Put a successful request's tags into every data stream of this radio
  // where the command took effect: at the device time, or with none at the
  // next sample read.
  virtual void emit_tags(const std::vector<v1::Tag> & /*tags*/,
                         const At & /*at*/) {}
  // The receive data path, where the backend has one. Its reader thread
  // reads the streamer concurrently with control calls; set_channels and
  // close pause it first.
  virtual RxPath *rx_path() { return nullptr; }
  // The transmit data path, where the backend has one. SetChannels for TX
  // opens the transmit streamer and points the path at it; its threads
  // write and read status concurrently with control calls, and
  // set_channels and close pause it first.
  virtual TxPath *tx_path() { return nullptr; }
  virtual void close() = 0;
};

using DeviceFactory =
    std::function<std::unique_ptr<Device>(const v1::RadioOpen &)>;

// Device factories by backend. Opening a backend without one is
// UNSUPPORTED.
class BackendRegistry {
public:
  void add(v1::Backend backend, DeviceFactory factory);
  bool has(v1::Backend backend) const;
  std::unique_ptr<Device> open(const v1::RadioOpen &open) const;

private:
  std::map<v1::Backend, DeviceFactory> factories_;
};

// The backends built into this server.
BackendRegistry default_backends();

// SOAPY for BACKEND_UNSPECIFIED.
v1::Backend effective_backend(v1::Backend b);

} // namespace sdrstreamd
