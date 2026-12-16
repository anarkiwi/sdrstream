#pragma once

#include "sdrstreamd/device.hpp"
#include "sdrstreamd/executor.hpp"

#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

namespace sdrstreamd {

// One open (or opening) radio. device and caps belong to the executor
// thread; the status fields are guarded by m.
class Radio {
public:
  Radio(const v1::RadioOpen &open, std::string owner_session);

  const std::string id;
  const v1::RadioOpen config;
  const std::string owner_session;
  Executor exec;

  std::unique_ptr<Device> device;
  v1::Capabilities caps;

  v1::Lifetime lifetime() const;
  v1::RadioStatus status() const;
  void set_state(const v1::ConfigureReply &reply);
  void set_channels(v1::Direction dir, const v1::SetChannelsReply &reply);

private:
  mutable std::mutex m_;
  std::vector<v1::ChannelState> state_;
  std::vector<uint32_t> rx_channels_;
  std::vector<uint32_t> tx_channels_;
};

class RadioManager {
public:
  ~RadioManager();
  // Register a radio being opened. Throws ALREADY_EXISTS / INVALID_ARGUMENT.
  std::shared_ptr<Radio> create(const v1::RadioOpen &open,
                                const std::string &session);
  std::shared_ptr<Radio> get(const std::string &id) const;
  // Forget a radio and stop its executor (queued tasks still run).
  void remove(const std::shared_ptr<Radio> &radio);
  std::vector<std::shared_ptr<Radio>> all() const;
  void poke_all() const;

private:
  mutable std::mutex m_;
  std::map<std::string, std::shared_ptr<Radio>> radios_;
};

} // namespace sdrstreamd
