#include "sdrstreamd/radio_manager.hpp"

namespace sdrstreamd {

Radio::Radio(const v1::RadioOpen &open, std::string owner)
    : id(open.radio_id()), config(open), owner_session(std::move(owner)),
      exec("radio " + open.radio_id()) {}

v1::Lifetime Radio::lifetime() const {
  return config.lifetime() == v1::PERSISTENT ? v1::PERSISTENT : v1::SESSION;
}

v1::RadioStatus Radio::status() const {
  v1::RadioStatus s;
  s.set_radio_id(id);
  s.set_backend(effective_backend(config.backend()));
  s.set_driver_args(config.driver_args());
  s.set_lifetime(lifetime());
  std::lock_guard lock(m_);
  for (const auto &st : state_) {
    *s.add_state() = st;
  }
  for (auto c : rx_channels_) {
    s.add_rx_channels(c);
  }
  for (auto c : tx_channels_) {
    s.add_tx_channels(c);
  }
  return s;
}

void Radio::set_state(const v1::ConfigureReply &reply) {
  std::lock_guard lock(m_);
  for (const auto &st : reply.state()) {
    bool replaced = false;
    for (auto &old : state_) {
      if (old.channel() == st.channel() && old.direction() == st.direction()) {
        old = st;
        replaced = true;
      }
    }
    if (!replaced) {
      state_.push_back(st);
    }
  }
}

void Radio::set_channels(v1::Direction dir, const v1::SetChannelsReply &reply) {
  std::lock_guard lock(m_);
  auto &chans = dir == v1::TX ? tx_channels_ : rx_channels_;
  chans.assign(reply.channels().begin(), reply.channels().end());
}

RadioManager::~RadioManager() {
  std::lock_guard lock(m_);
  for (auto &[id, r] : radios_) {
    r->exec.stop();
  }
}

std::shared_ptr<Radio> RadioManager::create(const v1::RadioOpen &open,
                                            const std::string &session) {
  if (open.radio_id().empty()) {
    throw CommandError(v1::Error::INVALID_ARGUMENT, "radio_id is required");
  }
  std::lock_guard lock(m_);
  if (radios_.count(open.radio_id())) {
    throw CommandError(v1::Error::ALREADY_EXISTS,
                       "radio '" + open.radio_id() + "' is already open");
  }
  auto radio = std::make_shared<Radio>(open, session);
  radios_[open.radio_id()] = radio;
  return radio;
}

std::shared_ptr<Radio> RadioManager::get(const std::string &id) const {
  std::lock_guard lock(m_);
  auto it = radios_.find(id);
  return it == radios_.end() ? nullptr : it->second;
}

void RadioManager::remove(const std::shared_ptr<Radio> &radio) {
  {
    std::lock_guard lock(m_);
    auto it = radios_.find(radio->id);
    if (it != radios_.end() && it->second == radio) {
      radios_.erase(it);
    }
  }
  radio->exec.stop();
}

std::vector<std::shared_ptr<Radio>> RadioManager::all() const {
  std::lock_guard lock(m_);
  std::vector<std::shared_ptr<Radio>> out;
  for (const auto &[id, r] : radios_) {
    out.push_back(r);
  }
  return out;
}

void RadioManager::poke_all() const {
  for (const auto &r : all()) {
    r->exec.poke();
  }
}

} // namespace sdrstreamd
