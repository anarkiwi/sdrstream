#include "sdrstreamd/usrp_ops.hpp"

#include <uhd/exception.hpp>
#include <uhd/property_tree.hpp>
#include <uhd/usrp/multi_usrp.hpp>

namespace sdrstreamd {

namespace {

using uhd::usrp::multi_usrp;

class MultiUsrpOps : public UsrpOps {
public:
  explicit MultiUsrpOps(const std::string &args)
      : u_(multi_usrp::make(uhd::device_addr_t(args))) {}

  std::string get_mboard_name() override { return u_->get_mboard_name(0); }
  bool is_rfnoc() override {
    try {
      u_->get_radio_control(0);
      return true;
    } catch (const uhd::exception &) {
      return false;
    }
  }
  uhd::dict<std::string, std::string> get_usrp_info(Dir dir,
                                                    size_t chan) override {
    return rx(dir) ? u_->get_usrp_rx_info(chan) : u_->get_usrp_tx_info(chan);
  }
  size_t get_num_channels(Dir dir) override {
    return rx(dir) ? u_->get_rx_num_channels() : u_->get_tx_num_channels();
  }
  double get_master_clock_rate() override {
    return u_->get_master_clock_rate(0);
  }
  std::vector<std::string> get_clock_sources() override {
    return u_->get_clock_sources(0);
  }
  std::vector<std::string> get_time_sources() override {
    return u_->get_time_sources(0);
  }
  void set_clock_source(const std::string &source) override {
    u_->set_clock_source(source);
  }
  void set_time_source(const std::string &source) override {
    u_->set_time_source(source);
  }

  uhd::time_spec_t get_time_now() override { return u_->get_time_now(0); }
  uhd::time_spec_t get_time_last_pps() override {
    return u_->get_time_last_pps(0);
  }
  void set_time_now(const uhd::time_spec_t &t) override { u_->set_time_now(t); }
  void set_time_next_pps(const uhd::time_spec_t &t) override {
    u_->set_time_next_pps(t);
  }
  void set_command_time(const uhd::time_spec_t &t) override {
    u_->set_command_time(t);
  }
  void clear_command_time() override { u_->clear_command_time(); }

  uhd::tune_result_t set_freq(Dir dir, const uhd::tune_request_t &req,
                              size_t chan) override {
    return rx(dir) ? u_->set_rx_freq(req, chan) : u_->set_tx_freq(req, chan);
  }
  double get_freq(Dir dir, size_t chan) override {
    return rx(dir) ? u_->get_rx_freq(chan) : u_->get_tx_freq(chan);
  }
  uhd::freq_range_t get_freq_range(Dir dir, size_t chan) override {
    return rx(dir) ? u_->get_rx_freq_range(chan) : u_->get_tx_freq_range(chan);
  }
  void set_rate(Dir dir, double rate, size_t chan) override {
    rx(dir) ? u_->set_rx_rate(rate, chan) : u_->set_tx_rate(rate, chan);
  }
  double get_rate(Dir dir, size_t chan) override {
    return rx(dir) ? u_->get_rx_rate(chan) : u_->get_tx_rate(chan);
  }
  uhd::meta_range_t get_rates(Dir dir, size_t chan) override {
    return rx(dir) ? u_->get_rx_rates(chan) : u_->get_tx_rates(chan);
  }
  void set_bandwidth(Dir dir, double bw, size_t chan) override {
    rx(dir) ? u_->set_rx_bandwidth(bw, chan) : u_->set_tx_bandwidth(bw, chan);
  }
  double get_bandwidth(Dir dir, size_t chan) override {
    return rx(dir) ? u_->get_rx_bandwidth(chan) : u_->get_tx_bandwidth(chan);
  }
  uhd::freq_range_t get_bandwidth_range(Dir dir, size_t chan) override {
    return rx(dir) ? u_->get_rx_bandwidth_range(chan)
                   : u_->get_tx_bandwidth_range(chan);
  }
  void set_gain(Dir dir, double gain, const std::string &name,
                size_t chan) override {
    rx(dir) ? u_->set_rx_gain(gain, name, chan)
            : u_->set_tx_gain(gain, name, chan);
  }
  double get_gain(Dir dir, const std::string &name, size_t chan) override {
    return rx(dir) ? u_->get_rx_gain(name, chan) : u_->get_tx_gain(name, chan);
  }
  uhd::gain_range_t get_gain_range(Dir dir, const std::string &name,
                                   size_t chan) override {
    return rx(dir) ? u_->get_rx_gain_range(name, chan)
                   : u_->get_tx_gain_range(name, chan);
  }
  std::vector<std::string> get_gain_names(Dir dir, size_t chan) override {
    return rx(dir) ? u_->get_rx_gain_names(chan) : u_->get_tx_gain_names(chan);
  }
  void set_rx_agc(bool enable, size_t chan) override {
    u_->set_rx_agc(enable, chan);
  }
  void set_antenna(Dir dir, const std::string &ant, size_t chan) override {
    rx(dir) ? u_->set_rx_antenna(ant, chan) : u_->set_tx_antenna(ant, chan);
  }
  std::string get_antenna(Dir dir, size_t chan) override {
    return rx(dir) ? u_->get_rx_antenna(chan) : u_->get_tx_antenna(chan);
  }
  std::vector<std::string> get_antennas(Dir dir, size_t chan) override {
    return rx(dir) ? u_->get_rx_antennas(chan) : u_->get_tx_antennas(chan);
  }
  void set_rx_dc_offset(bool enable, size_t chan) override {
    u_->set_rx_dc_offset(enable, chan);
  }
  void set_rx_iq_balance(bool enable, size_t chan) override {
    u_->set_rx_iq_balance(enable, chan);
  }

  std::vector<std::string> get_mboard_sensor_names() override {
    return u_->get_mboard_sensor_names(0);
  }
  uhd::sensor_value_t get_mboard_sensor(const std::string &name) override {
    return u_->get_mboard_sensor(name, 0);
  }
  std::vector<std::string> get_sensor_names(Dir dir, size_t chan) override {
    return rx(dir) ? u_->get_rx_sensor_names(chan)
                   : u_->get_tx_sensor_names(chan);
  }
  uhd::sensor_value_t get_sensor(Dir dir, const std::string &name,
                                 size_t chan) override {
    return rx(dir) ? u_->get_rx_sensor(name, chan)
                   : u_->get_tx_sensor(name, chan);
  }

  std::vector<std::string> get_gpio_banks() override {
    return u_->get_gpio_banks(0);
  }
  uint32_t get_gpio_attr(const std::string &bank,
                         const std::string &attr) override {
    return u_->get_gpio_attr(bank, attr, 0);
  }
  void set_gpio_attr(const std::string &bank, const std::string &attr,
                     uint32_t value, uint32_t mask) override {
    u_->set_gpio_attr(bank, attr, value, mask, 0);
  }

  bool tree_exists(const std::string &path) override {
    return u_->get_tree()->exists(path);
  }
  std::vector<std::string> tree_list(const std::string &path) override {
    return u_->get_tree()->list(path);
  }
  PropValue tree_get(const std::string &path, PropType type) override {
    const auto tree = u_->get_tree();
    switch (type) {
    case PropType::BOOL:
      return tree->access<bool>(path).get();
    case PropType::INT:
      return tree->access<int>(path).get();
    case PropType::DOUBLE:
      return tree->access<double>(path).get();
    default:
      return tree->access<std::string>(path).get();
    }
  }
  void tree_set(const std::string &path, const PropValue &value) override {
    const auto tree = u_->get_tree();
    std::visit(
        [&](const auto &v) {
          tree->access<std::decay_t<decltype(v)>>(path).set(v);
        },
        value);
  }

  uhd::rx_streamer::sptr get_rx_stream(const uhd::stream_args_t &a) override {
    return u_->get_rx_stream(a);
  }
  uhd::tx_streamer::sptr get_tx_stream(const uhd::stream_args_t &a) override {
    return u_->get_tx_stream(a);
  }

private:
  static bool rx(Dir dir) { return dir == Dir::RX; }

  multi_usrp::sptr u_;
};

} // namespace

std::unique_ptr<UsrpOps> make_usrp_ops(const std::string &args) {
  return std::make_unique<MultiUsrpOps>(args);
}

} // namespace sdrstreamd
