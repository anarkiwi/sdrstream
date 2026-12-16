#pragma once

#include <uhd/stream.hpp>
#include <uhd/types/dict.hpp>
#include <uhd/types/ranges.hpp>
#include <uhd/types/sensors.hpp>
#include <uhd/types/time_spec.hpp>
#include <uhd/types/tune_request.hpp>
#include <uhd/types/tune_result.hpp>

#include <cstdint>
#include <memory>
#include <string>
#include <variant>
#include <vector>

namespace sdrstreamd {

// The uhd::usrp::multi_usrp, property tree and streamer calls the UHD
// backend makes, one to one, on motherboard 0 where UHD takes one. A Dir
// argument selects the rx_ or tx_ form of a call; an empty gain name is
// multi_usrp::ALL_GAINS. Every method throws what UHD throws.
class UsrpOps {
public:
  enum class Dir { RX, TX };
  // The property tree value types the backend reads and writes.
  enum class PropType { BOOL, INT, DOUBLE, STRING };
  using PropValue = std::variant<bool, int, double, std::string>;

  virtual ~UsrpOps() = default;

  virtual std::string get_mboard_name() = 0;
  // Whether multi_usrp::get_radio_control succeeds: an RFNoC device, whose
  // radios take each stream command on its own instead of chaining them.
  virtual bool is_rfnoc() = 0;
  virtual uhd::dict<std::string, std::string> get_usrp_info(Dir dir,
                                                            size_t chan) = 0;
  virtual size_t get_num_channels(Dir dir) = 0;
  virtual double get_master_clock_rate() = 0;
  virtual std::vector<std::string> get_clock_sources() = 0;
  virtual std::vector<std::string> get_time_sources() = 0;
  virtual void set_clock_source(const std::string &source) = 0;
  virtual void set_time_source(const std::string &source) = 0;

  virtual uhd::time_spec_t get_time_now() = 0;
  virtual uhd::time_spec_t get_time_last_pps() = 0;
  virtual void set_time_now(const uhd::time_spec_t &t) = 0;
  virtual void set_time_next_pps(const uhd::time_spec_t &t) = 0;
  virtual void set_command_time(const uhd::time_spec_t &t) = 0;
  virtual void clear_command_time() = 0;

  virtual uhd::tune_result_t set_freq(Dir dir, const uhd::tune_request_t &req,
                                      size_t chan) = 0;
  virtual double get_freq(Dir dir, size_t chan) = 0;
  virtual uhd::freq_range_t get_freq_range(Dir dir, size_t chan) = 0;
  virtual void set_rate(Dir dir, double rate, size_t chan) = 0;
  virtual double get_rate(Dir dir, size_t chan) = 0;
  virtual uhd::meta_range_t get_rates(Dir dir, size_t chan) = 0;
  virtual void set_bandwidth(Dir dir, double bw, size_t chan) = 0;
  virtual double get_bandwidth(Dir dir, size_t chan) = 0;
  virtual uhd::freq_range_t get_bandwidth_range(Dir dir, size_t chan) = 0;
  virtual void set_gain(Dir dir, double gain, const std::string &name,
                        size_t chan) = 0;
  virtual double get_gain(Dir dir, const std::string &name, size_t chan) = 0;
  virtual uhd::gain_range_t get_gain_range(Dir dir, const std::string &name,
                                           size_t chan) = 0;
  virtual std::vector<std::string> get_gain_names(Dir dir, size_t chan) = 0;
  virtual void set_rx_agc(bool enable, size_t chan) = 0;
  virtual void set_antenna(Dir dir, const std::string &ant, size_t chan) = 0;
  virtual std::string get_antenna(Dir dir, size_t chan) = 0;
  virtual std::vector<std::string> get_antennas(Dir dir, size_t chan) = 0;
  virtual void set_rx_dc_offset(bool enable, size_t chan) = 0;
  virtual void set_rx_iq_balance(bool enable, size_t chan) = 0;

  virtual std::vector<std::string> get_mboard_sensor_names() = 0;
  virtual uhd::sensor_value_t get_mboard_sensor(const std::string &name) = 0;
  virtual std::vector<std::string> get_sensor_names(Dir dir, size_t chan) = 0;
  virtual uhd::sensor_value_t get_sensor(Dir dir, const std::string &name,
                                         size_t chan) = 0;

  virtual std::vector<std::string> get_gpio_banks() = 0;
  virtual uint32_t get_gpio_attr(const std::string &bank,
                                 const std::string &attr) = 0;
  virtual void set_gpio_attr(const std::string &bank, const std::string &attr,
                             uint32_t value, uint32_t mask) = 0;

  virtual bool tree_exists(const std::string &path) = 0;
  virtual std::vector<std::string> tree_list(const std::string &path) = 0;
  // Throws uhd::type_error when the property holds another type.
  virtual PropValue tree_get(const std::string &path, PropType type) = 0;
  virtual void tree_set(const std::string &path, const PropValue &value) = 0;

  virtual uhd::rx_streamer::sptr
  get_rx_stream(const uhd::stream_args_t &args) = 0;
  virtual uhd::tx_streamer::sptr
  get_tx_stream(const uhd::stream_args_t &args) = 0;
};

// multi_usrp::make(args).
std::unique_ptr<UsrpOps> make_usrp_ops(const std::string &args);

} // namespace sdrstreamd
