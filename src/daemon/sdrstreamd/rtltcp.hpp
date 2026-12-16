#pragma once

#include "sdrstream/v1/sdrstream.pb.h"

#include <array>
#include <cstdint>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <vector>

namespace sdrstreamd::rtltcp {

namespace v1 = sdrstream::v1;

inline constexpr size_t kHeaderSize = 12;
inline constexpr size_t kCommandSize = 5;
inline constexpr uint32_t kTunerR820T = 5;

// Gains in tenths of a dB that rtl_tcp clients index with SET_GAIN_BY_INDEX
// and count from the header: the R820T table.
inline constexpr std::array<int, 29> kGainTable = {
    0,   9,   14,  27,  37,  77,  87,  125, 144, 157, 166, 197, 207, 229, 254,
    280, 297, 328, 338, 364, 372, 386, 402, 421, 434, 439, 445, 480, 496};

enum Code : uint8_t {
  SET_FREQ = 0x01,
  SET_SAMPLE_RATE = 0x02,
  SET_GAIN_MODE = 0x03,
  SET_GAIN = 0x04,
  SET_FREQ_CORRECTION = 0x05,
  SET_IF_GAIN = 0x06,
  SET_TEST_MODE = 0x07,
  SET_AGC_MODE = 0x08,
  SET_DIRECT_SAMPLING = 0x09,
  SET_OFFSET_TUNING = 0x0a,
  SET_RTL_XTAL = 0x0b,
  SET_TUNER_XTAL = 0x0c,
  SET_GAIN_BY_INDEX = 0x0d,
  SET_BIAS_TEE = 0x0e,
};

struct Command {
  uint8_t code = 0;
  uint32_t param = 0;
};

// The 12-byte greeting: "RTL0", tuner type and gain count, big endian.
std::string header(uint32_t tuner_type, uint32_t gain_count);

// A command from its 5 bytes on the wire.
Command parse(const char *bytes);

// The tuner type for the header: the rtlsdr driver's tuner (its hardware
// key) where known, else R820T.
uint32_t tuner_type(const std::string &driver, const std::string &hardware_key);

// A command as text, e.g. "set_freq 100000000".
std::string describe(const Command &cmd);

// What a radio channel offers that commands map onto.
struct Target {
  std::string radio_id;
  uint32_t channel = 0;
  v1::Range gain_range;
  // Gain element names and ranges.
  std::map<std::string, v1::Range> gain_elements;
  bool has_agc = false;
  // Driver settings listed for the device and for the channel.
  std::set<std::string> settings;
  std::set<std::string> channel_settings;
};

// The channel's state from a RadioInfoReply.
Target target_from(const v1::RadioInfoReply &info, const std::string &radio_id,
                   uint32_t channel);

// The request applying a command to the target, or why it is ignored.
struct Mapped {
  std::optional<v1::Request> request;
  std::string ignored;
};
Mapped map_command(const Command &cmd, const Target &target);

} // namespace sdrstreamd::rtltcp
