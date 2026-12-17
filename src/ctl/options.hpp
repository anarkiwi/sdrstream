#pragma once

// Parsing of command line values and the radio config shared by
// sdrstreamctl's commands. Errors throw UsageError.

#include "sdrstream/v1/sdrstream.pb.h"

#include <CLI/CLI.hpp>

#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace sdrstream::ctl {

// A number with an optional SI suffix: 1090e6, 1090M, 2.4M, 100k, 1G, 5u.
double parse_number(const std::string &text);
// cf32, cs16, cs8 or cu8, any case.
v1::SampleFormat parse_format(const std::string &text);
// none, zstd or zstd:LEVEL.
v1::Compression parse_compression(const std::string &text);
// soapy or uhd, any case.
v1::Backend parse_backend(const std::string &text);
// rx or tx, any case.
v1::Direction parse_direction(const std::string &text);
// An unsigned integer, decimal or 0x hex.
uint64_t parse_uint(const std::string &text);
// "0,1" or "0 1" lists of channel numbers.
std::vector<uint32_t> parse_channels(const std::vector<std::string> &items);

// When a command runs: "+SECONDS" relative to the server's clock read when
// the command's turn comes, "pps" for the next PPS edge (device clock),
// otherwise SECONDS since the Unix epoch. clock is "host", "device" or
// empty: device for relative times and pps, host for absolute ones.
v1::Timing parse_timing(const std::string &when, const std::string &clock);

// A Value of the given type (string, bool, int, uint, double) from text.
v1::Value parse_value(const std::string &text, const std::string &type);

// The radio config (-c FILE, the fields of RadioOpen) and the flags that
// override it.
struct RadioOptions {
  std::string config;
  std::string radio_id;
  std::string backend;
  std::string driver_args;
  std::string format; // host format
  std::string freq;
  std::string rate;
  std::string gain;
  std::string bandwidth;
  std::string antenna;
  std::string direction;
  std::vector<std::string> channels;
  std::vector<std::string> settings; // key=value
};

// Adds -c/--config, -r/--radio and the override flags. channel_flag names
// the channel selection flag ("--channel" or "--channels").
void add_radio_options(CLI::App *cmd, RadioOptions &o,
                       const std::string &channel_flag = "--channel");

// The config file (if any) with the flags applied. Per-channel flags apply
// to the selected channels, else to every configured channel of the
// direction, else to channel 0; channels not in the config are added.
v1::RadioOpen load_radio(const RadioOptions &o);

// The parts of an open that RadioConfigure can change.
v1::RadioConfigure to_configure(const v1::RadioOpen &open);

// The channels a command addresses: the selected ones, else the configured
// ones of the direction, else channel 0.
std::vector<uint32_t> radio_channels(const v1::RadioOpen &open,
                                     const RadioOptions &o);

// The squelch flags of rx and stream create.
struct SquelchOptions {
  std::string threshold; // dBFS, or dB above the floor; empty: as preset
  std::string preset;    // --squelch-auto; empty: none
  std::string alpha;
  std::string tau; // seconds
  uint32_t ramp = 0;
  std::string hold; // seconds
  bool tags = true;
  std::string channel;
  std::string reference;    // absolute or noise
  std::string pre;          // seconds
  std::string min_open;     // seconds
  std::string noise_window; // seconds
};

// Adds --squelch, --squelch-auto [PRESET], --squelch-alpha, --squelch-tau,
// --squelch-ramp, --squelch-hold, --squelch-tags/--no-squelch-tags,
// --squelch-channel, --squelch-reference, --squelch-pre,
// --squelch-min-open and --squelch-noise-window.
void add_squelch_options(CLI::App *cmd, SquelchOptions &o);

// A named squelch preset: "adsb", a noise floor referenced squelch that
// passes whole Mode S frames. Throws UsageError for another name.
v1::Squelch squelch_preset(const std::string &name);

// The squelch the flags ask for, or none without --squelch or
// --squelch-auto: the preset, if any, with each flag given overriding it.
// Alpha is GNU Radio's default unless --squelch-alpha, --squelch-tau or
// the preset gives it.
std::optional<v1::Squelch> parse_squelch(const SquelchOptions &o);

// stream create's flags.
struct StreamOptions {
  std::string stream_id;
  std::string radio;
  std::string direction;
  std::vector<std::string> channels;
  std::string layout;
  std::string format;
  std::string socket;
  std::vector<std::string> endpoints;
  bool connect = false;
  bool tags = false;
  uint32_t hwm = 0;
  uint32_t items_per_message = 0;
  std::string compress;
  SquelchOptions squelch;
  std::string rtltcp;
  bool allow_control = false;
  uint32_t tuner_type = 0;
};

// A PERSISTENT StreamCreate from the flags.
v1::StreamCreate build_stream_create(const StreamOptions &o);

} // namespace sdrstream::ctl
