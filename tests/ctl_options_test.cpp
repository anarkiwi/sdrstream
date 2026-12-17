#include "commands.hpp"
#include "options.hpp"
#include "rx_support.hpp"

#include "sdrstream/common/sigmf.hpp"
#include "sdrstream/wire/wire.hpp"

#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <sstream>
#include <unistd.h>

namespace fs = std::filesystem;
namespace ctl = sdrstream::ctl;
namespace v1 = sdrstream::v1;
namespace wire = sdrstream::wire;
using ctl::UsageError;

namespace {

fs::path temp_dir(const std::string &name) {
  auto dir = fs::temp_directory_path() /
             ("sdrstream-ctlopt-" + name + "-" + std::to_string(getpid()));
  fs::remove_all(dir);
  fs::create_directories(dir);
  return dir;
}

TEST(CtlParse, Numbers) {
  EXPECT_EQ(ctl::parse_number("1090e6"), 1090e6);
  EXPECT_EQ(ctl::parse_number("1090M"), 1090e6);
  EXPECT_EQ(ctl::parse_number("2.4M"), 2.4e6);
  EXPECT_EQ(ctl::parse_number("100k"), 100e3);
  EXPECT_EQ(ctl::parse_number("100K"), 100e3);
  EXPECT_EQ(ctl::parse_number("1.5G"), 1.5e9);
  EXPECT_EQ(ctl::parse_number("-3"), -3);
  EXPECT_DOUBLE_EQ(ctl::parse_number("5u"), 5e-6);
  EXPECT_DOUBLE_EQ(ctl::parse_number("-40"), -40);
  for (const char *bad : {"", "M", "1m", "1 M", "abc", "1e", "inf", "1MM"}) {
    EXPECT_THROW(ctl::parse_number(bad), UsageError) << bad;
  }
  EXPECT_EQ(ctl::parse_uint("42"), 42u);
  EXPECT_EQ(ctl::parse_uint("0x1F"), 31u);
  for (const char *bad : {"", "-1", "0x", "1.5", "0xg"}) {
    EXPECT_THROW(ctl::parse_uint(bad), UsageError) << bad;
  }
  EXPECT_EQ(ctl::parse_channels({"0,1", "3", "4 5"}),
            (std::vector<uint32_t>{0, 1, 3, 4, 5}));
  EXPECT_THROW(ctl::parse_channels({"0,x"}), UsageError);
  EXPECT_THROW(ctl::parse_channels({"4294967296"}), UsageError);
}

TEST(CtlParse, Enums) {
  EXPECT_EQ(ctl::parse_format("CU8"), v1::CU8);
  EXPECT_EQ(ctl::parse_format("cs8"), v1::CS8);
  EXPECT_EQ(ctl::parse_format("cs16"), v1::CS16);
  EXPECT_EQ(ctl::parse_format("cf32"), v1::CF32);
  EXPECT_THROW(ctl::parse_format("fc32"), UsageError);
  EXPECT_EQ(ctl::parse_direction("TX"), v1::TX);
  EXPECT_EQ(ctl::parse_direction("rx"), v1::RX);
  EXPECT_THROW(ctl::parse_direction("both"), UsageError);
  EXPECT_EQ(ctl::parse_backend("UHD"), v1::UHD);
  EXPECT_EQ(ctl::parse_backend("soapy"), v1::SOAPY);
  EXPECT_THROW(ctl::parse_backend("rtl"), UsageError);
}

TEST(CtlParse, Timing) {
  auto t = ctl::parse_timing("+1.5", "");
  EXPECT_EQ(t.clock(), v1::Timing::DEVICE);
  EXPECT_EQ(t.rel_ns(), 1500000000);
  t = ctl::parse_timing("+2", "host");
  EXPECT_EQ(t.clock(), v1::Timing::HOST);
  EXPECT_EQ(t.rel_ns(), 2000000000);
  t = ctl::parse_timing("1700000000.25", "");
  EXPECT_EQ(t.clock(), v1::Timing::HOST);
  EXPECT_EQ(t.abs_ns(), 1700000000250000000);
  t = ctl::parse_timing("10", "DEVICE");
  EXPECT_EQ(t.clock(), v1::Timing::DEVICE);
  EXPECT_EQ(t.abs_ns(), 10000000000);
  t = ctl::parse_timing("pps", "");
  EXPECT_TRUE(t.next_pps());
  EXPECT_EQ(t.clock(), v1::Timing::DEVICE);
  EXPECT_THROW(ctl::parse_timing("pps", "host"), UsageError);
  EXPECT_THROW(ctl::parse_timing("+1", "gps"), UsageError);
  EXPECT_THROW(ctl::parse_timing("-1", ""), UsageError);
  EXPECT_THROW(ctl::parse_timing("+", ""), UsageError);
}

TEST(CtlParse, Values) {
  EXPECT_EQ(ctl::parse_value("abc", "").s(), "abc");
  EXPECT_EQ(ctl::parse_value("abc", "string").s(), "abc");
  EXPECT_TRUE(ctl::parse_value("true", "bool").b());
  EXPECT_TRUE(ctl::parse_value("1", "bool").b());
  EXPECT_FALSE(ctl::parse_value("FALSE", "bool").b());
  EXPECT_FALSE(ctl::parse_value("0", "bool").b());
  EXPECT_THROW(ctl::parse_value("yes", "bool"), UsageError);
  EXPECT_EQ(ctl::parse_value("-7", "int").i(), -7);
  EXPECT_THROW(ctl::parse_value("7x", "int"), UsageError);
  EXPECT_EQ(ctl::parse_value("0x10", "uint").u(), 16u);
  EXPECT_EQ(ctl::parse_value("1k", "double").d(), 1000.0);
  EXPECT_THROW(ctl::parse_value("1", "complex"), UsageError);
}

TEST(CtlRadioConfig, ConfigAndOverrides) {
  const auto dir = temp_dir("config");
  const auto cfg = dir / "radio.yaml";
  std::ofstream(cfg) << "radio_id: adsb\n"
                        "driver_args: driver=rtlsdr\n"
                        "clock_source: external\n"
                        "settings: {biastee: 'true'}\n"
                        "channels:\n"
                        "  - {channel: 0, freq: 1090e6, rate: 2.4e6}\n"
                        "  - {channel: 0, direction: TX, freq: 1e9}\n";
  ctl::RadioOptions o;
  o.config = cfg.string();
  auto open = ctl::load_radio(o);
  EXPECT_EQ(open.radio_id(), "adsb");
  EXPECT_EQ(open.backend(), v1::BACKEND_UNSPECIFIED);
  o.backend = "uhd";
  EXPECT_EQ(ctl::load_radio(o).backend(), v1::UHD);
  o.backend = "usrp";
  EXPECT_THROW(ctl::load_radio(o), UsageError);
  o.backend.clear();
  ASSERT_EQ(open.channels_size(), 2);
  EXPECT_EQ(ctl::radio_channels(open, o), std::vector<uint32_t>{0});

  o.radio_id = "r2";
  o.driver_args = "driver=sdrstream_sim";
  o.format = "cs16";
  o.freq = "1090.5M";
  o.gain = "30";
  o.bandwidth = "2M";
  o.antenna = "RX2";
  o.settings = {"a=1", "b=x=y"};
  open = ctl::load_radio(o);
  EXPECT_EQ(open.radio_id(), "r2");
  EXPECT_EQ(open.driver_args(), "driver=sdrstream_sim");
  EXPECT_EQ(open.format(), v1::CS16);
  EXPECT_EQ(open.settings().at("biastee"), "true");
  EXPECT_EQ(open.settings().at("b"), "x=y");
  ASSERT_EQ(open.channels_size(), 2);
  EXPECT_EQ(open.channels(0).freq(), 1090.5e6);
  EXPECT_EQ(open.channels(0).rate(), 2.4e6);
  EXPECT_EQ(open.channels(0).gain(), 30);
  EXPECT_EQ(open.channels(0).bandwidth(), 2e6);
  EXPECT_EQ(open.channels(0).antenna(), "RX2");
  // The TX channel is untouched by RX overrides.
  EXPECT_EQ(open.channels(1).freq(), 1e9);
  EXPECT_FALSE(open.channels(1).has_gain());

  o.channels = {"1"};
  o.rate = "1M";
  open = ctl::load_radio(o);
  ASSERT_EQ(open.channels_size(), 3);
  EXPECT_EQ(open.channels(2).channel(), 1u);
  EXPECT_EQ(open.channels(2).rate(), 1e6);
  EXPECT_EQ(open.channels(0).rate(), 2.4e6);

  o.direction = "tx";
  o.channels = {"0"};
  open = ctl::load_radio(o);
  EXPECT_EQ(open.channels(1).rate(), 1e6);
  o.channels = {"2"};
  open = ctl::load_radio(o);
  EXPECT_EQ(open.channels(2).direction(), v1::TX);

  const auto conf = ctl::to_configure(open);
  EXPECT_EQ(conf.radio_id(), "r2");
  EXPECT_EQ(conf.channels_size(), open.channels_size());
  EXPECT_EQ(conf.clock_source(), "external");
  EXPECT_FALSE(conf.has_time_source());
  EXPECT_EQ(conf.format(), v1::CS16);

  ctl::RadioOptions none;
  EXPECT_EQ(ctl::radio_channels(ctl::load_radio(none), none),
            std::vector<uint32_t>{0});
  EXPECT_EQ(ctl::load_radio(none).channels_size(), 0);

  ctl::RadioOptions bad;
  bad.settings = {"novalue"};
  EXPECT_THROW(ctl::load_radio(bad), UsageError);
  bad = {};
  bad.freq = "fast";
  EXPECT_THROW(ctl::load_radio(bad), UsageError);
  bad = {};
  bad.config = (dir / "missing.yaml").string();
  EXPECT_THROW(ctl::load_radio(bad), UsageError);
  std::ofstream(dir / "typo.yaml")
      << "channels: [{channel: 0, frequency: 1}]\n";
  bad.config = (dir / "typo.yaml").string();
  try {
    ctl::load_radio(bad);
    ADD_FAILURE();
  } catch (const UsageError &e) {
    EXPECT_NE(std::string(e.what()).find("channels[0].frequency"),
              std::string::npos)
        << e.what();
  }
  fs::remove_all(dir);
}

TEST(CtlStreamCreate, Builds) {
  ctl::StreamOptions o;
  o.stream_id = "s";
  o.radio = "r";
  o.channels = {"0,1"};
  o.layout = "interleaved";
  o.format = "cs8";
  o.socket = "pub";
  o.endpoints = {"tcp://*:5600"};
  o.tags = true;
  o.hwm = 10;
  o.items_per_message = 1000;
  auto sc = ctl::build_stream_create(o);
  EXPECT_EQ(sc.lifetime(), v1::PERSISTENT);
  EXPECT_EQ(sc.channels_size(), 2);
  EXPECT_EQ(sc.layout(), v1::INTERLEAVED);
  EXPECT_EQ(sc.wire_format(), v1::CS8);
  EXPECT_EQ(sc.zmq().socket(), v1::ZmqTransport::PUB);
  EXPECT_EQ(sc.zmq().endpoints(0), "tcp://*:5600");
  EXPECT_TRUE(sc.zmq().tags());
  EXPECT_EQ(sc.zmq().hwm(), 10u);
  EXPECT_EQ(sc.zmq().items_per_message(), 1000u);
  for (const char *s : {"push", "sub", "pull"}) {
    o.socket = s;
    EXPECT_NE(ctl::build_stream_create(o).zmq().socket(),
              v1::ZmqTransport::PUB);
  }
  o.socket = "dealer";
  EXPECT_THROW(ctl::build_stream_create(o), UsageError);
  o.socket = "";
  o.layout = "stacked";
  EXPECT_THROW(ctl::build_stream_create(o), UsageError);
  o.layout = "separate";
  o.direction = "tx";
  o.connect = true;
  EXPECT_EQ(ctl::build_stream_create(o).layout(), v1::SEPARATE);
  EXPECT_EQ(ctl::build_stream_create(o).direction(), v1::TX);
  EXPECT_TRUE(ctl::build_stream_create(o).zmq().connect());
  o.allow_control = true;
  EXPECT_THROW(ctl::build_stream_create(o), UsageError);

  ctl::StreamOptions r;
  r.stream_id = "t";
  r.radio = "r";
  r.rtltcp = "0.0.0.0:1234";
  r.allow_control = true;
  r.tuner_type = 5;
  sc = ctl::build_stream_create(r);
  EXPECT_TRUE(sc.has_rtltcp());
  EXPECT_EQ(sc.rtltcp().listen(), "0.0.0.0:1234");
  EXPECT_TRUE(sc.rtltcp().allow_control());
  EXPECT_EQ(sc.rtltcp().tuner_type(), 5u);
  r.tags = true;
  EXPECT_THROW(ctl::build_stream_create(r), UsageError);
  r.tags = false;
  r.compress = "zstd";
  EXPECT_THROW(ctl::build_stream_create(r), UsageError);
}

TEST(CtlStreamCreate, Compression) {
  ctl::StreamOptions o;
  o.stream_id = "s";
  o.radio = "r";
  EXPECT_FALSE(ctl::build_stream_create(o).zmq().has_compression());
  o.compress = "ZSTD:5";
  auto sc = ctl::build_stream_create(o);
  EXPECT_EQ(sc.zmq().compression().codec(), v1::Compression::ZSTD);
  EXPECT_EQ(sc.zmq().compression().level(), 5);
  o.compress = "none";
  EXPECT_EQ(ctl::build_stream_create(o).zmq().compression().codec(),
            v1::Compression::NONE);
  for (const char *bad : {"zstd:", "zstd:fast", "zstd:1000", "lz4"}) {
    o.compress = bad;
    EXPECT_THROW(ctl::build_stream_create(o), UsageError) << bad;
  }
  EXPECT_EQ(ctl::parse_compression("zstd").level(), 1);
}

TEST(CtlStreamCreate, Squelch) {
  ctl::StreamOptions o;
  o.stream_id = "s";
  o.radio = "r";
  EXPECT_FALSE(ctl::build_stream_create(o).zmq().has_squelch());
  o.squelch.threshold = "-40";
  auto sq = ctl::build_stream_create(o).zmq().squelch();
  EXPECT_EQ(sq.threshold_db(), -40);
  EXPECT_EQ(sq.alpha(), 1e-4);
  EXPECT_EQ(sq.tau(), 0);
  EXPECT_TRUE(sq.tags());
  EXPECT_FALSE(sq.has_trigger_channel());
  o.squelch.tau = "5u";
  o.squelch.ramp = 4;
  o.squelch.hold = "100u";
  o.squelch.tags = false;
  o.squelch.channel = "1";
  sq = ctl::build_stream_create(o).zmq().squelch();
  EXPECT_EQ(sq.alpha(), 0);
  EXPECT_DOUBLE_EQ(sq.tau(), 5e-6);
  EXPECT_EQ(sq.ramp(), 4u);
  EXPECT_DOUBLE_EQ(sq.hold(), 1e-4);
  EXPECT_FALSE(sq.tags());
  EXPECT_EQ(sq.trigger_channel(), 1u);
  o.squelch.alpha = "0.5";
  EXPECT_THROW(ctl::build_stream_create(o), UsageError);
  o.squelch.tau.clear();
  EXPECT_EQ(ctl::build_stream_create(o).zmq().squelch().alpha(), 0.5);
  o.squelch.channel = "0x100000000";
  EXPECT_THROW(ctl::build_stream_create(o), UsageError);
  o.squelch.channel = "x";
  EXPECT_THROW(ctl::build_stream_create(o), UsageError);
  o.squelch.channel.clear();
  o.squelch.threshold = "loud";
  EXPECT_THROW(ctl::build_stream_create(o), UsageError);
  ctl::SquelchOptions lone;
  lone.ramp = 3;
  EXPECT_THROW(ctl::parse_squelch(lone), UsageError);
  lone.ramp = 0;
  EXPECT_FALSE(ctl::parse_squelch(lone));
  lone.hold = "1";
  EXPECT_THROW(ctl::parse_squelch(lone), UsageError);
  o.squelch.threshold = "-40";
  o.rtltcp = "0.0.0.0:1234";
  EXPECT_THROW(ctl::build_stream_create(o), UsageError);
}

TEST(CtlStreamCreate, SquelchAuto) {
  ctl::SquelchOptions o;
  o.preset = "adsb";
  auto sq = *ctl::parse_squelch(o);
  EXPECT_EQ(sq.reference(), v1::Squelch::NOISE_FLOOR);
  EXPECT_EQ(sq.threshold_db(), 7.0);
  EXPECT_EQ(sq.alpha(), 0.0);
  EXPECT_DOUBLE_EQ(sq.tau(), 1e-6);
  EXPECT_DOUBLE_EQ(sq.pre(), 1e-5);
  EXPECT_DOUBLE_EQ(sq.hold(), 8e-6);
  EXPECT_DOUBLE_EQ(sq.min_open(), 1.25e-4);
  EXPECT_EQ(sq.noise_window(), 0.0);
  EXPECT_EQ(sq.ramp(), 0u);
  EXPECT_TRUE(sq.tags());
  EXPECT_EQ(sq.SerializeAsString(),
            ctl::squelch_preset("ADSB").SerializeAsString());

  // Flags given override the preset; --squelch is then dB above the floor.
  o.threshold = "10";
  o.alpha = "0.5";
  o.pre = "0";
  o.min_open = "200u";
  o.noise_window = "1";
  o.hold = "2u";
  o.tags = false;
  sq = *ctl::parse_squelch(o);
  EXPECT_EQ(sq.threshold_db(), 10.0);
  EXPECT_EQ(sq.alpha(), 0.5);
  EXPECT_EQ(sq.tau(), 0.0);
  EXPECT_EQ(sq.pre(), 0.0);
  EXPECT_DOUBLE_EQ(sq.min_open(), 2e-4);
  EXPECT_EQ(sq.noise_window(), 1.0);
  EXPECT_DOUBLE_EQ(sq.hold(), 2e-6);
  EXPECT_FALSE(sq.tags());
  EXPECT_EQ(sq.reference(), v1::Squelch::NOISE_FLOOR);
  o.reference = "Absolute";
  EXPECT_EQ(ctl::parse_squelch(o)->reference(), v1::Squelch::ABSOLUTE);
  o.reference = "relative";
  EXPECT_THROW(ctl::parse_squelch(o), UsageError);
  o.reference.clear();
  o.preset = "vhf";
  EXPECT_THROW(ctl::parse_squelch(o), UsageError);

  // Without a preset, the reference and timing flags apply to --squelch.
  ctl::SquelchOptions plain;
  plain.threshold = "12";
  plain.reference = "noise";
  plain.pre = "5u";
  sq = *ctl::parse_squelch(plain);
  EXPECT_EQ(sq.reference(), v1::Squelch::NOISE_FLOOR);
  EXPECT_EQ(sq.alpha(), 1e-4);
  EXPECT_DOUBLE_EQ(sq.pre(), 5e-6);
  for (auto field :
       {&ctl::SquelchOptions::reference, &ctl::SquelchOptions::pre,
        &ctl::SquelchOptions::min_open, &ctl::SquelchOptions::noise_window}) {
    ctl::SquelchOptions lone;
    lone.*field = "1";
    EXPECT_THROW(ctl::parse_squelch(lone), UsageError);
  }

  ctl::StreamOptions so;
  so.stream_id = "s";
  so.radio = "r";
  so.squelch.preset = "adsb";
  EXPECT_EQ(ctl::build_stream_create(so).zmq().squelch().reference(),
            v1::Squelch::NOISE_FLOOR);
  so.rtltcp = "0.0.0.0:1234";
  EXPECT_THROW(ctl::build_stream_create(so), UsageError);
}

TEST(CtlStreamCreate, SquelchAutoFlag) {
  const auto parse = [](std::vector<std::string> args) {
    CLI::App app;
    ctl::SquelchOptions o;
    ctl::add_squelch_options(&app, o);
    std::string output;
    app.add_option("-o", output);
    std::reverse(args.begin(), args.end());
    app.parse(args);
    return o;
  };
  EXPECT_EQ(parse({}).preset, "");
  EXPECT_EQ(parse({"--squelch-auto"}).preset, "adsb");
  EXPECT_EQ(parse({"--squelch-auto", "-o", "-"}).preset, "adsb");
  EXPECT_EQ(parse({"--squelch-auto=adsb"}).preset, "adsb");
  const auto o = parse({"--squelch-auto", "--squelch=10", "--squelch-reference",
                        "absolute", "--squelch-pre", "2u", "--squelch-min-open",
                        "1m", "--squelch-noise-window", "0.25"});
  EXPECT_EQ(o.threshold, "10");
  EXPECT_EQ(o.reference, "absolute");
  EXPECT_EQ(o.pre, "2u");
  EXPECT_EQ(o.min_open, "1m");
  EXPECT_EQ(o.noise_window, "0.25");
}

TEST(CtlSquelchMeter, OpenFromTags) {
  const auto tag = [](uint64_t offset, std::string_view key) {
    return wire::Tag{offset, std::string(key), {}};
  };
  ctl::SquelchMeter m;
  m.add(0, 100, {});
  EXPECT_EQ(m.open(), 0u);
  m.add(100, 100,
        {tag(110, wire::SQUELCH_SOB), tag(150, wire::SQUELCH_EOB),
         tag(180, wire::SQUELCH_SOB), tag(120, wire::RX_TIME)});
  EXPECT_EQ(m.open(), 60u);
  m.add(200, 50, {tag(230, wire::SQUELCH_EOB), tag(260, wire::SQUELCH_SOB)});
  EXPECT_EQ(m.open(), 90u);
  m.add(250, 10, {tag(250, wire::SQUELCH_SOB), tag(250, wire::SQUELCH_EOB)});
  EXPECT_EQ(m.open(), 90u);
  EXPECT_EQ(m.samples(), 260u);
  m.add(260, 10, {tag(260, wire::SQUELCH_SOB)});
  m.restart();
  m.add(300, 10, {});
  EXPECT_EQ(m.open(), 100u);
  EXPECT_EQ(m.samples(), 280u);
}

TEST(CtlEndpoints, ServerAndData) {
  EXPECT_EQ(ctl::server_host("radio-host:50051"), "radio-host");
  EXPECT_EQ(ctl::server_host("[::1]:50051"), "[::1]");
  EXPECT_EQ(ctl::server_host("unix:/run/s.sock"), "");
  EXPECT_EQ(ctl::server_socket_dir("unix:///run/sdrstream/s.sock"),
            "/run/sdrstream");
  EXPECT_EQ(ctl::server_socket_dir("unix:/tmp/s.sock"), "/tmp");
  EXPECT_EQ(ctl::server_socket_dir("host:1"), "");

  EXPECT_EQ(ctl::bind_endpoint("", "unix:///run/sdrstream/s.sock", "7-0"),
            "ipc:///run/sdrstream/rx-7-0.ipc");
  EXPECT_EQ(ctl::bind_endpoint("", "host:1", "7-0"), "tcp://*:0");
  EXPECT_EQ(ctl::bind_endpoint("tcp://radio-host:5600", "host:1", "x"),
            "tcp://*:5600");
  EXPECT_EQ(ctl::bind_endpoint("ipc:///tmp/x.ipc", "host:1", "x"),
            "ipc:///tmp/x.ipc");

  EXPECT_EQ(ctl::connect_endpoint("ipc:///tmp/x.ipc", "", "host:1"),
            "ipc:///tmp/x.ipc");
  EXPECT_EQ(ctl::connect_endpoint("tcp://0.0.0.0:41000", "", "radio:50051"),
            "tcp://radio:41000");
  EXPECT_EQ(ctl::connect_endpoint("tcp://0.0.0.0:5600", "tcp://10.0.0.2:5600",
                                  "radio:50051"),
            "tcp://10.0.0.2:5600");
  EXPECT_EQ(ctl::connect_endpoint("tcp://0.0.0.0:5600", "tcp://*:5600",
                                  "radio:50051"),
            "tcp://radio:5600");
  EXPECT_EQ(ctl::connect_endpoint("tcp://0.0.0.0:5600", "", "unix:/run/s.sock"),
            "tcp://127.0.0.1:5600");
}

TEST(CtlProgress, Line) {
  EXPECT_EQ(ctl::si(999), "999");
  EXPECT_EQ(ctl::si(2.4e6), "2.40M");
  EXPECT_EQ(ctl::si(1500), "1.50k");
  EXPECT_EQ(ctl::clock_text(65), "01:05");
  EXPECT_EQ(ctl::clock_text(3725), "1:02:05");
  EXPECT_EQ(ctl::clock_text(-1), "00:00");

  std::ostringstream err;
  ctl::Progress p(err, true, 2400000, std::chrono::milliseconds(0));
  EXPECT_EQ(p.line(1200000, 1, 3, 1.5, 2.4e6),
            "rx:  50%|##########          | 1.20M/2.40M samples "
            "[00:01<00:00, 2.40M samples/s, errors 1, dropped 3]");
  ctl::Progress open(err, true, std::nullopt);
  EXPECT_EQ(open.line(5000, 0, 0, 65, 0.0),
            "rx: 5.00k samples [01:05, 0 samples/s, errors 0, dropped 0]");
  EXPECT_EQ(open.line(0, 0, 0, 3, std::nullopt),
            "rx: 0 samples [00:03, waiting, errors 0, dropped 0]");
  EXPECT_EQ(p.line(0, 0, 0, 3, std::nullopt),
            "rx:   0%|                    | 0/2.40M samples "
            "[00:03<00:00, waiting, errors 0, dropped 0]");
  // The rate counts from the first read, not from the start: a burst
  // arriving after a timed start is not divided by a near-zero interval.
  EXPECT_EQ(ctl::Progress::rate(0, 0.0), 0.0);
  EXPECT_EQ(ctl::Progress::rate(16384, 0.0), 0.0);
  EXPECT_EQ(ctl::Progress::rate(16384, 1e-6), 0.0);
  EXPECT_EQ(ctl::Progress::rate(2000000, 1.0), 2e6);
  p.update(0, 0, 0);
  EXPECT_NE(err.str().find("waiting"), std::string::npos);
  p.update(100, 0, 0);
  p.finish(200, 0, 0);
  EXPECT_EQ(err.str().front(), 'r');
  EXPECT_NE(err.str().find("\rrx: "), std::string::npos);
  EXPECT_EQ(err.str().back(), '\n');
  // The first read does not count toward the rate.
  EXPECT_NE(err.str().find(", 0 samples/s"), std::string::npos);

  std::ostringstream quiet;
  ctl::Progress q(quiet, false, 10, std::chrono::milliseconds(0));
  q.update(1, 0, 0);
  q.finish(1, 0, 0);
  EXPECT_TRUE(quiet.str().empty());
}

TEST(CtlProgress, Wire) {
  std::ostringstream err;
  ctl::Progress p(err, true, std::nullopt, std::chrono::milliseconds(0));
  EXPECT_EQ(p.wire_fields(1e6), "");
  p.set_wire(1000, 1000, false);
  EXPECT_EQ(p.wire_fields(1.5e6), ", wire 12.00 Mbps");
  p.set_wire(1000, 3500, true);
  EXPECT_EQ(p.wire_fields(0), ", wire 0.00 Mbps, ratio 3.50");
  p.update(0, 0, 0);
  EXPECT_NE(err.str().find("dropped 0, wire 0.00 Mbps, ratio 3.50]"),
            std::string::npos)
      << err.str();
  EXPECT_EQ(p.squelch_fields(), "");
  p.set_squelch(0, 0);
  EXPECT_EQ(p.squelch_fields(), ", open 0.0%");
  p.set_squelch(1, 8);
  EXPECT_EQ(p.squelch_fields(), ", open 12.5%");
  p.update(0, 0, 0);
  EXPECT_NE(err.str().find("ratio 3.50, open 12.5%]"), std::string::npos)
      << err.str();
  p.set_floor(-42.06);
  EXPECT_EQ(p.squelch_fields(), ", open 12.5%, floor -42.1 dBFS");
  ctl::Progress f(err, true, std::nullopt);
  f.set_floor(-7.0);
  EXPECT_EQ(f.squelch_fields(), ", floor -7.0 dBFS");
  // Before anything arrives there is no ratio.
  ctl::Progress q(err, true, std::nullopt);
  q.set_wire(0, 0, true);
  EXPECT_EQ(q.wire_fields(0), ", wire 0.00 Mbps");
}

TEST(CtlRetry, Policy) {
  EXPECT_EQ(ctl::parse_retry("forever"), std::nullopt);
  EXPECT_EQ(ctl::parse_retry("3"), 3u);
  EXPECT_THROW(ctl::parse_retry("often"), UsageError);

  ctl::RetryPolicy none(0, 1, 30);
  EXPECT_EQ(none.next(0), std::nullopt);

  ctl::RetryPolicy two(2, 1, 4);
  EXPECT_EQ(two.next(0), 1.0);
  EXPECT_EQ(two.next(0), 2.0);
  EXPECT_EQ(two.next(0), std::nullopt);
  EXPECT_EQ(two.failures(), 3u);
  // Streaming for the longest delay resets the count and the delay.
  EXPECT_EQ(two.next(4), 1.0);
  EXPECT_EQ(two.failures(), 1u);

  ctl::RetryPolicy forever(std::nullopt, 1, 30);
  std::vector<double> delays;
  for (int i = 0; i < 8; ++i) {
    delays.push_back(*forever.next(1));
  }
  EXPECT_EQ(delays, (std::vector<double>{1, 2, 4, 8, 16, 30, 30, 30}));
  // A longest delay below the first is raised to it.
  ctl::RetryPolicy flat(std::nullopt, 5, 1);
  EXPECT_EQ(flat.next(0), 5.0);
  EXPECT_EQ(flat.next(0), 5.0);
}

TEST(CtlProgress, Reconnects) {
  std::ostringstream err;
  ctl::Progress p(err, true, std::nullopt, std::chrono::milliseconds(0));
  p.update(100, 0, 0);
  p.log("rx: attempt 1 failed: x; retrying in 1 s");
  p.reconnecting(100);
  EXPECT_EQ(p.line(100, 0, 0, 1, std::nullopt),
            "rx: 100 samples [00:01, waiting, errors 0, dropped 0, "
            "reconnects 1]");
  p.update(100, 0, 0);
  EXPECT_NE(err.str().find("\r\x1b[Krx: attempt 1 failed: x; retrying in "
                           "1 s\nrx: 100 samples [00:00, waiting"),
            std::string::npos)
      << err.str();
  ctl::Progress quiet(err, false, std::nullopt);
  quiet.log("shown");
  EXPECT_NE(err.str().find("shown\n"), std::string::npos);
}

class RecorderTest : public ::testing::Test {
protected:
  void SetUp() override { dir_ = temp_dir("recorder"); }
  void TearDown() override { fs::remove_all(dir_); }

  static sdrstream::ReadResult read(uint64_t offset, size_t n,
                                    std::optional<int64_t> time = {}) {
    sdrstream::ReadResult r;
    r.offset = offset;
    r.n = n;
    if (time) {
      r.timed = true;
      r.time_ns = *time;
    }
    return r;
  }

  fs::path dir_;
};

constexpr int64_t kT = 1700000000LL * 1000000000LL;

TEST_F(RecorderTest, SigmfCapturesAndAnnotations) {
  ctl::RecorderOptions o;
  o.output = (dir_ / "cap").string();
  o.format = v1::CS16;
  o.rate = 1e6;
  o.freq = 100e6;
  o.have_freq = true;
  o.time_offset_ns = 1000;
  o.global.recorder = "sdrstream";
  std::ostringstream out;
  ctl::Recorder rec(o, out);
  std::vector<int16_t> buf(2 * 100);
  for (size_t i = 0; i < buf.size(); ++i) {
    buf[i] = static_cast<int16_t>(i);
  }
  void *ptrs[] = {buf.data()};
  // The first read starts a capture at its rx_time.
  EXPECT_TRUE(rec.add(read(0, 100, kT), ptrs, 100));
  // A read whose rx_time follows on does not.
  EXPECT_TRUE(rec.add(read(100, 100, kT + 100000), ptrs, 100));
  // An rx_error is annotated; the gap in offsets is counted as dropped and
  // the later rx_time starts a capture.
  auto err = read(200, 0);
  err.error = "overflow";
  err.error_time_ns = kT + 200000;
  err.tags.push_back({200, "rx_error", {}});
  EXPECT_TRUE(rec.add(err, ptrs, 0));
  EXPECT_TRUE(rec.add(read(250, 100, kT + 250000), ptrs, 50));
  // A frequency change starts a capture at its sample.
  auto tuned = read(350, 100);
  v1::Value f;
  f.set_d(101e6);
  tuned.tags.push_back({370, std::string(wire::RX_FREQ), f});
  // An unchanged frequency and a tag past the samples written do not.
  v1::Value same;
  same.set_d(101e6);
  tuned.tags.push_back({380, std::string(wire::RX_FREQ), same});
  tuned.tags.push_back({449, std::string(wire::RX_FREQ), f});
  EXPECT_TRUE(rec.add(tuned, ptrs, 60));
  EXPECT_EQ(rec.samples(), 310u);
  EXPECT_EQ(rec.errors(), 1u);
  EXPECT_EQ(rec.dropped(), 50u);
  rec.finish();
  EXPECT_TRUE(out.str().empty());

  sdrstream::sigmf::Reader r(dir_ / "cap");
  EXPECT_EQ(r.samples(), 310u);
  const auto &m = r.metadata();
  EXPECT_EQ(m.global.datatype, "ci16_le");
  EXPECT_EQ(m.global.sample_rate, 1e6);
  ASSERT_EQ(m.captures.size(), 3u);
  EXPECT_EQ(m.captures[0].sample_start, 0u);
  EXPECT_EQ(m.captures[0].datetime_ns, kT + 1000);
  EXPECT_EQ(m.captures[0].frequency, 100e6);
  EXPECT_EQ(m.captures[1].sample_start, 200u);
  EXPECT_EQ(m.captures[1].datetime_ns, kT + 250000 + 1000);
  EXPECT_EQ(m.captures[2].sample_start, 270u);
  EXPECT_EQ(m.captures[2].frequency, 101e6);
  EXPECT_EQ(m.captures[2].datetime_ns, kT + 250000 + 1000 + 70000);
  ASSERT_EQ(m.annotations.size(), 2u);
  EXPECT_EQ(m.annotations[0].sample_start, 200u);
  EXPECT_EQ(m.annotations[0].label, "overflow");
  EXPECT_NE(m.annotations[0].comment.find("2023-11-14T22:13:20.000201000Z"),
            std::string::npos)
      << m.annotations[0].comment;
  EXPECT_EQ(m.annotations[1].label, "dropped");
  EXPECT_EQ(m.annotations[1].comment, "50 samples dropped");
  std::vector<int16_t> back(2 * 310);
  ASSERT_EQ(r.read(back.data(), 310), 310u);
  EXPECT_EQ(back[2 * 100], 0);
  EXPECT_EQ(back[2 * 249 + 1], 99);
}

TEST_F(RecorderTest, InterruptedStartsANewSegment) {
  ctl::RecorderOptions o;
  o.output = (dir_ / "resume").string();
  o.format = v1::CS16;
  o.rate = 1e6;
  o.freq = 100e6;
  o.have_freq = true;
  std::ostringstream out;
  ctl::Recorder rec(o, out);
  std::vector<int16_t> buf(2 * 100);
  void *ptrs[] = {buf.data()};
  EXPECT_TRUE(rec.add(read(0, 100, kT), ptrs, 100));
  EXPECT_TRUE(rec.add(read(100, 100, kT + 100000), ptrs, 100));
  rec.interrupted("session ended: UNAVAILABLE: gone");
  rec.interrupted("radio open: CANCELLED: still gone");
  rec.resume(5000, 101e6);
  // A new stream counts offsets from 0 again: no drop, and a capture with
  // the new frequency and time offset even though the time follows on.
  EXPECT_TRUE(rec.add(read(0, 100, kT + 200000), ptrs, 100));
  EXPECT_EQ(rec.dropped(), 0u);
  rec.finish();
  sdrstream::sigmf::Reader r(dir_ / "resume");
  const auto &m = r.metadata();
  ASSERT_EQ(m.captures.size(), 2u);
  EXPECT_EQ(m.captures[1].sample_start, 200u);
  EXPECT_EQ(m.captures[1].frequency, 101e6);
  EXPECT_EQ(m.captures[1].datetime_ns, kT + 205000);
  ASSERT_EQ(m.annotations.size(), 1u);
  EXPECT_EQ(m.annotations[0].label, "reconnect");
  EXPECT_EQ(m.annotations[0].sample_start, 200u);
  EXPECT_EQ(m.annotations[0].comment, "session ended: UNAVAILABLE: gone");
}

TEST_F(RecorderTest, UntimedStartsAtHostTime) {
  ctl::RecorderOptions o;
  o.output = (dir_ / "u").string();
  o.format = v1::CU8;
  std::ostringstream out;
  ctl::Recorder rec(o, out);
  std::vector<uint8_t> buf(20);
  void *ptrs[] = {buf.data()};
  rec.add(read(0, 10), ptrs, 10);
  rec.add(read(10, 10), ptrs, 10);
  rec.finish();
  sdrstream::sigmf::Reader r(dir_ / "u");
  ASSERT_EQ(r.metadata().captures.size(), 1u);
  EXPECT_TRUE(r.metadata().captures[0].datetime_ns);
  EXPECT_FALSE(r.metadata().captures[0].frequency);
  EXPECT_FALSE(r.metadata().global.sample_rate);
}

TEST_F(RecorderTest, RawFileInterleavesChannels) {
  ctl::RecorderOptions o;
  o.output = (dir_ / "raw.cs8").string();
  o.raw = true;
  o.format = v1::CS8;
  o.channels = 2;
  std::ostringstream out;
  ctl::Recorder rec(o, out);
  std::vector<int8_t> a = {1, 2, 3, 4}, b = {-1, -2, -3, -4};
  void *ptrs[] = {a.data(), b.data()};
  EXPECT_TRUE(rec.add(read(0, 2), ptrs, 2));
  rec.finish();
  std::ifstream in(dir_ / "raw.cs8", std::ios::binary);
  std::string bytes((std::istreambuf_iterator<char>(in)),
                    std::istreambuf_iterator<char>());
  EXPECT_EQ(bytes, std::string("\x01\x02\xff\xfe\x03\x04\xfd\xfc", 8));
  EXPECT_TRUE(out.str().empty());

  o.output = (dir_ / "no/such/dir").string();
  EXPECT_THROW(ctl::Recorder(o, out), std::runtime_error);
}

TEST_F(RecorderTest, StreamOutputReportsAClosedReader) {
  ctl::RecorderOptions o;
  o.output = "-";
  o.format = v1::CU8;
  std::ostringstream out;
  ctl::Recorder rec(o, out);
  std::vector<uint8_t> buf = {1, 2, 3, 4};
  void *ptrs[] = {buf.data()};
  EXPECT_TRUE(rec.add(read(0, 2), ptrs, 2));
  EXPECT_EQ(out.str(), std::string("\x01\x02\x03\x04", 4));
  out.setstate(std::ios::badbit);
  EXPECT_FALSE(rec.add(read(2, 2), ptrs, 2));
  EXPECT_EQ(rec.samples(), 2u);
  // Reads without samples write nothing.
  EXPECT_TRUE(rec.add(read(4, 0), ptrs, 0));
}

} // namespace
