#include "sdrstream/dsp/squelch.hpp"
#include "sdrstream/wire/wire.hpp"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <fstream>
#include <limits>
#include <numbers>
#include <random>
#include <sstream>
#include <stdexcept>
#include <string>
#include <type_traits>
#include <vector>

namespace sdrstream::dsp {
namespace {

using cf = std::complex<float>;

struct GoldenCase {
  std::string name;
  SquelchConfig config;
  std::vector<std::pair<size_t, std::string>> edges;
};

std::vector<cf> read_cf32(const std::string &name) {
  std::ifstream in(std::string(DSP_FIXTURES) + "/" + name + ".cf32",
                   std::ios::binary);
  EXPECT_TRUE(in) << name;
  std::vector<cf> out;
  cf v;
  while (in.read(reinterpret_cast<char *>(&v), sizeof v)) {
    out.push_back(v);
  }
  return out;
}

std::vector<GoldenCase> read_cases() {
  std::ifstream in(std::string(DSP_FIXTURES) + "/cases.txt");
  std::vector<GoldenCase> cases;
  std::string line;
  while (std::getline(in, line)) {
    std::istringstream fields(line);
    GoldenCase c;
    fields >> c.name >> c.config.threshold_db >> c.config.alpha >>
        c.config.ramp;
    std::string edge;
    while (fields >> edge) {
      const auto colon = edge.find(':');
      c.edges.emplace_back(std::stoul(edge.substr(0, colon)),
                           edge.substr(colon + 1));
    }
    cases.push_back(std::move(c));
  }
  return cases;
}

std::vector<std::pair<size_t, std::string>>
named(const std::vector<Edge> &edges) {
  std::vector<std::pair<size_t, std::string>> out;
  for (const auto &e : edges) {
    out.emplace_back(e.index, e.kind == Edge::SOB ? "sob" : "eob");
  }
  std::ranges::sort(out);
  return out;
}

// Run the squelch over a buffer of items in calls of the given sizes
// (cycled), returning edges with absolute indices.
template <typename T>
std::vector<Edge> run_split(PowerSquelch &squelch, v1::SampleFormat format,
                            std::vector<std::vector<T> *> channels,
                            size_t items, const std::vector<size_t> &sizes,
                            std::optional<size_t> trigger = std::nullopt) {
  const size_t scalars = wire::sample_size(format) / sizeof(T);
  std::vector<Edge> all;
  size_t offset = 0;
  for (size_t call = 0; offset < items; ++call) {
    const size_t n = std::min(sizes[call % sizes.size()], items - offset);
    std::vector<void *> ptrs;
    for (auto *ch : channels) {
      ptrs.push_back(ch->data() + offset * scalars);
    }
    std::vector<Edge> edges;
    squelch.process(format, ptrs, n, trigger, edges);
    for (auto e : edges) {
      EXPECT_LT(e.index, n);
      e.index += offset;
      all.push_back(e);
    }
    offset += n;
  }
  return all;
}

std::vector<size_t> random_sizes(unsigned seed, size_t max) {
  std::mt19937 rng(seed);
  std::uniform_int_distribution<size_t> dist(0, max);
  std::vector<size_t> sizes(64);
  for (auto &s : sizes) {
    s = dist(rng);
  }
  sizes.push_back(1);
  return sizes;
}

class Golden : public ::testing::TestWithParam<std::vector<size_t>> {};

TEST_P(Golden, MatchesGnuRadioCf32) {
  const auto input = read_cf32("input");
  ASSERT_FALSE(input.empty());
  const auto cases = read_cases();
  ASSERT_EQ(cases.size(), 8u);
  for (const auto &c : cases) {
    SCOPED_TRACE(c.name);
    const auto expected = read_cf32(c.name);
    ASSERT_EQ(expected.size(), input.size());
    auto data = input;
    PowerSquelch squelch(c.config);
    const auto edges =
        run_split(squelch, v1::CF32, std::vector<std::vector<cf> *>{&data},
                  data.size(), GetParam());
    EXPECT_EQ(named(edges), c.edges);
    size_t mismatches = 0;
    for (size_t i = 0; i < data.size(); ++i) {
      if (std::abs(data[i] - expected[i]) > 1e-6f) {
        ++mismatches;
        ADD_FAILURE() << "item " << i << ": " << data[i]
                      << " != " << expected[i];
      }
      if (mismatches > 5) {
        break;
      }
    }
  }
}

INSTANTIATE_TEST_SUITE_P(Squelch, Golden,
                         ::testing::Values(std::vector<size_t>{1u << 20},
                                           std::vector<size_t>{1},
                                           std::vector<size_t>{7, 0, 1000},
                                           random_sizes(1, 3000),
                                           random_sizes(2, 20)));

TEST(Squelch, GoldenEdgesAsCs8) {
  const auto input = read_cf32("input");
  for (const auto &c : read_cases()) {
    SCOPED_TRACE(c.name);
    const auto expected = read_cf32(c.name);
    std::vector<int8_t> data(2 * input.size());
    wire::convert(v1::CF32, input.data(), v1::CS8, data.data(), input.size());
    PowerSquelch squelch(c.config);
    const auto edges =
        run_split(squelch, v1::CS8, std::vector<std::vector<int8_t> *>{&data},
                  input.size(), random_sizes(3, 5000));
    EXPECT_EQ(named(edges), c.edges);
    std::vector<cf> out(input.size());
    wire::convert(v1::CS8, data.data(), v1::CF32, out.data(), out.size());
    for (size_t i = 0; i < out.size(); ++i) {
      ASSERT_NEAR(out[i].real(), expected[i].real(), 0.51f / 127) << i;
      ASSERT_NEAR(out[i].imag(), expected[i].imag(), 0.51f / 127) << i;
    }
  }
}

template <typename T> std::vector<T> all_values(size_t items) {
  std::vector<T> v(2 * items);
  for (size_t i = 0; i < v.size(); ++i) {
    if constexpr (std::is_floating_point_v<T>) {
      v[i] = static_cast<T>(static_cast<int>(i % 201) - 100) / 100;
    } else {
      v[i] = static_cast<T>(std::numeric_limits<T>::min() + i * 251);
    }
  }
  return v;
}

template <typename T> void expect_conversion(v1::SampleFormat format) {
  const size_t items = 70000;
  const auto in = all_values<T>(items);
  std::vector<float> expected(2 * items), got(2 * items);
  std::vector<int8_t> scratch(2 * items);
  wire::convert(format, in.data(), v1::CF32, expected.data(), items);
  to_cf32(format, in.data(), got.data(), scratch.data(), items);
  for (size_t i = 0; i < got.size(); ++i) {
    ASSERT_NEAR(got[i], expected[i], 1e-6f) << i << " " << +in[i];
  }
}

TEST(Squelch, VolkConversionMatchesWire) {
  expect_conversion<int16_t>(v1::CS16);
  expect_conversion<int8_t>(v1::CS8);
  expect_conversion<uint8_t>(v1::CU8);
  expect_conversion<float>(v1::CF32);
  float f = 0;
  EXPECT_THROW(to_cf32(v1::FORMAT_UNSPECIFIED, &f, &f, nullptr, 1),
               std::invalid_argument);
}

template <typename T> void expect_closed_zero(v1::SampleFormat format, T zero) {
  SCOPED_TRACE(v1::SampleFormat_Name(format));
  auto data = all_values<T>(20000);
  PowerSquelch squelch({.threshold_db = 10.0, .alpha = 1.0, .ramp = 4});
  std::vector<Edge> edges;
  const std::vector<void *> ptrs{data.data()};
  squelch.process(format, ptrs, data.size() / 2, std::nullopt, edges);
  EXPECT_TRUE(edges.empty());
  EXPECT_FALSE(squelch.open());
  EXPECT_TRUE(std::ranges::all_of(data, [&](T v) { return v == zero; }));
}

TEST(Squelch, ClosedIsFormatZero) {
  expect_closed_zero<int16_t>(v1::CS16, 0);
  expect_closed_zero<int8_t>(v1::CS8, 0);
  expect_closed_zero<uint8_t>(v1::CU8, 127);
  expect_closed_zero<float>(v1::CF32, 0.0f);
}

double window(unsigned k, unsigned ramp) {
  return 0.5 - std::cos(std::numbers::pi * k / ramp) / 2.0;
}

// Channel 0 triggers: full scale for [on, off), silent elsewhere. Channel 1
// holds a constant sample, so its output is the envelope times that sample.
template <typename T>
void expect_ramp(v1::SampleFormat format, T zero, T level) {
  SCOPED_TRACE(v1::SampleFormat_Name(format));
  constexpr unsigned ramp = 8;
  constexpr size_t on = 10, off = 40, items = 80;
  std::vector<T> trigger(2 * items, zero), tone(2 * items, level);
  for (size_t i = on; i < off; ++i) {
    trigger[2 * i] = level;
  }
  PowerSquelch squelch({.threshold_db = -20.0, .alpha = 1.0, .ramp = ramp});
  const auto edges =
      run_split(squelch, format, std::vector<std::vector<T> *>{&trigger, &tone},
                items, {3, 50}, 0);
  const std::vector<Edge> expected_edges{{on + ramp + 1, Edge::SOB},
                                         {off + ramp, Edge::EOB}};
  EXPECT_EQ(edges, expected_edges);

  const T pair[2] = {level, zero};
  float cf_pair[2];
  wire::convert(format, pair, v1::CF32, cf_pair, 1);
  const float level_f = cf_pair[0];
  const double tolerance = format == v1::CF32 ? 1e-6 : 1.0;
  std::vector<double> gain(items, 0.0);
  for (unsigned k = 1; k <= ramp; ++k) {
    gain[on + k] = window(k, ramp);
  }
  for (size_t i = on + ramp + 1; i <= off; ++i) {
    gain[i] = 1.0;
  }
  for (unsigned k = 1; k < ramp; ++k) {
    gain[off + k] = window(ramp - k, ramp);
  }
  for (size_t i = 0; i < items; ++i) {
    const float expected[2] = {static_cast<float>(level_f * gain[i]),
                               static_cast<float>(level_f * gain[i])};
    T want[2];
    wire::convert(v1::CF32, expected, format, want, 1);
    if (gain[i] == 0.0) {
      want[0] = want[1] = zero;
    }
    EXPECT_NEAR(static_cast<double>(tone[2 * i]), static_cast<double>(want[0]),
                tolerance)
        << i;
    EXPECT_NEAR(static_cast<double>(tone[2 * i + 1]),
                static_cast<double>(want[1]), tolerance)
        << i;
  }
  for (size_t i = 0; i < items; ++i) {
    EXPECT_EQ(trigger[2 * i] == zero, gain[i] == 0.0 || i < on || i >= off)
        << i;
  }
}

TEST(Squelch, RampScalesEachFormat) {
  expect_ramp<int16_t>(v1::CS16, 0, 30000);
  expect_ramp<int8_t>(v1::CS8, 0, 120);
  expect_ramp<uint8_t>(v1::CU8, 127, 250);
  expect_ramp<float>(v1::CF32, 0.0f, 0.75f);
}

TEST(Squelch, MaxPowerOverChannels) {
  constexpr size_t items = 100;
  std::vector<cf> quiet(items, cf(0.001f, 0.0f)), loud(items, cf(0.0f, 0.0f));
  for (size_t i = 20; i < 60; ++i) {
    loud[i] = cf(0.0f, 0.5f);
  }
  const SquelchConfig config{.threshold_db = -20.0, .alpha = 1.0};

  auto a = quiet, b = loud;
  PowerSquelch squelch(config);
  auto edges = run_split(squelch, v1::CF32,
                         std::vector<std::vector<cf> *>{&a, &b}, items, {33});
  EXPECT_EQ(edges, (std::vector<Edge>{{21, Edge::SOB}, {60, Edge::EOB}}));
  for (size_t i = 0; i < items; ++i) {
    const bool open = i >= 20 && i < 60;
    EXPECT_EQ(a[i], open ? quiet[i] : cf(0)) << i;
    EXPECT_EQ(b[i], open ? loud[i] : cf(0)) << i;
  }

  a = quiet;
  b = loud;
  PowerSquelch on_quiet(config);
  edges = run_split(on_quiet, v1::CF32, std::vector<std::vector<cf> *>{&a, &b},
                    items, {33}, 0);
  EXPECT_TRUE(edges.empty());
  EXPECT_TRUE(std::ranges::all_of(a, [](cf v) { return v == cf(0); }));
  EXPECT_TRUE(std::ranges::all_of(b, [](cf v) { return v == cf(0); }));

  a = quiet;
  b = loud;
  PowerSquelch on_loud(config);
  edges = run_split(on_loud, v1::CF32, std::vector<std::vector<cf> *>{&b, &a},
                    items, {33}, 0);
  EXPECT_EQ(edges, (std::vector<Edge>{{21, Edge::SOB}, {60, Edge::EOB}}));
  EXPECT_EQ(a[30], quiet[30]);
  EXPECT_EQ(a[70], cf(0));
}

TEST(Squelch, HoldBridgesGaps) {
  constexpr size_t items = 60;
  std::vector<cf> in(items, cf(0));
  for (size_t i : {10, 11, 16, 17, 30}) {
    in[i] = cf(1.0f, 0.0f);
  }
  auto data = in;
  PowerSquelch squelch({.threshold_db = -10.0, .alpha = 1.0, .hold = 4});
  const auto edges = run_split(
      squelch, v1::CF32, std::vector<std::vector<cf> *>{&data}, items, {7});
  EXPECT_EQ(
      edges,
      (std::vector<Edge>{
          {11, Edge::SOB}, {22, Edge::EOB}, {31, Edge::SOB}, {35, Edge::EOB}}));
  for (size_t i = 0; i < items; ++i) {
    const bool open = (i >= 10 && i < 22) || (i >= 30 && i < 35);
    EXPECT_EQ(data[i], open ? in[i] : cf(0)) << i;
  }
}

TEST(Squelch, LongCallsMatchSingleItemCalls) {
  constexpr size_t items = 3 * 8192 + 1234;
  std::mt19937 rng(7);
  std::normal_distribution<float> noise(0.0f, 0.01f);
  std::vector<cf> in(items);
  for (size_t i = 0; i < items; ++i) {
    const float amp = (i / 3000) % 2 ? 0.3f : 0.0f;
    in[i] = cf(amp + noise(rng), noise(rng));
  }
  const SquelchConfig config{.threshold_db = -20.0, .alpha = 0.05, .ramp = 6};
  auto whole = in, single = in;
  PowerSquelch a(config), b(config);
  const auto ea = run_split(a, v1::CF32, std::vector<std::vector<cf> *>{&whole},
                            items, {items});
  const auto eb = run_split(
      b, v1::CF32, std::vector<std::vector<cf> *>{&single}, items, {1});
  EXPECT_EQ(ea, eb);
  EXPECT_EQ(ea.size(), 8u);
  EXPECT_EQ(whole, single);
  EXPECT_EQ(a.open(), b.open());
}

TEST(Squelch, ResetAndOpen) {
  std::vector<cf> in(50, cf(0.5f, 0.5f));
  PowerSquelch squelch({.threshold_db = -10.0, .alpha = 0.5, .ramp = 3});
  EXPECT_FALSE(squelch.open());
  EXPECT_EQ(squelch.config().ramp, 3u);
  auto first = in;
  const auto e1 = run_split(squelch, v1::CF32,
                            std::vector<std::vector<cf> *>{&first}, 50, {50});
  EXPECT_TRUE(squelch.open());
  squelch.reset();
  EXPECT_FALSE(squelch.open());
  auto second = in;
  const auto e2 = run_split(squelch, v1::CF32,
                            std::vector<std::vector<cf> *>{&second}, 50, {50});
  EXPECT_EQ(e1, e2);
  EXPECT_EQ(first, second);
  EXPECT_EQ(e1, (std::vector<Edge>{{4, Edge::SOB}}));
  EXPECT_EQ(first[0], cf(0));
  EXPECT_EQ(first[10], in[10]);
}

TEST(Squelch, SetAlphaKeepsState) {
  constexpr size_t items = 40;
  std::vector<cf> burst(items, cf(0));
  for (size_t i = 10; i < 20; ++i) {
    burst[i] = cf(1.0f, 0.0f);
  }
  const SquelchConfig instant{.threshold_db = -10.0, .alpha = 1.0};

  // Silence leaves the filtered power at zero whatever alpha is, so a slow
  // squelch switched to alpha 1 behaves as one made with it.
  std::vector<cf> silence(items, cf(0));
  PowerSquelch slow({.threshold_db = -10.0, .alpha = 1e-4});
  run_split(slow, v1::CF32, std::vector<std::vector<cf> *>{&silence}, items,
            {items});
  slow.set_alpha(1.0);
  EXPECT_EQ(slow.config().alpha, 1.0);
  auto a = burst, b = burst;
  PowerSquelch fresh(instant);
  const auto ea = run_split(slow, v1::CF32, std::vector<std::vector<cf> *>{&a},
                            items, {items});
  const auto eb = run_split(fresh, v1::CF32, std::vector<std::vector<cf> *>{&b},
                            items, {items});
  EXPECT_EQ(ea, eb);
  EXPECT_EQ(ea, (std::vector<Edge>{{11, Edge::SOB}, {20, Edge::EOB}}));
  EXPECT_EQ(a, b);

  // Opened at alpha 1, then slowed: the filtered power decays over many
  // items, so it stays open through silence.
  std::vector<cf> loud(items, cf(1.0f, 0.0f));
  PowerSquelch held(instant);
  run_split(held, v1::CF32, std::vector<std::vector<cf> *>{&loud}, items,
            {items});
  held.set_alpha(0.01);
  std::vector<cf> quiet(items, cf(0.001f, 0.0f));
  const auto eh = run_split(
      held, v1::CF32, std::vector<std::vector<cf> *>{&quiet}, items, {items});
  EXPECT_TRUE(eh.empty());
  EXPECT_TRUE(held.open());
  EXPECT_EQ(quiet.back(), cf(0.001f, 0.0f));
  EXPECT_THROW(held.set_alpha(0.0), std::invalid_argument);
  EXPECT_EQ(held.config().alpha, 0.01);
}

TEST(Squelch, SetHoldAppliesToLaterItems) {
  constexpr size_t items = 30;
  std::vector<cf> in(items, cf(0));
  in[5] = cf(1.0f, 0.0f);
  in[20] = cf(1.0f, 0.0f);
  PowerSquelch squelch({.threshold_db = -10.0, .alpha = 1.0});
  auto data = in;
  std::vector<Edge> edges;
  std::vector<void *> ptrs{data.data()};
  squelch.process(v1::CF32, ptrs, 15, std::nullopt, edges);
  squelch.set_hold(3);
  EXPECT_EQ(squelch.config().hold, 3u);
  std::vector<Edge> later;
  std::vector<void *> rest{data.data() + 15};
  squelch.process(v1::CF32, rest, items - 15, std::nullopt, later);
  EXPECT_EQ(edges, (std::vector<Edge>{{6, Edge::SOB}, {6, Edge::EOB}}));
  EXPECT_EQ(later, (std::vector<Edge>{{6, Edge::SOB}, {9, Edge::EOB}}));
  EXPECT_EQ(data[20], in[20]);
}

TEST(Squelch, CountsOpensAndPassedItems) {
  constexpr size_t items = 100;
  std::vector<cf> in(items, cf(0));
  size_t loud = 0;
  for (size_t i = 0; i < items; ++i) {
    if (i % 25 < 7) {
      in[i] = cf(0.0f, 0.8f);
      ++loud;
    }
  }
  PowerSquelch squelch({.threshold_db = -10.0, .alpha = 1.0});
  auto data = in;
  run_split(squelch, v1::CF32, std::vector<std::vector<cf> *>{&data}, items,
            {13});
  EXPECT_EQ(squelch.opens(), 4u);
  EXPECT_EQ(squelch.passed(), loud);
  squelch.reset();
  EXPECT_EQ(squelch.opens(), 4u);

  // With a ramp, the attack's first item has gain zero and the decay's
  // items pass scaled: a constant second channel shows which pass.
  PowerSquelch ramped({.threshold_db = -10.0, .alpha = 1.0, .ramp = 2});
  data = in;
  std::vector<cf> constant(items, cf(0.5f, 0.5f));
  run_split(ramped, v1::CF32, std::vector<std::vector<cf> *>{&data, &constant},
            items, {items}, 0);
  size_t nonzero = 0;
  for (const auto &v : constant) {
    nonzero += v != cf(0);
  }
  EXPECT_GT(nonzero, loud);
  EXPECT_EQ(ramped.opens(), 4u);
  EXPECT_EQ(ramped.passed(), nonzero);
}

TEST(Squelch, InvalidConfigThrows) {
  const auto bad = [](SquelchConfig c) {
    EXPECT_THROW(PowerSquelch{c}, std::invalid_argument);
  };
  bad({.alpha = 0.0});
  bad({.alpha = -0.1});
  bad({.alpha = 1.5});
  bad({.alpha = std::nan("")});
  bad({.threshold_db = std::numeric_limits<double>::infinity()});
  bad({.threshold_db = std::nan("")});
  bad({.ramp = MAX_RAMP + 1});
  EXPECT_NO_THROW(PowerSquelch({.alpha = 1.0, .ramp = MAX_RAMP}));
}

TEST(Squelch, InvalidProcessThrows) {
  PowerSquelch squelch({.threshold_db = -60.0, .alpha = 1.0});
  std::vector<cf> a(4, cf(1)), b(4, cf(1));
  std::vector<void *> ptrs{a.data(), b.data()};
  std::vector<Edge> edges;
  EXPECT_THROW(
      squelch.process(v1::FORMAT_UNSPECIFIED, ptrs, 4, std::nullopt, edges),
      std::invalid_argument);
  EXPECT_THROW(squelch.process(v1::CF32, {}, 4, std::nullopt, edges),
               std::invalid_argument);
  EXPECT_THROW(squelch.process(v1::CF32, ptrs, 4, 2, edges),
               std::invalid_argument);
  std::vector<void *> null_ptrs{a.data(), nullptr};
  EXPECT_THROW(squelch.process(v1::CF32, null_ptrs, 4, std::nullopt, edges),
               std::invalid_argument);
  EXPECT_FALSE(squelch.open());
  EXPECT_EQ(a[0], cf(1));
  squelch.process(v1::CF32, null_ptrs, 0, std::nullopt, edges);
  squelch.process(v1::CF32, ptrs, 4, 1, edges);
  EXPECT_TRUE(squelch.open());
  EXPECT_EQ(edges, (std::vector<Edge>{{1, Edge::SOB}}));
}

TEST(Squelch, AlphaFromTau) {
  EXPECT_DOUBLE_EQ(alpha_from_tau(1.0, 1.0), 1.0 - std::exp(-1.0));
  EXPECT_NEAR(alpha_from_tau(1e-6, 2.4e6), 1.0 - std::exp(-1.0 / 2.4), 1e-12);
  EXPECT_THROW(alpha_from_tau(0.0, 1.0), std::invalid_argument);
  EXPECT_THROW(alpha_from_tau(1.0, -1.0), std::invalid_argument);
  EXPECT_THROW(alpha_from_tau(std::nan(""), 1.0), std::invalid_argument);
  EXPECT_THROW(alpha_from_tau(1.0, std::numeric_limits<double>::infinity()),
               std::invalid_argument);
}

// Run an extended squelch over a buffer in analyse() calls of the given
// sizes (cycled), gating whatever is ready after each in gate() calls of
// at most gate_max items, then flush and gate the rest. Edges are absolute.
std::vector<Edge> run_ahead(PowerSquelch &squelch, std::vector<cf> &data,
                            const std::vector<size_t> &sizes,
                            size_t gate_max = SIZE_MAX) {
  std::vector<Edge> all;
  size_t analysed = 0, gated = 0;
  const auto drain = [&] {
    while (squelch.ready() > 0) {
      const size_t n = std::min(squelch.ready(), gate_max);
      std::vector<void *> ptrs{data.data() + gated};
      std::vector<Edge> edges;
      squelch.gate(v1::CF32, ptrs, n, edges);
      for (auto e : edges) {
        EXPECT_LT(e.index, n);
        e.index += gated;
        all.push_back(e);
      }
      gated += n;
    }
  };
  for (size_t call = 0; analysed < data.size(); ++call) {
    const size_t n =
        std::min(sizes[call % sizes.size()], data.size() - analysed);
    std::vector<void *> ptrs{data.data() + analysed};
    squelch.analyse(v1::CF32, ptrs, n, std::nullopt);
    analysed += n;
    EXPECT_LE(gated + squelch.ready(), analysed);
    EXPECT_GE(gated + squelch.ready() + squelch.config().pre, analysed);
    drain();
  }
  squelch.flush();
  drain();
  EXPECT_EQ(gated, data.size());
  return all;
}

// Complex Gaussian noise of mean power 10^(db / 10).
std::vector<cf> gaussian(size_t n, double db, unsigned seed) {
  std::mt19937 rng(seed);
  std::normal_distribution<float> d(
      0.0f, static_cast<float>(std::sqrt(std::pow(10.0, db / 10) / 2)));
  std::vector<cf> out(n);
  for (auto &v : out) {
    v = cf(d(rng), d(rng));
  }
  return out;
}

SquelchConfig noise_config(unsigned block = 64, unsigned blocks = 256) {
  return {.threshold_db = 10.0,
          .alpha = 1.0,
          .reference = Reference::NOISE_FLOOR,
          .noise_block = block,
          .noise_blocks = blocks};
}

std::optional<double> floor_after(PowerSquelch &squelch, std::vector<cf> data) {
  std::vector<Edge> edges;
  std::vector<void *> ptrs{data.data()};
  squelch.process(v1::CF32, ptrs, data.size(), std::nullopt, edges);
  return squelch.noise_floor_db();
}

TEST(SquelchNoise, QuantileRatioMatchesTheGammaQuantile) {
  std::mt19937 rng(11);
  for (unsigned n : {4u, 16u, 120u, 1000u}) {
    std::gamma_distribution<double> g(n, 1.0 / n);
    std::vector<double> v(200000);
    for (auto &x : v) {
      x = g(rng);
    }
    const auto k = v.begin() + static_cast<long>(NOISE_QUANTILE * v.size());
    std::nth_element(v.begin(), k, v.end());
    EXPECT_NEAR(noise_quantile_ratio(n), *k, 0.01) << n;
  }
  EXPECT_NEAR(noise_quantile_ratio(1), -std::log(0.75), 0.01);
  EXPECT_LT(noise_quantile_ratio(16), noise_quantile_ratio(120));
  EXPECT_GT(noise_quantile_ratio(0), 0.0);
}

TEST(SquelchNoise, FloorConvergesToTheNoisePower) {
  for (double db : {-60.0, -40.0, -20.0}) {
    for (unsigned block : {16u, 120u}) {
      SCOPED_TRACE(std::to_string(db) + " dB, block " + std::to_string(block));
      PowerSquelch squelch(noise_config(block, 400));
      EXPECT_FALSE(squelch.noise_floor_db());
      const auto floor = floor_after(squelch, gaussian(block * 400 * 3, db, 5));
      ASSERT_TRUE(floor);
      EXPECT_NEAR(*floor, db, 0.3);
    }
  }
}

TEST(SquelchNoise, SparseBurstsDoNotRaiseTheFloor) {
  constexpr unsigned block = 64, blocks = 500;
  auto data = gaussian(block * blocks * 2, -50.0, 6);
  // A strong burst in one block of every five.
  for (size_t b = 0; b < data.size() / block; b += 5) {
    for (size_t i = b * block; i < (b + 1) * block; ++i) {
      data[i] += cf(0.7f, 0.0f);
    }
  }
  PowerSquelch squelch(noise_config(block, blocks));
  const auto floor = floor_after(squelch, data);
  ASSERT_TRUE(floor);
  EXPECT_NEAR(*floor, -50.0, 0.5);
}

TEST(SquelchNoise, FloorFollowsAStepWithinAWindow) {
  constexpr unsigned block = 32, blocks = 256;
  constexpr size_t window = size_t{block} * blocks;
  for (const auto &[from, to] : {std::pair{-50.0, -30.0}, {-30.0, -50.0}}) {
    SCOPED_TRACE(std::to_string(from) + " to " + std::to_string(to));
    PowerSquelch squelch(noise_config(block, blocks));
    ASSERT_TRUE(floor_after(squelch, gaussian(2 * window, from, 7)));
    EXPECT_NEAR(*squelch.noise_floor_db(), from, 0.5);
    const auto after = gaussian(2 * window, to, 8);
    size_t followed = 0;
    for (size_t at = 0; at < after.size() && !followed; at += block) {
      floor_after(squelch, std::vector<cf>(
                               after.begin() + static_cast<long>(at),
                               after.begin() + static_cast<long>(at + block)));
      if (std::abs(*squelch.noise_floor_db() - to) < 1.0) {
        followed = at + block;
      }
    }
    EXPECT_GT(followed, window / 8);
    EXPECT_LE(followed, window);
  }
}

TEST(SquelchNoise, WarmUpPassesEverything) {
  constexpr unsigned block = 16, blocks = 8;
  const auto in = gaussian(block * blocks + 50, -40.0, 9);
  auto data = in;
  PowerSquelch squelch(noise_config(block, blocks));
  EXPECT_TRUE(squelch.warming_up());
  EXPECT_TRUE(squelch.open());
  const auto edges =
      run_split(squelch, v1::CF32, std::vector<std::vector<cf> *>{&data},
                data.size(), {5});
  EXPECT_FALSE(squelch.warming_up());
  ASSERT_TRUE(squelch.noise_floor_db());
  // Open from the first item until the window is full, then closed on
  // noise 10 dB below the threshold.
  EXPECT_EQ(edges,
            (std::vector<Edge>{{0, Edge::SOB}, {block * blocks, Edge::EOB}}));
  for (size_t i = 0; i < data.size(); ++i) {
    EXPECT_EQ(data[i], i < block * blocks ? in[i] : cf(0)) << i;
  }
  EXPECT_EQ(squelch.passed(), block * blocks);
  EXPECT_EQ(squelch.opens(), 1u);
  squelch.reset();
  EXPECT_TRUE(squelch.warming_up());
  EXPECT_FALSE(squelch.noise_floor_db());
}

TEST(SquelchNoise, FloorIsTheQuantileOfTheWindowAtEachEstimate) {
  // Re-estimated every blocks / 64 blocks once the window is full.
  constexpr unsigned block = 64, blocks = 256, every = blocks / 64;
  PowerSquelch squelch(noise_config(block, blocks));
  std::mt19937 rng(7);
  std::uniform_int_distribution<int> level(-60, -20);
  std::vector<cf> data;
  for (unsigned b = 0; b < 4 * blocks; ++b) {
    auto chunk = gaussian(block, level(rng), b);
    if (b % 5 == 0) {
      std::fill(chunk.begin(), chunk.end(), cf(0.0f, 0.0f));
    }
    data.insert(data.end(), chunk.begin(), chunk.end());
  }
  // process() gates data in place.
  const auto input = data;
  const auto want = [&](size_t end_block) {
    std::vector<double> means;
    for (size_t b = end_block - blocks; b < end_block; ++b) {
      double sum = 0.0;
      for (size_t i = b * block; i < (b + 1) * block; ++i) {
        sum += std::norm(input[i]);
      }
      means.push_back(sum / block);
    }
    const auto k = static_cast<size_t>(NOISE_QUANTILE * (blocks - 1));
    std::nth_element(means.begin(), means.begin() + k, means.end());
    return 10.0 *
           std::log10(std::max(means[k] / noise_quantile_ratio(block), 1e-20));
  };
  std::vector<Edge> edges;
  size_t done = 0;
  for (size_t end_block = blocks; end_block <= 4 * blocks; end_block += every) {
    std::vector<void *> ptrs{data.data() + done};
    squelch.process(v1::CF32, ptrs, end_block * block - done, std::nullopt,
                    edges);
    done = end_block * block;
    ASSERT_TRUE(squelch.noise_floor_db()) << end_block;
    EXPECT_NEAR(*squelch.noise_floor_db(), want(end_block), 1e-3) << end_block;
  }
}

TEST(SquelchNoise, SilenceStaysClosed) {
  std::vector<cf> data(16 * 4 * 3, cf(0));
  PowerSquelch squelch(noise_config(16, 4));
  const auto floor = floor_after(squelch, data);
  ASSERT_TRUE(floor);
  EXPECT_LT(*floor, -150.0);
  EXPECT_FALSE(squelch.open());
}

TEST(SquelchNoise, ThresholdIsAboveTheFloor) {
  constexpr unsigned block = 32, blocks = 64;
  auto data = gaussian(block * blocks * 2, -40.0, 10);
  const size_t at = block * blocks + 500;
  // 6 dB above the floor stays closed at a 10 dB threshold; 14 dB opens.
  for (size_t i = at; i < at + 40; ++i) {
    data[i] = cf(static_cast<float>(std::sqrt(std::pow(10.0, -3.4))), 0.0f);
  }
  for (size_t i = at + 300; i < at + 340; ++i) {
    data[i] = cf(static_cast<float>(std::sqrt(std::pow(10.0, -2.6))), 0.0f);
  }
  SquelchConfig c = noise_config(block, blocks);
  c.alpha = 0.5;
  PowerSquelch squelch(c);
  const auto edges =
      run_split(squelch, v1::CF32, std::vector<std::vector<cf> *>{&data},
                data.size(), {1000});
  ASSERT_EQ(edges.size(), 4u);
  EXPECT_EQ(edges[2], (Edge{at + 300, Edge::SOB}));
  EXPECT_EQ(edges[3].kind, Edge::EOB);
  EXPECT_GE(edges[3].index, at + 340);
  EXPECT_LE(edges[3].index, at + 345);
}

TEST(SquelchNoise, NewWindowKeepsTheFloor) {
  PowerSquelch squelch(noise_config(16, 32));
  ASSERT_TRUE(floor_after(squelch, gaussian(16 * 32 * 2, -40.0, 12)));
  const double before = *squelch.noise_floor_db();
  squelch.set_noise_window(8, 128);
  EXPECT_EQ(squelch.config().noise_block, 8u);
  EXPECT_EQ(squelch.config().noise_blocks, 128u);
  // The floor holds until the new history is full, then follows it.
  floor_after(squelch, gaussian(8 * 127, -20.0, 13));
  EXPECT_EQ(*squelch.noise_floor_db(), before);
  floor_after(squelch, gaussian(8 * 128, -20.0, 14));
  EXPECT_NEAR(*squelch.noise_floor_db(), -20.0, 0.7);
  // The same count keeps the history.
  squelch.set_noise_window(16, 128);
  floor_after(squelch, gaussian(16, -60.0, 15));
  EXPECT_NEAR(*squelch.noise_floor_db(), -20.0, 0.7);
  EXPECT_THROW(squelch.set_noise_window(0, 16), std::invalid_argument);
  EXPECT_THROW(squelch.set_noise_window(16, 0), std::invalid_argument);
  EXPECT_THROW(squelch.set_noise_window(16, MAX_NOISE_BLOCKS + 1),
               std::invalid_argument);
  EXPECT_EQ(squelch.config().noise_block, 16u);
  PowerSquelch absolute({.alpha = 1.0});
  absolute.set_noise_window(4, 4);
  EXPECT_EQ(absolute.config().noise_blocks, 4u);
  EXPECT_FALSE(absolute.warming_up());
  EXPECT_FALSE(absolute.noise_floor_db());
}

// Bursts of full scale at the given [start, end) ranges, zero elsewhere.
std::vector<cf> bursts(size_t n, std::vector<std::pair<size_t, size_t>> on) {
  std::vector<cf> out(n, cf(0));
  for (const auto &[a, b] : on) {
    for (size_t i = a; i < b; ++i) {
      out[i] = cf(1.0f, 0.0f);
    }
  }
  return out;
}

std::vector<cf> gated_by(const std::vector<cf> &in,
                         std::vector<std::pair<size_t, size_t>> open) {
  std::vector<cf> out(in.size(), cf(0));
  for (const auto &[a, b] : open) {
    for (size_t i = a; i < b; ++i) {
      out[i] = in[i];
    }
  }
  return out;
}

TEST(SquelchAhead, PreOpensAheadOfTheTriggerAcrossSplits) {
  constexpr size_t items = 400;
  // A marker before each burst shows the items opened ahead pass whole.
  auto in = bursts(items, {{50, 60}, {200, 205}, {3, 6}});
  for (size_t i : {45u, 41u, 195u, 0u}) {
    in[i] = cf(0.0f, 0.01f);
  }
  const SquelchConfig c{.threshold_db = -10.0, .alpha = 1.0, .pre = 8};
  const auto want = gated_by(in, {{0, 6}, {42, 60}, {192, 205}});
  const std::vector<Edge> want_edges{{0, Edge::SOB},   {6, Edge::EOB},
                                     {42, Edge::SOB},  {60, Edge::EOB},
                                     {192, Edge::SOB}, {205, Edge::EOB}};
  for (const auto &sizes :
       {std::vector<size_t>{items}, {1}, {7, 0, 3}, random_sizes(4, 30)}) {
    for (size_t gate_max : {size_t{1}, size_t{5}, SIZE_MAX}) {
      auto data = in;
      PowerSquelch squelch(c);
      EXPECT_EQ(run_ahead(squelch, data, sizes, gate_max), want_edges);
      EXPECT_EQ(data, want);
      EXPECT_EQ(squelch.opens(), 3u);
      EXPECT_EQ(squelch.passed(), 6u + 18u + 13u);
    }
  }
}

TEST(SquelchAhead, FinalItemsStayClosed) {
  auto in = bursts(100, {{40, 45}});
  auto data = in;
  PowerSquelch squelch({.threshold_db = -10.0, .alpha = 1.0, .pre = 10});
  std::vector<void *> first{data.data()};
  squelch.analyse(v1::CF32, first, 35, std::nullopt);
  EXPECT_EQ(squelch.ready(), 25u);
  // Flushed: the items analysed are final, so the burst after them
  // opens only from the first that is not.
  squelch.flush();
  EXPECT_EQ(squelch.ready(), 35u);
  std::vector<void *> rest{data.data() + 35};
  squelch.analyse(v1::CF32, rest, 65, std::nullopt);
  squelch.flush();
  std::vector<Edge> edges;
  squelch.gate(v1::CF32, first, 100, edges);
  EXPECT_EQ(edges, (std::vector<Edge>{{35, Edge::SOB}, {45, Edge::EOB}}));
  EXPECT_EQ(data, gated_by(in, {{35, 45}}));
}

TEST(SquelchAhead, MinOpenAndHold) {
  constexpr size_t items = 200;
  const auto in = gaussian(items, -3.0, 16);
  auto trig = bursts(items, {{20, 21}, {30, 31}, {100, 101}, {104, 105}});
  const auto run = [&](SquelchConfig c) {
    auto t = trig, d = in;
    PowerSquelch squelch(c);
    const auto edges =
        run_split(squelch, v1::CF32, std::vector<std::vector<cf> *>{&t, &d},
                  items, {3, 17}, 0);
    EXPECT_EQ(d, gated_by(in, [&] {
                std::vector<std::pair<size_t, size_t>> open;
                for (size_t i = 0; i < edges.size(); i += 2) {
                  open.emplace_back(edges[i].index, edges[i + 1].index);
                }
                return open;
              }()));
    return edges;
  };
  // Open at least 15 items from the trigger: the second burst falls in
  // the first opening and the last one extends it.
  EXPECT_EQ(run({.threshold_db = -10.0, .alpha = 1.0, .min_open = 15}),
            (std::vector<Edge>{{20, Edge::SOB},
                               {35, Edge::EOB},
                               {100, Edge::SOB},
                               {115, Edge::EOB}}));
  // Hold restarts on each burst; min_open bounds the opening from below.
  EXPECT_EQ(
      run({.threshold_db = -10.0, .alpha = 1.0, .hold = 6, .min_open = 3}),
      (std::vector<Edge>{{20, Edge::SOB},
                         {27, Edge::EOB},
                         {30, Edge::SOB},
                         {37, Edge::EOB},
                         {100, Edge::SOB},
                         {111, Edge::EOB}}));
  // min_open 1 opens as GNU Radio does, with edges where the output opens
  // and closes.
  EXPECT_EQ(run({.threshold_db = -10.0, .alpha = 1.0, .pre = 0, .min_open = 1}),
            (std::vector<Edge>{{20, Edge::SOB},
                               {21, Edge::EOB},
                               {30, Edge::SOB},
                               {31, Edge::EOB},
                               {100, Edge::SOB},
                               {101, Edge::EOB},
                               {104, Edge::SOB},
                               {105, Edge::EOB}}));
  PowerSquelch ramped(
      {.threshold_db = -10.0, .alpha = 1.0, .ramp = 2, .min_open = 10});
  auto t = trig;
  const auto edges = run_split(ramped, v1::CF32,
                               std::vector<std::vector<cf> *>{&t}, items, {9});
  // The first item opening has gain zero; min_open reaches item 30, whose
  // burst keeps it open, so the decay starts at 31.
  ASSERT_GE(edges.size(), 2u);
  EXPECT_EQ(edges[0], (Edge{21, Edge::SOB}));
  EXPECT_EQ(edges[1], (Edge{33, Edge::EOB}));
}

TEST(SquelchAhead, SettersAndErrors) {
  EXPECT_FALSE(extended({}));
  EXPECT_TRUE(extended({.pre = 1}));
  EXPECT_TRUE(extended({.min_open = 1}));
  EXPECT_TRUE(extended({.reference = Reference::NOISE_FLOOR}));
  EXPECT_THROW(PowerSquelch({.alpha = 1.0, .ramp = 2, .pre = 1}),
               std::invalid_argument);
  EXPECT_THROW(PowerSquelch({.alpha = 1.0,
                             .reference = Reference::NOISE_FLOOR,
                             .noise_block = 0}),
               std::invalid_argument);
  EXPECT_THROW(PowerSquelch({.alpha = 1.0,
                             .reference = Reference::NOISE_FLOOR,
                             .noise_blocks = MAX_NOISE_BLOCKS + 1}),
               std::invalid_argument);
  PowerSquelch ramped({.alpha = 1.0, .ramp = 2});
  EXPECT_THROW(ramped.set_pre(1), std::invalid_argument);
  ramped.set_pre(0);

  std::vector<cf> data(20, cf(1.0f, 0.0f));
  std::vector<void *> ptrs{data.data()};
  std::vector<Edge> edges;
  PowerSquelch squelch({.threshold_db = -10.0, .alpha = 1.0, .pre = 4});
  EXPECT_THROW(squelch.process(v1::CF32, ptrs, 20, std::nullopt, edges),
               std::logic_error);
  squelch.analyse(v1::CF32, ptrs, 10, std::nullopt);
  EXPECT_EQ(squelch.ready(), 6u);
  EXPECT_THROW(squelch.gate(v1::CF32, ptrs, 7, edges), std::invalid_argument);
  EXPECT_THROW(squelch.gate(v1::FORMAT_UNSPECIFIED, ptrs, 1, edges),
               std::invalid_argument);
  // A shorter pre makes more final at once; a longer one cannot undo it.
  squelch.set_pre(1);
  EXPECT_EQ(squelch.ready(), 9u);
  squelch.set_pre(8);
  EXPECT_EQ(squelch.ready(), 9u);
  squelch.set_min_open(3);
  EXPECT_EQ(squelch.config().min_open, 3u);
  squelch.gate(v1::CF32, ptrs, 9, edges);
  EXPECT_EQ(edges, (std::vector<Edge>{{0, Edge::SOB}}));
  squelch.reset();
  EXPECT_EQ(squelch.ready(), 0u);
}

} // namespace
} // namespace sdrstream::dsp
