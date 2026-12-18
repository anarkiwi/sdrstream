// CPU cost of a receive stream's sender: an RxStream fed pre-generated
// chunks of the simulated ADS-B signal as fast as it sends them, with the
// squelch and compression options given, and a socket that discards what
// it receives. Reports the process CPU outside the feeding and draining
// threads (the stream's sender and ZeroMQ's I/O thread) per item and as a
// fraction of one core at the chunk rate given.

#include "sdrstreamd/rx_stream.hpp"

#include "sim_adsb.hpp"
#include "sim_signal.hpp"

#include <CLI/CLI.hpp>
#include <sys/resource.h>
#include <zmq.hpp>

#include <atomic>
#include <chrono>
#include <cstdio>
#include <memory>
#include <string>
#include <thread>
#include <vector>

namespace v1 = sdrstream::v1;
namespace sim = sdrstream::sim;

namespace {

double cpu_seconds(int who) {
  rusage u{};
  getrusage(who, &u);
  return static_cast<double>(u.ru_utime.tv_sec + u.ru_stime.tv_sec) +
         static_cast<double>(u.ru_utime.tv_usec + u.ru_stime.tv_usec) * 1e-6;
}

v1::SampleFormat parse_format(const std::string &name) {
  v1::SampleFormat f{};
  if (!v1::SampleFormat_Parse(name, &f) || f == v1::FORMAT_UNSPECIFIED) {
    throw CLI::ValidationError("format", "CF32, CS16, CS8 or CU8: " + name);
  }
  return f;
}

// seconds of the ADS-B signal at rate in host format CS8, CS16 or CF32,
// split into chunks of n items.
std::vector<sdrstreamd::RxChunkPtr>
signal_chunks(v1::SampleFormat host, double rate, double seconds, size_t n) {
  const sim::Format format = host == v1::CS8    ? sim::Format::CS8
                             : host == v1::CS16 ? sim::Format::CS16
                                                : sim::Format::CF32;
  const sim::AdsbSignal adsb;
  const auto count = static_cast<size_t>(seconds * rate / n);
  std::vector<sdrstreamd::RxChunkPtr> chunks;
  for (size_t k = 0; k < count; ++k) {
    auto c = std::make_shared<sdrstreamd::RxChunk>();
    c->offset = k * n;
    c->n = n;
    c->format = host;
    c->channels = {0};
    c->rate[0] = rate;
    c->data.emplace_back(n * sim::formatBytes(format), '\0');
    for (size_t i = 0; i < n; ++i) {
      storeSample(format, c->data[0].data(), i,
                  adsb.sample(0, static_cast<int64_t>(k * n + i), rate));
    }
    chunks.push_back(std::move(c));
  }
  return chunks;
}

} // namespace

int main(int argc, char **argv) {
  CLI::App app{"Receive stream sender CPU benchmark"};
  std::string host_name = "CS8";
  std::string wire_name = "CU8";
  double rate = 2.4e6;
  double seconds = 20.0;
  double signal_seconds = 2.0;
  size_t chunk = 131072;
  size_t per_message = 0;
  int level = 0;
  bool zstd = false;
  bool auto_squelch = false;
  app.add_option("--host-format", host_name, "CS8, CS16 or CF32");
  app.add_option("--wire-format", wire_name, "CF32, CS16, CS8 or CU8");
  app.add_option("--rate", rate, "items per second");
  app.add_option("--seconds", seconds, "seconds of items sent");
  app.add_option("--signal-seconds", signal_seconds,
                 "seconds of signal generated and repeated");
  app.add_option("--chunk", chunk, "items per chunk");
  app.add_option("--items-per-message", per_message);
  app.add_flag("--zstd", zstd, "zstd compression");
  app.add_option("--zstd-level", level, "zstd level (0: default)");
  app.add_flag("--squelch-auto", auto_squelch,
               "the adsb squelch preset of sdrstreamctl --squelch-auto");
  CLI11_PARSE(app, argc, argv);
  const auto host = parse_format(host_name);

  v1::StreamCreate cfg;
  cfg.set_stream_id("bench");
  cfg.set_wire_format(parse_format(wire_name));
  auto &z = *cfg.mutable_zmq();
  z.set_socket(v1::ZmqTransport::PUSH);
  z.set_tags(true);
  z.add_endpoints("ipc://@sdrstream-rx-bench-" + std::to_string(getpid()));
  z.set_items_per_message(static_cast<uint32_t>(per_message));
  if (zstd) {
    z.mutable_compression()->set_codec(v1::Compression::ZSTD);
    z.mutable_compression()->set_level(level);
  }
  if (auto_squelch) {
    auto &sq = *z.mutable_squelch();
    sq.set_reference(v1::Squelch::NOISE_FLOOR);
    sq.set_threshold_db(7);
    sq.set_tau(1e-6);
    sq.set_pre(10e-6);
    sq.set_hold(8e-6);
    sq.set_min_open(125e-6);
    sq.set_tags(true);
  }

  std::fprintf(stderr, "generating %.1f s of signal\n", signal_seconds);
  const auto chunks = signal_chunks(host, rate, signal_seconds, chunk);
  if (chunks.empty()) {
    std::fprintf(stderr, "no chunks: signal shorter than a chunk\n");
    return 1;
  }
  sdrstreamd::RxStream stream(cfg, {0}, host, 0, std::nullopt, rate);

  std::atomic<bool> done{false};
  std::atomic<double> drain_cpu{0};
  zmq::context_t ctx;
  std::thread drain([&] {
    zmq::socket_t s(ctx, ZMQ_PULL);
    s.set(zmq::sockopt::rcvtimeo, 50);
    s.connect(stream.endpoints()[0]);
    zmq::message_t m;
    while (!done) {
      (void)s.recv(m);
    }
    drain_cpu = cpu_seconds(RUSAGE_THREAD);
  });

  const auto total = static_cast<size_t>(seconds * rate / chunk);
  // Chunks offered ahead of those sent, short of the stream's queue depth.
  const uint64_t ahead = (sdrstreamd::RxStream::kQueueDepth / 2) * chunk;
  stream.start();
  const double cpu0 = cpu_seconds(RUSAGE_SELF);
  const double main0 = cpu_seconds(RUSAGE_THREAD);
  const auto wall0 = std::chrono::steady_clock::now();
  uint64_t offered = 0;
  size_t last_pct = 101;
  for (size_t k = 0; k < total; ++k) {
    auto c = std::make_shared<sdrstreamd::RxChunk>(*chunks[k % chunks.size()]);
    c->offset = k * chunk;
    stream.offer(c);
    offered += chunk;
    while (offered - stream.stats().items() > ahead) {
      std::this_thread::sleep_for(std::chrono::microseconds(100));
    }
    const size_t pct = 100 * (k + 1) / total;
    if (pct % 10 == 0 && pct != last_pct) {
      last_pct = pct;
      const double el = std::chrono::duration<double>(
                            std::chrono::steady_clock::now() - wall0)
                            .count();
      std::fprintf(stderr, "\r%3zu%% %zu/%zu chunks, %.1f Mitems/s", pct, k + 1,
                   total, static_cast<double>(offered) / el / 1e6);
    }
  }
  while (stream.stats().items() + chunk < offered) {
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  const double main_cpu = cpu_seconds(RUSAGE_THREAD) - main0;
  const auto stats = stream.stats();
  done = true;
  drain.join();
  const double cpu = cpu_seconds(RUSAGE_SELF) - cpu0 - main_cpu - drain_cpu;
  const auto items = static_cast<double>(stats.items());
  std::fprintf(stderr, "\n");
  std::printf("items %.0f  wire/bytes %.4f  squelch open %.4f\n", items,
              static_cast<double>(stats.wire_bytes()) /
                  static_cast<double>(stats.bytes()),
              static_cast<double>(stats.squelch_open_items()) / items);
  std::printf("sender CPU %.2f ns/item, %.2f%% of a core at %.2f Msps\n",
              cpu / items * 1e9, 100 * cpu / items * rate, rate / 1e6);
  return 0;
}
