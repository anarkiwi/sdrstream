#include "sdrstream/stream_writer.hpp"

#include <zmq.hpp>

#include <algorithm>

namespace sdrstream {

namespace {

using Clock = std::chrono::steady_clock;

constexpr int kLingerMs = 1000;

// Wait until sock takes a message without blocking, or the deadline.
bool writable(zmq::socket_t &sock, Clock::time_point deadline) {
  for (;;) {
    zmq::pollitem_t item{sock.handle(), 0, ZMQ_POLLOUT, 0};
    const auto left = std::chrono::duration_cast<std::chrono::milliseconds>(
        deadline - Clock::now());
    zmq::poll(&item, 1, std::max(left, std::chrono::milliseconds(0)));
    if (item.revents & ZMQ_POLLOUT) {
      return true;
    }
    if (Clock::now() >= deadline) {
      return false;
    }
  }
}

bool send_by(zmq::socket_t &sock, const std::string &msg,
             Clock::time_point deadline) {
  for (;;) {
    if (!writable(sock, deadline)) {
      return false;
    }
    if (sock.send(zmq::buffer(msg), zmq::send_flags::dontwait)) {
      return true;
    }
  }
}

} // namespace

struct StreamWriter::Impl {
  StreamWriterConfig cfg;
  zmq::context_t ctx;
  std::vector<zmq::socket_t> socks;
  size_t wire_ss = 0;
  size_t in_ss = 0;
  bool interleaved = false;
  uint64_t offset = 0;
  std::vector<std::string> scratch;

  explicit Impl(StreamWriterConfig c) : cfg(std::move(c)) {
    if (cfg.channels == 0) {
      throw std::invalid_argument("a stream needs at least one channel");
    }
    if (cfg.socket != v1::ZmqTransport::PUSH &&
        cfg.socket != v1::ZmqTransport::PUB) {
      throw std::invalid_argument("a stream writer socket is PUSH or PUB");
    }
    wire_ss = wire::sample_size(cfg.wire_format);
    if (wire_ss == 0) {
      throw std::invalid_argument("unsupported wire format");
    }
    if (cfg.input_format == v1::FORMAT_UNSPECIFIED) {
      cfg.input_format = cfg.wire_format;
    }
    in_ss = wire::sample_size(cfg.input_format);
    if (in_ss == 0) {
      throw std::invalid_argument("unsupported input format");
    }
    if (cfg.items_per_message == 0) {
      throw std::invalid_argument("items_per_message must be positive");
    }
    interleaved = cfg.layout == v1::INTERLEAVED;
    const size_t want = interleaved ? 1 : cfg.channels;
    if (cfg.endpoints.size() != want) {
      throw std::invalid_argument("a stream needs " + std::to_string(want) +
                                  " endpoint(s), got " +
                                  std::to_string(cfg.endpoints.size()));
    }
    const int type = cfg.socket == v1::ZmqTransport::PUB ? ZMQ_PUB : ZMQ_PUSH;
    for (const auto &ep : cfg.endpoints) {
      zmq::socket_t s(ctx, type);
      s.set(zmq::sockopt::linger, kLingerMs);
      if (cfg.sndhwm >= 0) {
        s.set(zmq::sockopt::sndhwm, cfg.sndhwm);
      }
      try {
        if (cfg.connect) {
          s.connect(ep);
        } else {
          s.bind(ep);
        }
      } catch (const zmq::error_t &e) {
        throw std::runtime_error(ep + ": " + e.what());
      }
      socks.push_back(std::move(s));
    }
    scratch.resize(cfg.channels);
  }

  // The wire bytes of each endpoint for k samples from at.
  std::vector<std::string> items(std::span<const void *const> in, size_t at,
                                 size_t k) {
    for (size_t c = 0; c < cfg.channels; ++c) {
      scratch[c].resize(k * wire_ss);
      if (k > 0) {
        wire::convert(cfg.input_format,
                      static_cast<const uint8_t *>(in[c]) + at * in_ss,
                      cfg.wire_format, scratch[c].data(), k);
      }
    }
    if (!interleaved) {
      return scratch;
    }
    std::vector<const void *> ptrs;
    for (const auto &s : scratch) {
      ptrs.push_back(s.data());
    }
    std::string out(k * wire_ss * cfg.channels, '\0');
    if (k > 0) {
      wire::interleave(ptrs, wire_ss, out.data(), k);
    }
    return {std::move(out)};
  }

  size_t send(std::span<const void *const> in, size_t n, const BurstMeta &meta,
              std::chrono::milliseconds timeout) {
    if (in.size() != cfg.channels) {
      throw std::invalid_argument("one input buffer per channel needed");
    }
    // Tags at offsets relative to the first sample.
    std::vector<wire::Tag> tags;
    v1::Value yes;
    yes.set_b(true);
    if (meta.time_ns) {
      tags.push_back(
          {0, std::string(wire::TX_TIME), wire::time_value(*meta.time_ns)});
    }
    if (meta.sob) {
      tags.push_back({0, std::string(wire::TX_SOB), yes});
    }
    tags.insert(tags.end(), meta.tags.begin(), meta.tags.end());
    if (meta.eob) {
      tags.push_back({n > 0 ? n - 1 : 0, std::string(wire::TX_EOB), yes});
    }
    std::stable_sort(tags.begin(), tags.end(),
                     [](const wire::Tag &a, const wire::Tag &b) {
                       return a.offset < b.offset;
                     });
    const auto deadline = Clock::now() + timeout;
    size_t sent = 0;
    bool first = true;
    while (sent < n || (n == 0 && first)) {
      first = false;
      const size_t k = std::min(n - sent, cfg.items_per_message);
      std::vector<wire::Tag> piece;
      for (const auto &t : tags) {
        if (n == 0 || (t.offset >= sent && t.offset < sent + k)) {
          piece.push_back({offset + (t.offset - sent), t.key, t.value});
        }
      }
      const auto bytes = items(in, sent, k);
      for (size_t e = 0; e < socks.size(); ++e) {
        const auto msg =
            wire::encode_message(offset, piece, bytes[e], cfg.tags);
        if (send_by(socks[e], msg, e == 0 ? deadline : deadline + timeout)) {
          continue;
        }
        if (e == 0) {
          return sent;
        }
        throw StreamBroken("endpoint " + cfg.endpoints[e] +
                           " fell behind the others");
      }
      offset += k;
      sent += k;
    }
    return sent;
  }
};

StreamWriter::StreamWriter(StreamWriterConfig config)
    : impl_(std::make_unique<Impl>(std::move(config))) {}

StreamWriter::~StreamWriter() = default;

size_t StreamWriter::send(std::span<const void *const> channels, size_t n,
                          const BurstMeta &meta,
                          std::chrono::milliseconds timeout) {
  return impl_->send(channels, n, meta, timeout);
}

std::vector<std::string> StreamWriter::endpoints() const {
  std::vector<std::string> out;
  for (const auto &s : impl_->socks) {
    out.push_back(s.get(zmq::sockopt::last_endpoint));
  }
  return out;
}

uint64_t StreamWriter::offset() const { return impl_->offset; }

} // namespace sdrstream
