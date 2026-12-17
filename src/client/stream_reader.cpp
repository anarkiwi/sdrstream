#include "sdrstream/stream_reader.hpp"

#include <zmq.hpp>

#include <algorithm>
#include <deque>
#include <limits>
#include <stdexcept>

namespace sdrstream {

namespace {

using Clock = std::chrono::steady_clock;

// The received items of one message not yet read.
struct Chunk {
  zmq::message_t msg;
  size_t begin = 0; // byte offset of the items in msg
  size_t nitems = 0;
  uint64_t offset = 0; // of the first item
  size_t used = 0;

  uint64_t start() const { return offset + used; }
  size_t left() const { return nitems - used; }
  const uint8_t *data(size_t item_size) const {
    return static_cast<const uint8_t *>(msg.data()) + begin + used * item_size;
  }
};

struct Source {
  zmq::socket_t sock;
  std::deque<Chunk> q;
  uint64_t counter = 0; // offsets for messages without a header
};

bool is(const wire::Tag &tag, std::string_view key) { return tag.key == key; }

} // namespace

struct StreamReader::Impl {
  StreamReaderConfig cfg;
  zmq::context_t ctx;
  std::vector<Source> sources;
  size_t wire_ss = 0;
  size_t out_ss = 0;
  size_t item_size = 0; // bytes per item on each socket
  // Tags from the first socket not yet read, in offset order.
  std::deque<wire::Tag> tags;
  std::optional<uint64_t> pos; // offset of the next sample to read
  uint64_t dropped = 0;
  uint64_t wire_bytes = 0;
  uint64_t message_bytes = 0;
  std::vector<uint8_t> scratch;
  wire::Codec codec;

  explicit Impl(StreamReaderConfig c)
      : cfg(std::move(c)), codec(cfg.compression) {
    if (cfg.channels == 0) {
      throw std::invalid_argument("a stream needs at least one channel");
    }
    if (cfg.socket != v1::ZmqTransport::SUB &&
        cfg.socket != v1::ZmqTransport::PULL) {
      throw std::invalid_argument("a stream reader socket is SUB or PULL");
    }
    wire_ss = wire::sample_size(cfg.wire_format);
    if (wire_ss == 0) {
      throw std::invalid_argument("unsupported wire format");
    }
    if (cfg.output_format == v1::FORMAT_UNSPECIFIED) {
      cfg.output_format = cfg.wire_format;
    }
    out_ss = wire::sample_size(cfg.output_format);
    if (out_ss == 0) {
      throw std::invalid_argument("unsupported output format");
    }
    bool interleaved = cfg.layout == v1::INTERLEAVED;
    size_t want = interleaved ? 1 : cfg.channels;
    if (cfg.endpoints.size() != want) {
      throw std::invalid_argument("a stream needs " + std::to_string(want) +
                                  " endpoint(s), got " +
                                  std::to_string(cfg.endpoints.size()));
    }
    item_size = interleaved ? wire_ss * cfg.channels : wire_ss;
    int type = cfg.socket == v1::ZmqTransport::SUB ? ZMQ_SUB : ZMQ_PULL;
    for (const auto &ep : cfg.endpoints) {
      Source s{zmq::socket_t(ctx, type), {}, 0};
      s.sock.set(zmq::sockopt::linger, 0);
      if (cfg.rcvhwm >= 0) {
        s.sock.set(zmq::sockopt::rcvhwm, cfg.rcvhwm);
      }
      if (type == ZMQ_SUB) {
        s.sock.set(zmq::sockopt::subscribe, "");
      }
      try {
        if (cfg.connect) {
          s.sock.connect(ep);
        } else {
          s.sock.bind(ep);
        }
      } catch (const zmq::error_t &e) {
        throw std::runtime_error(ep + ": " + e.what());
      }
      sources.push_back(std::move(s));
    }
  }

  // Effective offset of a tag: tags behind the read position apply at it.
  uint64_t eff(const wire::Tag &tag) const {
    return pos ? std::max(tag.offset, *pos) : tag.offset;
  }

  void add_tags(std::vector<wire::Tag> &&in) {
    for (auto &tag : in) {
      auto at = std::upper_bound(
          tags.begin(), tags.end(), tag.offset,
          [](uint64_t off, const wire::Tag &t) { return off < t.offset; });
      tags.insert(at, std::move(tag));
    }
  }

  // Receive one message from a source, if one is waiting.
  void receive(size_t i) {
    Source &s = sources[i];
    zmq::message_t msg;
    if (!s.sock.recv(msg, zmq::recv_flags::dontwait)) {
      return;
    }
    wire_bytes += msg.size();
    if (codec.enabled()) {
      std::string_view frame(static_cast<const char *>(msg.data()), msg.size());
      zmq::message_t plain(wire::Codec::content_size(frame));
      codec.decompress(frame, plain.data(), plain.size());
      msg = std::move(plain);
    }
    message_bytes += msg.size();
    std::string_view bytes(static_cast<const char *>(msg.data()), msg.size());
    wire::Message m = wire::decode_message(bytes, cfg.tags);
    if (m.items.size() % item_size != 0) {
      throw std::invalid_argument(
          "message of " + std::to_string(m.items.size()) +
          " bytes is not whole items of " + std::to_string(item_size));
    }
    size_t n = m.items.size() / item_size;
    if (!cfg.tags) {
      m.offset = s.counter;
      s.counter += n;
    }
    if (i == 0) {
      add_tags(std::move(m.tags));
    }
    if (n == 0) {
      return;
    }
    Chunk c;
    c.begin = msg.size() - m.items.size();
    c.nitems = n;
    c.offset = m.offset;
    c.msg = std::move(msg);
    s.q.push_back(std::move(c));
  }

  // The read position; before any sample has been read, the first sample
  // received, or past every tag if none has been.
  uint64_t read_pos() const {
    if (pos) {
      return *pos;
    }
    uint64_t p = std::numeric_limits<uint64_t>::max();
    for (const auto &s : sources) {
      if (!s.q.empty()) {
        p = std::min(p, s.q.front().start());
      }
    }
    return p;
  }
  bool at_pos(const wire::Tag &tag) const { return tag.offset <= read_pos(); }

  // A tag at the read position the reader must act on before reading.
  bool event_pending(std::optional<uint64_t> stop_marker) const {
    for (const auto &tag : tags) {
      if (!at_pos(tag)) {
        break;
      }
      if (is(tag, wire::RX_ERROR)) {
        return true;
      }
      if (stop_marker && is(tag, wire::MARKER) && tag.value.has_u() &&
          tag.value.u() == *stop_marker) {
        return true;
      }
    }
    return false;
  }

  // Discard samples present on only some sources so every source's next
  // sample is at the same offset. False if a source ran out.
  bool align() {
    uint64_t m = pos.value_or(0);
    for (const auto &s : sources) {
      m = std::max(m, s.q.front().start());
    }
    for (auto &s : sources) {
      while (!s.q.empty() && s.q.front().start() < m) {
        Chunk &c = s.q.front();
        size_t k =
            static_cast<size_t>(std::min<uint64_t>(c.left(), m - c.start()));
        c.used += k;
        dropped += k;
        if (c.left() == 0) {
          s.q.pop_front();
        }
      }
      if (s.q.empty()) {
        return false;
      }
    }
    pos = m;
    // Times and burst ends of samples never read no longer apply.
    std::erase_if(tags, [&](const wire::Tag &t) {
      return t.offset < m && (is(t, wire::RX_TIME) || is(t, wire::RX_EOB));
    });
    return true;
  }

  // Wait until every source has a sample at the read position or an event
  // is pending. False at the deadline.
  bool ready(Clock::time_point deadline, std::optional<uint64_t> stop_marker) {
    for (;;) {
      if (event_pending(stop_marker)) {
        return true;
      }
      std::vector<zmq::pollitem_t> items;
      std::vector<size_t> which;
      for (size_t i = 0; i < sources.size(); ++i) {
        if (sources[i].q.empty()) {
          items.push_back({sources[i].sock.handle(), 0, ZMQ_POLLIN, 0});
          which.push_back(i);
        }
      }
      if (items.empty()) {
        if (align()) {
          return true;
        }
        continue;
      }
      auto left = std::chrono::duration_cast<std::chrono::milliseconds>(
          deadline - Clock::now());
      zmq::poll(items, std::max(left, std::chrono::milliseconds(0)));
      bool any = false;
      for (size_t k = 0; k < items.size(); ++k) {
        if (items[k].revents & ZMQ_POLLIN) {
          receive(which[k]);
          any = true;
        }
      }
      if (!any && Clock::now() >= deadline) {
        return false;
      }
    }
  }

  void copy(std::span<void *const> outs, size_t at, size_t k) {
    if (cfg.layout != v1::INTERLEAVED) {
      for (size_t c = 0; c < sources.size(); ++c) {
        wire::convert(cfg.wire_format, sources[c].q.front().data(item_size),
                      cfg.output_format,
                      static_cast<uint8_t *>(outs[c]) + at * out_ss, k);
      }
      return;
    }
    const uint8_t *in = sources[0].q.front().data(item_size);
    std::vector<void *> dst(cfg.channels);
    if (cfg.output_format == cfg.wire_format) {
      for (size_t c = 0; c < cfg.channels; ++c) {
        dst[c] = static_cast<uint8_t *>(outs[c]) + at * out_ss;
      }
      wire::deinterleave(in, wire_ss, dst, k);
      return;
    }
    scratch.resize(cfg.channels * k * wire_ss);
    for (size_t c = 0; c < cfg.channels; ++c) {
      dst[c] = scratch.data() + c * k * wire_ss;
    }
    wire::deinterleave(in, wire_ss, dst, k);
    for (size_t c = 0; c < cfg.channels; ++c) {
      wire::convert(cfg.wire_format, dst[c], cfg.output_format,
                    static_cast<uint8_t *>(outs[c]) + at * out_ss, k);
    }
  }

  void advance(size_t k) {
    for (auto &s : sources) {
      s.q.front().used += k;
      if (s.q.front().left() == 0) {
        s.q.pop_front();
      }
    }
    *pos += k;
  }

  static void set_error(ReadResult &r, const wire::Tag &tag) {
    r.error = "other";
    if (tag.value.has_dict()) {
      const auto &items = tag.value.dict().items();
      auto kind = items.find("kind");
      if (kind != items.end() && kind->second.has_s()) {
        r.error = kind->second.s();
      }
      auto time = items.find("time");
      if (time != items.end()) {
        try {
          r.error_time_ns = wire::time_ns(time->second);
        } catch (const std::invalid_argument &) {
          r.error_time_ns.reset();
        }
      }
    }
    r.tags.push_back(tag);
  }

  // As recv; with stop_marker, also stop before the sample carrying that
  // marker, setting found once it is at the read position.
  ReadResult read(std::span<void *const> outs, size_t max,
                  std::chrono::milliseconds timeout,
                  std::optional<uint64_t> stop_marker, bool *found) {
    if (outs.size() != cfg.channels) {
      throw std::invalid_argument("one output buffer per channel needed");
    }
    ReadResult r;
    const auto deadline = Clock::now() + timeout;
    while (r.n < max) {
      if (!ready(r.n == 0 ? deadline : Clock::now(), stop_marker)) {
        break;
      }
      if (r.n == 0) {
        r.offset = pos.value_or(0);
      }
      // Events at the read position.
      bool stop = false;
      for (auto it = tags.begin(); it != tags.end() && at_pos(*it);) {
        if (is(*it, wire::RX_ERROR)) {
          if (r.n == 0) {
            r.offset = pos.value_or(it->offset);
            set_error(r, *it);
            tags.erase(it);
          }
          stop = true;
          break;
        }
        if (stop_marker && is(*it, wire::MARKER) && it->value.has_u() &&
            it->value.u() == *stop_marker) {
          if (r.n == 0) {
            *found = true;
            tags.erase(it);
          }
          stop = true;
          break;
        }
        if (r.n > 0 && is(*it, wire::RX_TIME)) {
          stop = true;
          break;
        }
        ++it;
      }
      if (stop) {
        break;
      }
      size_t k = max - r.n;
      for (const auto &s : sources) {
        k = std::min(k, s.q.front().left());
      }
      // Tags within the samples about to be read may end the read early.
      bool eob = false;
      for (const auto &tag : tags) {
        uint64_t t = eff(tag);
        uint64_t rel = t - *pos;
        if (rel >= k) {
          break;
        }
        bool starts = is(tag, wire::RX_TIME) || is(tag, wire::RX_ERROR) ||
                      (stop_marker && is(tag, wire::MARKER) &&
                       tag.value.has_u() && tag.value.u() == *stop_marker);
        if (starts && rel > 0) {
          k = static_cast<size_t>(rel);
          break;
        }
        if (is(tag, wire::RX_EOB) && !(tag.value.has_b() && !tag.value.b())) {
          k = static_cast<size_t>(rel) + 1;
          eob = true;
          break;
        }
      }
      while (!tags.empty() && eff(tags.front()) < *pos + k) {
        wire::Tag tag = std::move(tags.front());
        tags.pop_front();
        bool first = tag.offset == r.offset;
        tag.offset = std::max(tag.offset, *pos);
        if (is(tag, wire::RX_TIME) && first) {
          try {
            r.time_ns = wire::time_ns(tag.value);
            r.timed = true;
          } catch (const std::invalid_argument &) {
            r.timed = false;
          }
        } else if (is(tag, wire::MARKER) && tag.value.has_u()) {
          r.markers.push_back(tag.value.u());
        }
        r.tags.push_back(std::move(tag));
      }
      copy(outs, r.n, k);
      advance(k);
      r.n += k;
      if (eob) {
        r.eob = true;
        break;
      }
    }
    if (r.n == 0 && r.error.empty() && !(found && *found)) {
      r.error = "timeout";
      r.offset = pos.value_or(0);
    }
    return r;
  }
};

StreamReader::StreamReader(StreamReaderConfig config)
    : impl_(std::make_unique<Impl>(std::move(config))) {}

StreamReader::~StreamReader() = default;

ReadResult StreamReader::recv(std::span<void *const> outs, size_t max,
                              std::chrono::milliseconds timeout) {
  return impl_->read(outs, max, timeout, std::nullopt, nullptr);
}

bool StreamReader::drain_to_marker(uint64_t id,
                                   std::chrono::milliseconds timeout) {
  constexpr size_t BLOCK = 8192;
  const auto deadline = Clock::now() + timeout;
  std::vector<std::vector<uint8_t>> bufs(
      impl_->cfg.channels, std::vector<uint8_t>(BLOCK * impl_->out_ss));
  std::vector<void *> outs;
  for (auto &b : bufs) {
    outs.push_back(b.data());
  }
  for (;;) {
    auto left = std::chrono::duration_cast<std::chrono::milliseconds>(
        deadline - Clock::now());
    bool found = false;
    ReadResult r = impl_->read(
        outs, BLOCK, std::max(left, std::chrono::milliseconds(0)), id, &found);
    if (found) {
      return true;
    }
    if (r.error == "timeout" && Clock::now() >= deadline) {
      return false;
    }
  }
}

std::vector<std::string> StreamReader::endpoints() const {
  std::vector<std::string> out;
  for (const auto &s : impl_->sources) {
    out.push_back(s.sock.get(zmq::sockopt::last_endpoint));
  }
  return out;
}

size_t StreamReader::channels() const { return impl_->cfg.channels; }

size_t StreamReader::output_sample_size() const { return impl_->out_ss; }

uint64_t StreamReader::dropped() const { return impl_->dropped; }

uint64_t StreamReader::wire_bytes() const { return impl_->wire_bytes; }

uint64_t StreamReader::message_bytes() const { return impl_->message_bytes; }

} // namespace sdrstream
