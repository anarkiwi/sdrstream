#include "sdrstream/wire/wire.hpp"

#include <zstd.h>

#include <algorithm>
#include <stdexcept>
#include <string>

namespace sdrstream::wire {

namespace {

struct CCtxFree {
  void operator()(ZSTD_CCtx *c) const { ZSTD_freeCCtx(c); }
};
struct DCtxFree {
  void operator()(ZSTD_DCtx *d) const { ZSTD_freeDCtx(d); }
};

void check(size_t rc, const char *what) {
  if (ZSTD_isError(rc)) {
    throw std::invalid_argument(std::string(what) + ": " +
                                ZSTD_getErrorName(rc));
  }
}

} // namespace

v1::Compression resolve_compression(const v1::Compression &compression) {
  v1::Compression out;
  switch (compression.codec()) {
  case v1::Compression::CODEC_UNSPECIFIED:
  case v1::Compression::NONE:
    if (compression.level() != 0) {
      throw std::invalid_argument("compression level needs a codec");
    }
    out.set_codec(v1::Compression::NONE);
    return out;
  case v1::Compression::ZSTD: {
    int level =
        compression.level() == 0 ? ZSTD_DEFAULT_LEVEL : compression.level();
    if (level < ZSTD_minCLevel() || level > ZSTD_maxCLevel()) {
      throw std::invalid_argument("zstd level " + std::to_string(level) +
                                  " is outside " +
                                  std::to_string(ZSTD_minCLevel()) + ".." +
                                  std::to_string(ZSTD_maxCLevel()));
    }
    out.set_codec(v1::Compression::ZSTD);
    out.set_level(level);
    return out;
  }
  default:
    throw std::invalid_argument("unknown compression codec " +
                                std::to_string(compression.codec()));
  }
}

bool compressed(const v1::Compression &compression) {
  return compression.codec() == v1::Compression::ZSTD;
}

v1::Compression parse_compression(std::string_view spec) {
  v1::Compression c;
  const auto colon = spec.find(':');
  const auto name = spec.substr(0, colon);
  if (name == "none" && colon == std::string_view::npos) {
    c.set_codec(v1::Compression::NONE);
  } else if (name == "zstd") {
    c.set_codec(v1::Compression::ZSTD);
    if (colon != std::string_view::npos) {
      const std::string level(spec.substr(colon + 1));
      size_t used = 0;
      int value = 0;
      try {
        value = std::stoi(level, &used);
      } catch (const std::logic_error &) {
        used = std::string::npos;
      }
      if (used != level.size() || value == 0) {
        throw std::invalid_argument("zstd level is a non-zero integer: " +
                                    level);
      }
      c.set_level(value);
    }
  } else {
    throw std::invalid_argument("compression is none, zstd or zstd:LEVEL: " +
                                std::string(spec));
  }
  return resolve_compression(c);
}

std::string compression_name(const v1::Compression &compression) {
  if (!compressed(compression)) {
    return "none";
  }
  return "zstd:" + std::to_string(compression.level());
}

struct Codec::Impl {
  v1::Compression compression;
  std::unique_ptr<ZSTD_CCtx, CCtxFree> cctx;
  std::unique_ptr<ZSTD_DCtx, DCtxFree> dctx;
  std::string buf;
};

Codec::Codec(const v1::Compression &compression)
    : impl_(std::make_unique<Impl>()) {
  impl_->compression = resolve_compression(compression);
}

Codec::~Codec() = default;
Codec::Codec(Codec &&) noexcept = default;
Codec &Codec::operator=(Codec &&) noexcept = default;

const v1::Compression &Codec::compression() const { return impl_->compression; }

bool Codec::enabled() const { return compressed(impl_->compression); }

std::string_view Codec::compress(std::string_view message) {
  if (!enabled()) {
    return message;
  }
  if (!impl_->cctx) {
    impl_->cctx.reset(ZSTD_createCCtx());
    if (!impl_->cctx) {
      throw std::bad_alloc();
    }
    check(ZSTD_CCtx_setParameter(impl_->cctx.get(), ZSTD_c_compressionLevel,
                                 impl_->compression.level()),
          "zstd level");
    check(ZSTD_CCtx_setParameter(impl_->cctx.get(), ZSTD_c_contentSizeFlag, 1),
          "zstd content size");
  }
  auto &buf = impl_->buf;
  buf.resize(ZSTD_compressBound(message.size()));
  size_t n = ZSTD_compress2(impl_->cctx.get(), buf.data(), buf.size(),
                            message.data(), message.size());
  if (ZSTD_isError(n)) {
    throw std::runtime_error(std::string("zstd compress: ") +
                             ZSTD_getErrorName(n));
  }
  return std::string_view(buf.data(), n);
}

size_t Codec::content_size(std::string_view frame) {
  unsigned long long size =
      ZSTD_getFrameContentSize(frame.data(), frame.size());
  if (size == ZSTD_CONTENTSIZE_ERROR) {
    throw std::invalid_argument("not a zstd frame");
  }
  if (size == ZSTD_CONTENTSIZE_UNKNOWN) {
    throw std::invalid_argument("zstd frame without a content size");
  }
  if (size > MAX_DECOMPRESSED_SIZE) {
    throw std::invalid_argument("zstd frame content of " +
                                std::to_string(size) + " bytes is too large");
  }
  size_t frame_size = ZSTD_findFrameCompressedSize(frame.data(), frame.size());
  check(frame_size, "zstd frame");
  if (frame_size != frame.size()) {
    throw std::invalid_argument("bytes after the zstd frame");
  }
  return static_cast<size_t>(size);
}

void Codec::decompress(std::string_view frame, void *out, size_t size) {
  if (!enabled()) {
    if (size != frame.size()) {
      throw std::invalid_argument("output size does not match the message");
    }
    if (size > 0) {
      std::copy(frame.begin(), frame.end(), static_cast<char *>(out));
    }
    return;
  }
  if (size != content_size(frame)) {
    throw std::invalid_argument("output size does not match the frame");
  }
  if (!impl_->dctx) {
    impl_->dctx.reset(ZSTD_createDCtx());
    if (!impl_->dctx) {
      throw std::bad_alloc();
    }
  }
  size_t n = ZSTD_decompressDCtx(impl_->dctx.get(), out, size, frame.data(),
                                 frame.size());
  check(n, "zstd decompress");
  if (n != size) {
    throw std::invalid_argument("zstd frame shorter than its content size");
  }
}

std::string_view Codec::decompress(std::string_view frame) {
  if (!enabled()) {
    return frame;
  }
  size_t size = content_size(frame);
  impl_->buf.resize(size);
  decompress(frame, impl_->buf.data(), size);
  return std::string_view(impl_->buf.data(), size);
}

} // namespace sdrstream::wire
