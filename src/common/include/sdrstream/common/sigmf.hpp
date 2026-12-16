#pragma once

// SigMF recordings: a .sigmf-data file of samples and a .sigmf-meta JSON
// file describing them (https://sigmf.org).

#include "sdrstream/v1/sdrstream.pb.h"

#include <nlohmann/json.hpp>

#include <cstdint>
#include <filesystem>
#include <fstream>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

namespace sdrstream::sigmf {

inline constexpr const char *kVersion = "1.2.0";
inline constexpr const char *kDataExt = ".sigmf-data";
inline constexpr const char *kMetaExt = ".sigmf-meta";

// Metadata that does not follow the SigMF core schema or does not match its
// data file.
class Error : public std::runtime_error {
public:
  using std::runtime_error::runtime_error;
};

struct Global {
  std::string datatype; // e.g. "ci16_le"
  std::optional<double> sample_rate;
  std::string version = kVersion;
  uint32_t num_channels = 1;
  std::string hw;
  std::string recorder;
  std::string description;
  std::string author;
};

struct Capture {
  uint64_t sample_start = 0;
  std::optional<double> frequency;
  // Nanoseconds since the Unix epoch, UTC.
  std::optional<int64_t> datetime_ns;
};

struct Annotation {
  uint64_t sample_start = 0;
  std::optional<uint64_t> sample_count;
  std::string label;
  std::string comment;
  std::string generator;
};

struct Metadata {
  Global global;
  std::vector<Capture> captures;
  std::vector<Annotation> annotations;
};

// ISO 8601 UTC with nanoseconds, e.g. "2024-01-02T03:04:05.000000006Z".
std::string format_datetime(int64_t ns);
// Accepts "YYYY-MM-DDTHH:MM:SS[.fraction](Z|+hh:mm|-hh:mm)". Throws Error.
int64_t parse_datetime(std::string_view text);

nlohmann::ordered_json to_json(const Metadata &meta);
// Strict: unknown core: fields, wrong types, unsupported datatypes and
// unordered captures are errors. Fields of other namespaces are ignored.
Metadata from_json(const nlohmann::json &doc);

// The recording base path of base, base.sigmf-data or base.sigmf-meta.
std::filesystem::path base_path(const std::filesystem::path &path);
std::filesystem::path data_path(const std::filesystem::path &base);
std::filesystem::path meta_path(const std::filesystem::path &base);

// The wire format of a datatype; throws Error if sdrstream has none.
v1::SampleFormat format_of(const std::string &datatype);

// Writes a recording: samples as they come, the metadata on flush() and
// close(). A capture or annotation at a sample index already holding one
// replaces it (captures) or is added after it (annotations).
class Writer {
public:
  // Throws Error if the files cannot be created or the datatype is not
  // supported.
  Writer(const std::filesystem::path &base, Global global);
  ~Writer();
  Writer(const Writer &) = delete;
  Writer &operator=(const Writer &) = delete;

  // n items of num_channels interleaved samples of the datatype.
  void write(const void *items, size_t n);
  void capture(const Capture &c);
  void annotate(const Annotation &a);
  // Samples per channel written so far.
  uint64_t samples() const { return samples_; }
  const Metadata &metadata() const { return meta_; }
  // Write the metadata file as it stands.
  void flush();
  void close();

private:
  std::filesystem::path base_;
  std::ofstream data_;
  Metadata meta_;
  size_t item_size_ = 0;
  uint64_t samples_ = 0;
  bool closed_ = false;
};

// Reads a recording, validating its metadata against its data file.
class Reader {
public:
  // Throws Error on missing files or invalid metadata.
  explicit Reader(const std::filesystem::path &path);
  const Metadata &metadata() const { return meta_; }
  v1::SampleFormat format() const { return format_; }
  size_t item_size() const { return item_size_; }
  // Samples per channel in the data file.
  uint64_t samples() const { return samples_; }
  // Read up to n items; returns the number read, 0 at the end.
  size_t read(void *items, size_t n);
  // The capture holding sample index, if any.
  const Capture *capture_at(uint64_t index) const;

private:
  Metadata meta_;
  v1::SampleFormat format_ = v1::FORMAT_UNSPECIFIED;
  size_t item_size_ = 0;
  uint64_t samples_ = 0;
  std::ifstream data_;
};

} // namespace sdrstream::sigmf
