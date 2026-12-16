#pragma once

#include <google/protobuf/message.h>
#include <yaml-cpp/yaml.h>

#include <stdexcept>
#include <string>
#include <vector>

namespace sdrstream {

// A YAML document that does not match the message schema. what() carries
// the line and the field path, e.g. "line 4: channels[0].freq: ...".
class YamlError : public std::runtime_error {
public:
  YamlError(const std::string &path, int line, const std::string &message);
  const std::string &path() const { return path_; }
  int line() const { return line_; }

private:
  std::string path_;
  int line_;
};

// Fill msg from node, strictly: the type of every scalar comes from the
// field it is assigned to, unknown fields, wrong types and out of range
// values are errors. Fields already set in msg that the node does not
// mention are kept, so a parsed config can be overlaid on defaults.
void yaml_to_message(const YAML::Node &node, google::protobuf::Message &msg);

// Parse YAML text into msg (one document).
void yaml_text_to_message(const std::string &text,
                          google::protobuf::Message &msg);

// Every message in a YAML stream: each document is either one message
// (a mapping) or a sequence of messages.
template <typename M>
std::vector<M> yaml_text_to_messages(const std::string &text) {
  std::vector<M> out;
  std::vector<YAML::Node> docs;
  try {
    docs = YAML::LoadAll(text);
  } catch (const YAML::Exception &e) {
    throw YamlError("", e.mark.line + 1, e.msg);
  }
  for (const auto &doc : docs) {
    if (doc.IsSequence()) {
      for (const auto &item : doc) {
        yaml_to_message(item, out.emplace_back());
      }
    } else if (!doc.IsNull()) {
      yaml_to_message(doc, out.emplace_back());
    }
  }
  return out;
}

// The set fields of msg as a YAML node / block YAML text. Enums are written
// by name and maps with sorted keys, so the output is stable and parses
// back to an equal message.
YAML::Node message_to_yaml(const google::protobuf::Message &msg);
std::string message_to_yaml_text(const google::protobuf::Message &msg);

} // namespace sdrstream
