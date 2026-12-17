#pragma once

#include "sdrstream/v1/sdrstream.pb.h"

#include <google/protobuf/util/message_differencer.h>

#include <initializer_list>
#include <string>
#include <utility>

namespace sdrstream::wire {

inline v1::Value B(bool b) {
  v1::Value v;
  v.set_b(b);
  return v;
}
inline v1::Value I(int64_t i) {
  v1::Value v;
  v.set_i(i);
  return v;
}
inline v1::Value U(uint64_t u) {
  v1::Value v;
  v.set_u(u);
  return v;
}
inline v1::Value D(double d) {
  v1::Value v;
  v.set_d(d);
  return v;
}
inline v1::Value S(const std::string &s) {
  v1::Value v;
  v.set_s(s);
  return v;
}
inline v1::Value Raw(const std::string &s) {
  v1::Value v;
  v.set_raw(s);
  return v;
}
inline v1::Value C(double re, double im) {
  v1::Value v;
  v.mutable_c()->set_re(re);
  v.mutable_c()->set_im(im);
  return v;
}
inline v1::Value Nil() {
  v1::Value v;
  v.mutable_nil();
  return v;
}
inline v1::Value tuple(std::initializer_list<v1::Value> items) {
  v1::Value v;
  v.mutable_tuple();
  for (const auto &item : items) {
    *v.mutable_tuple()->add_items() = item;
  }
  return v;
}
inline v1::Value
dict(std::initializer_list<std::pair<std::string, v1::Value>> items) {
  v1::Value v;
  v.mutable_dict();
  for (const auto &[k, item] : items) {
    (*v.mutable_dict()->mutable_items())[k] = item;
  }
  return v;
}

inline bool same(const v1::Value &a, const v1::Value &b) {
  return google::protobuf::util::MessageDifferencer::Equals(a, b);
}

} // namespace sdrstream::wire
