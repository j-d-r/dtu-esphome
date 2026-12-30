// Stub: a number that remembers what was published.
#pragma once

#include "esphome/core/entity_base.h"

#include <vector>

#define SUB_NUMBER(name) \
 protected: \
  number::Number *name##_number_{nullptr}; \
\
 public: \
  void set_##name##_number(number::Number *number) { this->name##_number_ = number; }

namespace esphome::number {

class Number {
 public:
  void publish_state(float state) { states.push_back(state); }
  std::vector<float> states;
};

}  // namespace esphome::number
