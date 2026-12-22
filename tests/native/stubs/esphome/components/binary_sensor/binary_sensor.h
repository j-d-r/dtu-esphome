// Stub: a binary sensor that remembers what was published.
#pragma once

#include "esphome/core/entity_base.h"

#include <vector>

#define SUB_BINARY_SENSOR(name) \
 protected: \
  binary_sensor::BinarySensor *name##_binary_sensor_{nullptr}; \
\
 public: \
  void set_##name##_binary_sensor(binary_sensor::BinarySensor *binary_sensor) { \
    this->name##_binary_sensor_ = binary_sensor; \
  }

namespace esphome::binary_sensor {

class BinarySensor {
 public:
  void publish_state(bool state) { states.push_back(state); }
  std::vector<bool> states;
};

}  // namespace esphome::binary_sensor
