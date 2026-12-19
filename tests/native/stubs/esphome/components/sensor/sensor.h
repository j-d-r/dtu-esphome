// Stub: a sensor that remembers what was published.
#pragma once

#include "esphome/core/entity_base.h"

#include <vector>

#define SUB_SENSOR(name) \
 protected: \
  sensor::Sensor *name##_sensor_{nullptr}; \
\
 public: \
  void set_##name##_sensor(sensor::Sensor *sensor) { this->name##_sensor_ = sensor; }

namespace esphome::sensor {

class Sensor {
 public:
  void publish_state(float state) { states.push_back(state); }
  std::vector<float> states;
};

}  // namespace esphome::sensor
