// Stub: a text sensor that remembers what was published.
#pragma once

#include "esphome/core/entity_base.h"

#include <string>
#include <vector>

#define SUB_TEXT_SENSOR(name) \
 protected: \
  text_sensor::TextSensor *name##_text_sensor_{nullptr}; \
\
 public: \
  void set_##name##_text_sensor(text_sensor::TextSensor *text_sensor) { this->name##_text_sensor_ = text_sensor; }

namespace esphome::text_sensor {

class TextSensor {
 public:
  void publish_state(const char *state) { states.emplace_back(state); }
  std::vector<std::string> states;
};

}  // namespace esphome::text_sensor
