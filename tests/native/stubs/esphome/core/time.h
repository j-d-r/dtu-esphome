#pragma once

#include <cstdint>

namespace esphome {

inline int32_t g_timezone_offset = 0;

struct ESPTime {
  static int32_t timezone_offset() { return g_timezone_offset; }
};

}  // namespace esphome
