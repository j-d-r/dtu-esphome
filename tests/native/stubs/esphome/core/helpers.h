// Stub of the ESPHome helpers the hubs use.
#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdio>

namespace esphome {

constexpr size_t format_hex_pretty_size(size_t byte_count) { return byte_count * 3; }

template<size_t N>
char *format_hex_pretty_to(char (&buffer)[N], const uint8_t *data, size_t length, char separator = ':') {
  buffer[0] = '\0';
  for (size_t i = 0; i < length && (i + 1) * 3 <= N; i++) {
    std::snprintf(&buffer[i * 3], 4 - (i + 1 == N / 3), "%02X%c", data[i], i + 1 < length ? separator : '\0');
  }
  return buffer;
}

class HighFrequencyLoopRequester {
 public:
  void start() {}
  void stop() {}
};

}  // namespace esphome
