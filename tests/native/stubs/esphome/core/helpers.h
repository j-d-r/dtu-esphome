// The ESPHome helpers the components use: the byte-order ones are copies, the CRCs compute the same
// values without ESPHome's lookup tables.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <type_traits>

namespace esphome {

template<typename T> constexpr T encode_value(const uint8_t *bytes) {
  std::make_unsigned_t<T> val = 0;
  for (size_t i = 0; i < sizeof(T); i++) {
    val <<= 8;
    val |= bytes[i];
  }
  return static_cast<T>(val);
}

template<typename T> constexpr T encode_value_le(const uint8_t *bytes) {
  std::make_unsigned_t<T> val = 0;
  for (size_t i = sizeof(T); i > 0; i--) {
    val <<= 8;
    val |= bytes[i - 1];
  }
  return static_cast<T>(val);
}

template<typename T> constexpr T byteswap(T n) {
  T m = 0;
  for (size_t i = 0; i < sizeof(T); i++) {
    m = static_cast<T>((m << 8) | ((n >> (8 * i)) & 0xFF));
  }
  return m;
}

constexpr uint8_t *put_be16(uint8_t *dst, uint16_t value) {
  dst[0] = static_cast<uint8_t>(value >> 8);
  dst[1] = static_cast<uint8_t>(value);
  return dst + 2;
}

constexpr uint8_t *put_be32(uint8_t *dst, uint32_t value) {
  dst[0] = static_cast<uint8_t>(value >> 24);
  dst[1] = static_cast<uint8_t>(value >> 16);
  dst[2] = static_cast<uint8_t>(value >> 8);
  dst[3] = static_cast<uint8_t>(value);
  return dst + 4;
}

constexpr uint8_t *put_le32(uint8_t *dst, uint32_t value) {
  dst[0] = static_cast<uint8_t>(value);
  dst[1] = static_cast<uint8_t>(value >> 8);
  dst[2] = static_cast<uint8_t>(value >> 16);
  dst[3] = static_cast<uint8_t>(value >> 24);
  return dst + 4;
}

// The mask takes the value's type, like ESPHome's std::type_identity_t parameter (not in C++17).
template<typename T, typename M> constexpr void assign_bits(T &value, M mask, bool on) {
  if (on) {
    value |= static_cast<T>(mask);
  } else {
    value &= static_cast<T>(~static_cast<T>(mask));
  }
}

// Only most significant bit first.
inline uint8_t crc8(const uint8_t *data, uint8_t len, uint8_t crc, uint8_t poly, bool /*msb_first*/) {
  while (len-- != 0) {
    crc ^= *data++;
    for (int i = 0; i < 8; i++) {
      crc = (crc & 0x80) != 0 ? (crc << 1) ^ poly : crc << 1;
    }
  }
  return crc;
}

// Only the default parameters.
inline uint16_t crc16(const uint8_t *data, uint16_t len) {
  uint16_t crc = 0xFFFF;
  while (len-- != 0) {
    crc ^= *data++;
    for (int i = 0; i < 8; i++) {
      crc = (crc & 0x0001) != 0 ? (crc >> 1) ^ 0xA001 : crc >> 1;
    }
  }
  return crc;
}

constexpr size_t format_hex_size(size_t byte_count) { return byte_count * 2 + 1; }
constexpr size_t format_hex_pretty_size(size_t byte_count) { return byte_count * 3; }

// A separator of '\0' means none.
template<size_t N>
char *format_hex_pretty_to(char (&buffer)[N], const uint8_t *data, size_t length, char separator = ':') {
  buffer[0] = '\0';
  size_t pos = 0;
  for (size_t i = 0; i < length; i++) {
    const bool separate = separator != '\0' && i > 0;
    if (pos + separate + 3 > N) {
      break;
    }
    if (separate) {
      buffer[pos++] = separator;
    }
    std::snprintf(&buffer[pos], 3, "%02X", data[i]);
    pos += 2;
  }
  return buffer;
}

__attribute__((format(printf, 4, 5))) inline size_t buf_append_printf(char *buf, size_t size, size_t pos,
                                                                      const char *fmt, ...) {
  if (pos >= size) {
    return size;
  }
  va_list args;
  va_start(args, fmt);
  const int written = std::vsnprintf(buf + pos, size - pos, fmt, args);
  va_end(args);
  return written < 0 ? pos : std::min(pos + static_cast<size_t>(written), size);
}

class HighFrequencyLoopRequester {
 public:
  void start() {}
  void stop() {}
};

}  // namespace esphome
