// Stub of ESPHome's log macros: the messages go to test_log(). Format strings are not checked here,
// because uint64_t is `unsigned long` on 64-bit hosts; the firmware builds check them.
#pragma once

#define ESPHOME_LOG_HAS_DEBUG

namespace esphome {

struct LogString;

void test_log(char level, const char *format, ...);

}  // namespace esphome

#define LOG_STR(s) (reinterpret_cast<const ::esphome::LogString *>(s))
#define ESP_LOGE(tag, ...) ::esphome::test_log('E', __VA_ARGS__)
#define ESP_LOGW(tag, ...) ::esphome::test_log('W', __VA_ARGS__)
#define ESP_LOGI(tag, ...) ::esphome::test_log('I', __VA_ARGS__)
#define ESP_LOGD(tag, ...) ::esphome::test_log('D', __VA_ARGS__)
#define ESP_LOGD_HEX(tag, data, len, max_bytes, format, ...) \
  do { \
    char hex_buf[::esphome::format_hex_pretty_size(max_bytes)]; \
    ESP_LOGD(tag, format, __VA_ARGS__ __VA_OPT__(, )::esphome::format_hex_pretty_to(hex_buf, data, len)); \
  } while (0)
#define ESP_LOGCONFIG(tag, ...) ::esphome::test_log('C', __VA_ARGS__)
#define YESNO(b) ((b) ? "YES" : "NO")
#define LOG_PIN(prefix, pin) (void) (pin)
#define LOG_UPDATE_INTERVAL(component) (void) (component)
