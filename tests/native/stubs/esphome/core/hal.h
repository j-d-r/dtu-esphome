// Minimal stub of ESPHome's HAL for the native tests. protocol.cpp only needs the declaration of
// get_mac_address_raw (used by hm_generate_dtu_serial), the hubs also millis(), the CMT2300A driver
// the delays; each test provides the definitions it needs. The real header is not available off-device.
#pragma once

#include <cstdint>

#define IRAM_ATTR

namespace esphome {

void get_mac_address_raw(uint8_t *mac);
uint32_t millis();
void delay(uint32_t ms);
void delayMicroseconds(uint32_t us);

}  // namespace esphome
