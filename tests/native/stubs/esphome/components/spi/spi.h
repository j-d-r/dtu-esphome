// Stub: enough for Nrf24l01 to be declared. The hub test replaces the driver itself.
#pragma once

#include "esphome/core/gpio.h"

namespace esphome::spi {

enum SPIBitOrder { BIT_ORDER_MSB_FIRST };
enum SPIClockPolarity { CLOCK_POLARITY_LOW };
enum SPIClockPhase { CLOCK_PHASE_LEADING };
enum SPIDataRate { DATA_RATE_1MHZ };

template<SPIBitOrder, SPIClockPolarity, SPIClockPhase, SPIDataRate> class SPIDevice {
 protected:
  GPIOPin *cs_{nullptr};
};

}  // namespace esphome::spi
