#pragma once

#include "esphome/components/spi/spi.h"
#include "esphome/core/gpio.h"

#include <cstdint>

namespace esphome::hoymiles_dtu {

enum HmPaLevel : uint8_t {
  PA_MIN = 0,
  PA_LOW = 1,
  PA_HIGH = 2,
  PA_MAX = 3,
};

// nRF24L01+ set up as HM inverters use it: 250 kbps, CRC16, 5-byte addresses, auto-ACK with 15
// retries, dynamic payloads. Protocol timing belongs to HoymilesDtuRf24.
class Nrf24l01 : public spi::SPIDevice<spi::BIT_ORDER_MSB_FIRST, spi::CLOCK_POLARITY_LOW, spi::CLOCK_PHASE_LEADING,
                                       spi::DATA_RATE_1MHZ> {
 public:
  enum class TxResult : uint8_t {
    PENDING,
    ACKED,
    MAX_RT,
  };

  void set_ce_pin(GPIOPin *pin) { ce_pin_ = pin; }
  GPIOPin *get_ce_pin() const { return ce_pin_; }
  GPIOPin *get_cs_pin() const { return cs_; }
  void set_pa_level(HmPaLevel pa_level) { pa_level_ = pa_level; }

  // Leaves the chip powered up in TX mode with CE low.
  bool setup();
  uint8_t get_detected_status() const { return detected_status_; }
  uint8_t get_detected_config() const { return detected_config_; }
  uint8_t get_detected_setup_aw() const { return detected_setup_aw_; }
  uint8_t get_detected_rf_setup() const { return detected_rf_setup_; }

  void set_channel(uint8_t channel);
  uint8_t get_channel() const { return channel_; }
  // Also set on pipe 0 to receive the auto-ACKs.
  void set_tx_address(const uint8_t *address);
  void set_rx_address(const uint8_t *address);

  // Both block for the 130 us settling time.
  void start_listening(uint8_t channel);
  void stop_listening();

  void begin_transmit(const uint8_t *payload, uint8_t len);
  // On MAX_RT, or on a timeout, the caller must call abort_transmit().
  TxResult poll_transmit(uint8_t *status);
  void abort_transmit();

  bool packet_available();
  // `payload` holds 32 bytes. Returns 0 on an invalid width.
  uint8_t read_packet(uint8_t *payload);

 protected:
  void configure_();
  void set_rx_mode_(bool enabled);
  void set_ce_(bool level);
  void clear_status_(uint8_t mask);
  uint8_t read_register_(uint8_t reg);
  void write_register_(uint8_t reg, uint8_t value);
  void write_register_(uint8_t reg, const uint8_t *data, uint8_t len);
  uint8_t command_(uint8_t command);
  uint8_t command_(uint8_t command, const uint8_t *tx, uint8_t *rx, uint8_t len);
  static bool plausible_status(uint8_t status);

  GPIOPin *ce_pin_{nullptr};
  HmPaLevel pa_level_{PA_LOW};
  uint8_t channel_{0};
  bool listening_{false};
  uint8_t detected_status_{0xFF};
  uint8_t detected_config_{0xFF};
  uint8_t detected_setup_aw_{0xFF};
  uint8_t detected_rf_setup_{0xFF};
};

}  // namespace esphome::hoymiles_dtu
