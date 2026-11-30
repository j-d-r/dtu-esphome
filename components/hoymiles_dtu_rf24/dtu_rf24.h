#pragma once

#include "esphome/core/defines.h"

#include "esphome/components/hoymiles_dtu_base/dtu_base.h"
#include "esphome/components/spi/spi.h"
#include "esphome/core/gpio.h"

namespace esphome::hoymiles_dtu {

enum HmPaLevel : uint8_t {
  PA_MIN = 0,
  PA_LOW = 1,
  PA_HIGH = 2,
  PA_MAX = 3,
};

// DTU hub for HM-series inverters on an nRF24L01+ radio.
class HoymilesDtuRf24 : public HoymilesDtuBase,
                        public spi::SPIDevice<spi::BIT_ORDER_MSB_FIRST, spi::CLOCK_POLARITY_LOW,
                                              spi::CLOCK_PHASE_LEADING, spi::DATA_RATE_1MHZ> {
 public:
  void set_ce_pin(GPIOPin *pin) { ce_pin_ = pin; }
  void set_irq_pin(GPIOPin *pin) {
    irq_pin_base_ = pin;
    if (pin != nullptr && pin->is_internal()) {
      irq_pin_ = static_cast<InternalGPIOPin *>(pin);
    }
  }
  void set_pa_level(HmPaLevel pa_level) { pa_level_ = pa_level; }

  void setup() override;
  void dump_config() override;

 protected:
  // The HM reply comes back rxOffset=3 channel indices from the TX channel; RX starts there.
  uint8_t rx_start_channel_index_() const { return (tx_channel_index_ + 3) % 5; }
  bool setup_radio_();
  void configure_radio_();
  // Also program the inverter's address as the TX and auto-ACK address.
  void begin_exchange(ExchangeKind kind, HoymilesDtuInverter *inverter) override;
  void transmit_request(uint32_t now) override;
  static void irq_handler(HoymilesDtuRf24 *arg);
  void poll_tx(uint32_t now) override;
  void poll_rx(uint32_t now) override;
  void log_exchange_summary(bool success, const char *error, uint32_t now) override;
  void stop_radio() override { stop_listening_(); }
  void read_available_packets_();
  void begin_rx_window_(uint32_t now);
  void start_listening_(uint8_t channel);
  void stop_listening_();
  void set_channel_(uint8_t channel);
  void set_rx_mode_(bool enabled);
  void set_ce_(bool level);
  void clear_status_(uint8_t mask);
  void tx_payload_(const uint8_t *payload, uint8_t len);
  bool rx_payload_(uint8_t *payload, uint8_t *len);
  uint8_t get_dynamic_payload_size_();
  uint8_t read_register_(uint8_t reg);
  void read_register_(uint8_t reg, uint8_t *data, uint8_t len);
  void write_register_(uint8_t reg, uint8_t value);
  void write_register_(uint8_t reg, const uint8_t *data, uint8_t len);
  uint8_t command_(uint8_t command);
  uint8_t command_(uint8_t command, const uint8_t *tx, uint8_t *rx, uint8_t len);
  static bool plausible_status(uint8_t status);

  GPIOPin *ce_pin_{nullptr};
  GPIOPin *irq_pin_base_{nullptr};
  InternalGPIOPin *irq_pin_{nullptr};
  HmPaLevel pa_level_{PA_LOW};
  uint8_t detected_status_{0xFF};
  uint8_t detected_config_{0xFF};
  uint8_t detected_setup_aw_{0xFF};
  uint8_t detected_rf_setup_{0xFF};
  uint32_t last_channel_switch_ms_{0};
  uint8_t tx_channel_index_{0};
  uint8_t current_rx_channel_index_{0};
  bool rx_pendular_{false};
  uint8_t tx_status_{0};
};

}  // namespace esphome::hoymiles_dtu
