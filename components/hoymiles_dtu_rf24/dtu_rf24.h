#pragma once

#include "esphome/core/defines.h"

#include "nrf24l01.h"
#include "esphome/components/hoymiles_dtu_base/dtu_base.h"
#include "esphome/core/gpio.h"

namespace esphome::hoymiles_dtu {

// DTU hub for HM-series inverters on an nRF24L01+ radio. The chip itself is driven by Nrf24l01;
// this class holds the HM link behaviour on top of it: the five-channel TX round-robin, the RX
// channel pendulum, the acquisition burst and the record re-requests.
class HoymilesDtuRf24 : public HoymilesDtuBase {
 public:
  // The radio is the SPI device; the codegen registers the SPI settings on it through this.
  Nrf24l01 &get_radio() { return radio_; }
  void set_ce_pin(GPIOPin *pin) { radio_.set_ce_pin(pin); }
  void set_irq_pin(GPIOPin *pin) {
    irq_pin_base_ = pin;
    if (pin != nullptr && pin->is_internal()) {
      irq_pin_ = static_cast<InternalGPIOPin *>(pin);
    }
  }
  void set_pa_level(HmPaLevel pa_level) { radio_.set_pa_level(pa_level); }

  void setup() override;
  void dump_config() override;

 protected:
  // The HM reply comes back rxOffset=3 channel indices from the TX channel; RX starts there.
  uint8_t rx_start_channel_index_() const { return (tx_channel_index_ + 3) % 5; }
  static void irq_handler(HoymilesDtuRf24 *arg);
  // Also program the inverter's address as the TX and auto-ACK address.
  void begin_exchange(ExchangeKind kind, HoymilesDtuInverter *inverter) override;
  void transmit_request(uint32_t now) override;
  void poll_tx(uint32_t now) override;
  void begin_rx_window_(uint32_t now);
  void poll_rx(uint32_t now) override;
  void read_available_packets_();
  void log_exchange_summary(bool success, const char *error, uint32_t now) override;
  void stop_radio() override { radio_.stop_listening(); }

  Nrf24l01 radio_;
  GPIOPin *irq_pin_base_{nullptr};
  InternalGPIOPin *irq_pin_{nullptr};
  uint32_t last_channel_switch_ms_{0};
  uint8_t tx_channel_index_{0};
  uint8_t current_rx_channel_index_{0};
  bool rx_pendular_{false};
  uint8_t tx_status_{0};
};

}  // namespace esphome::hoymiles_dtu
