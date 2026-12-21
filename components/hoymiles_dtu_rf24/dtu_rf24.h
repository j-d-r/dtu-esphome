#pragma once

#include "nrf24l01.h"
#include "esphome/components/hoymiles_dtu_base/dtu_base.h"

namespace esphome::hoymiles_dtu {

// HM hub (nRF24L01+): channel hopping and retries on top of Nrf24l01.
class HoymilesDtuRf24 : public HoymilesDtuBase {
 public:
  // The SPI device, for codegen.
  Nrf24l01 &get_radio() { return radio_; }
  void set_ce_pin(GPIOPin *pin) { radio_.set_ce_pin(pin); }
  void set_pa_level(HmPaLevel pa_level) { radio_.set_pa_level(pa_level); }

  void setup() override;
  void dump_config() override;

 protected:
  // The reply comes back 3 channel indices from the TX channel (Ahoy rxOffset).
  uint8_t rx_start_channel_index_() const { return (tx_channel_index_ + 3) % 5; }
  void begin_exchange(ExchangeKind kind, HoymilesDtuInverter *inverter) override;
  void transmit_request(uint32_t now) override;
  void poll_tx(uint32_t now) override;
  void begin_rx_window_(uint32_t now);
  void poll_rx(uint32_t now) override;
  void read_available_packets_();
  void log_exchange_summary(bool success, const char *error, uint32_t now) override;
  void stop_radio() override { radio_.stop_listening(); }
  bool is_hms() const override { return false; }

  Nrf24l01 radio_;
  uint8_t inverter_address_[5]{};
  uint32_t last_channel_switch_ms_{0};
  uint8_t tx_channel_index_{0};
  uint8_t current_rx_channel_index_{0};
  bool rx_pendular_{false};
  uint8_t tx_status_{0};
};

}  // namespace esphome::hoymiles_dtu
