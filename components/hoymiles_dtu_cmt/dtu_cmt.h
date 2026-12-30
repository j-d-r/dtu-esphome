#pragma once

#include "cmt2300a.h"
#include "esphome/components/hoymiles_dtu_base/dtu_base.h"

namespace esphome::hoymiles_dtu {

// HMS hub (CMT2300A). Unlike the nRF24: one fixed frequency, no auto-ACK or address filter, and an
// inverter that lost its DTU must be moved off its boot frequency with a channel change.
class HoymilesDtuCmt : public HoymilesDtuBase {
 public:
  void set_radio_pins(GPIOPin *sclk, GPIOPin *sdio, GPIOPin *csb, GPIOPin *fcsb) {
    radio_.set_pins(sclk, sdio, csb, fcsb);
  }
#ifdef USE_HOYMILES_CMT_HARDWARE_SPI
  void set_spi_host(spi_host_device_t host, bool fallback) { radio_.set_spi_host(host, fallback); }
#endif
  void set_region(HmCmtRegion region) { radio_.set_region(region); }
  // 0 keeps the region default.
  void set_frequency(uint32_t frequency_hz) { frequency_hz_ = frequency_hz; }
  void set_tx_power(int8_t dbm) { radio_.set_tx_power_dbm(dbm); }

  void setup() override;
  void dump_config() override;

 protected:
  enum class TxStep : uint8_t {
    CHANNEL_CHANGE,
    REQUEST,
  };

  void transmit_first_request(uint32_t now) override;
  void transmit_channel_change_(uint32_t now);
  void transmit_request(uint32_t now) override;
  void poll_tx(uint32_t now) override;
  void begin_rx_window_(uint32_t now);
  void poll_rx(uint32_t now) override;
  void read_available_packets_();
  void log_exchange_summary(bool success, const char *error, uint32_t now) override;
  void stop_radio() override { radio_.sleep(); }
  bool is_hms() const override { return true; }
  void record_published() override { active_inverter_->publish_signal_strength(last_rssi_dbm_); }

  Cmt2300a radio_;
  uint32_t frequency_hz_{0};
  uint8_t work_channel_{0};
  uint8_t boot_channel_{0};
  TxStep tx_step_{TxStep::REQUEST};
  int8_t last_rssi_dbm_{0};
};

}  // namespace esphome::hoymiles_dtu
