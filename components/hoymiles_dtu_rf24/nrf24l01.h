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

// nRF24L01+ driver, configured the way Hoymiles HM inverters (and Ahoy) use the chip: 250 kbps,
// CRC16, 5-byte addresses, auto-ACK with 15 retries, dynamic payloads. It knows the chip, not the
// Hoymiles protocol: which channel to hop to and when, what to send and how long to wait are the
// hub's business (HoymilesDtuRf24). The chip sits on an ESPHome SPI bus, so this class is the
// SPIDevice; the hub owns it as a member and the codegen registers the SPI settings on it.
class Nrf24l01 : public spi::SPIDevice<spi::BIT_ORDER_MSB_FIRST, spi::CLOCK_POLARITY_LOW, spi::CLOCK_PHASE_LEADING,
                                       spi::DATA_RATE_1MHZ> {
 public:
  // How a transmission is going, from one STATUS read.
  enum class TxResult : uint8_t {
    PENDING,  // still retrying (or never started)
    ACKED,    // TX_DS: the receiver acknowledged it
    MAX_RT,   // all auto-retransmits went unacknowledged
  };

  void set_ce_pin(GPIOPin *pin) { ce_pin_ = pin; }
  GPIOPin *get_ce_pin() const { return ce_pin_; }
  GPIOPin *get_cs_pin() const { return cs_; }
  void set_pa_level(HmPaLevel pa_level) { pa_level_ = pa_level; }

  // Set up CE and the SPI device, probe the chip and configure it, leaving it powered up in TX
  // mode with CE low. Returns false when the chip does not answer plausibly.
  bool setup();
  // Registers read while probing/after configuring, for the config dump and probe-failure log.
  uint8_t get_detected_status() const { return detected_status_; }
  uint8_t get_detected_config() const { return detected_config_; }
  uint8_t get_detected_setup_aw() const { return detected_setup_aw_; }
  uint8_t get_detected_rf_setup() const { return detected_rf_setup_; }

  void set_channel(uint8_t channel);
  uint8_t get_channel() const { return channel_; }
  // The peer's address: TX_ADDR, and RX pipe 0 so its auto-ACKs are received.
  void set_tx_address(const uint8_t *address);

  // Enter RX on `channel`, listening on pipe 1 for `rx_address` (flushes the RX FIFO and clears
  // every interrupt flag first). Blocks for the 130 us RX settling time.
  void start_listening(uint8_t channel, const uint8_t *rx_address);
  // CE low and back to TX mode. Blocks for the 130 us settling time.
  void stop_listening();

  // Load `payload` into the (flushed) TX FIFO and start transmitting with auto-ACK. Completion is
  // polled with poll_transmit(), so a transmission never blocks the loop.
  void begin_transmit(const uint8_t *payload, uint8_t len);
  // One STATUS read; `status` receives the raw register for diagnostics. On ACKED the transmission
  // is ended (CE low, TX_DS cleared); on MAX_RT the caller ends it with abort_transmit().
  TxResult poll_transmit(uint8_t *status);
  // End a transmission that was not acknowledged (MAX_RT or a caller-side timeout): CE low, clear
  // MAX_RT and flush the TX FIFO.
  void abort_transmit();

  // One STATUS read: true while the RX FIFO holds a packet. Also records whether RX_DR was raised,
  // see rx_flag_raised().
  bool packet_available();
  // Whether RX_DR was set at the last packet_available() call. It can be set with an empty FIFO,
  // and must then still be cleared so the IRQ line is released.
  bool rx_flag_raised() const { return rx_flag_raised_; }
  // Read the next packet from the RX FIFO into `payload` (room for 32 bytes). Returns its length,
  // or 0 when the reported width was invalid (the RX FIFO is then flushed).
  uint8_t read_packet(uint8_t *payload);
  // Clear RX_DR, which releases the IRQ line.
  void clear_rx_flag();

 protected:
  void configure_();
  void set_rx_mode_(bool enabled);
  void set_ce_(bool level);
  void clear_status_(uint8_t mask);
  uint8_t get_dynamic_payload_size_();
  uint8_t read_register_(uint8_t reg);
  void read_register_(uint8_t reg, uint8_t *data, uint8_t len);
  void write_register_(uint8_t reg, uint8_t value);
  void write_register_(uint8_t reg, const uint8_t *data, uint8_t len);
  uint8_t command_(uint8_t command);
  uint8_t command_(uint8_t command, const uint8_t *tx, uint8_t *rx, uint8_t len);
  static bool plausible_status(uint8_t status);

  GPIOPin *ce_pin_{nullptr};
  HmPaLevel pa_level_{PA_LOW};
  uint8_t channel_{0};
  bool rx_flag_raised_{false};
  uint8_t detected_status_{0xFF};
  uint8_t detected_config_{0xFF};
  uint8_t detected_setup_aw_{0xFF};
  uint8_t detected_rf_setup_{0xFF};
};

}  // namespace esphome::hoymiles_dtu
