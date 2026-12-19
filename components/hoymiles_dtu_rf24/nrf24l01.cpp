#include "nrf24l01.h"

#include "esphome/core/hal.h"
#include "esphome/core/log.h"

namespace esphome::hoymiles_dtu {

static const char *const TAG = "hoymiles_dtu.nrf24";

static constexpr uint8_t NRF_R_REGISTER = 0x00;
static constexpr uint8_t NRF_W_REGISTER = 0x20;
static constexpr uint8_t NRF_R_RX_PAYLOAD = 0x61;
static constexpr uint8_t NRF_W_TX_PAYLOAD = 0xA0;
static constexpr uint8_t NRF_FLUSH_TX = 0xE1;
static constexpr uint8_t NRF_FLUSH_RX = 0xE2;
static constexpr uint8_t NRF_ACTIVATE = 0x50;
static constexpr uint8_t NRF_R_RX_PL_WID = 0x60;
static constexpr uint8_t NRF_NOP = 0xFF;

static constexpr uint8_t NRF_REG_CONFIG = 0x00;
static constexpr uint8_t NRF_REG_EN_AA = 0x01;
static constexpr uint8_t NRF_REG_EN_RXADDR = 0x02;
static constexpr uint8_t NRF_REG_SETUP_AW = 0x03;
static constexpr uint8_t NRF_REG_SETUP_RETR = 0x04;
static constexpr uint8_t NRF_REG_RF_CH = 0x05;
static constexpr uint8_t NRF_REG_RF_SETUP = 0x06;
static constexpr uint8_t NRF_REG_STATUS = 0x07;
static constexpr uint8_t NRF_REG_RX_ADDR_P0 = 0x0A;
static constexpr uint8_t NRF_REG_RX_ADDR_P1 = 0x0B;
static constexpr uint8_t NRF_REG_TX_ADDR = 0x10;
static constexpr uint8_t NRF_REG_FIFO_STATUS = 0x17;
static constexpr uint8_t NRF_REG_DYNPD = 0x1C;
static constexpr uint8_t NRF_REG_FEATURE = 0x1D;

static constexpr uint8_t NRF_CONFIG_EN_CRC = 0x08;
static constexpr uint8_t NRF_CONFIG_CRCO = 0x04;
static constexpr uint8_t NRF_CONFIG_PWR_UP = 0x02;
static constexpr uint8_t NRF_CONFIG_PRIM_RX = 0x01;
static constexpr uint8_t NRF_STATUS_RX_DR = 0x40;
static constexpr uint8_t NRF_STATUS_TX_DS = 0x20;
static constexpr uint8_t NRF_STATUS_MAX_RT = 0x10;
// STATUS bits 3:1 (RX_P_NO) read 0b111 exactly when the RX FIFO is empty.
static constexpr uint8_t NRF_STATUS_RX_P_NO = 0x0E;

// Pipe 0 holds the inverter's address, only to receive its ACKs while transmitting. Left on while
// listening, it would also ACK what another DTU sends to that inverter.
static constexpr uint8_t NRF_RX_PIPES_TRANSMIT = 0x03;
static constexpr uint8_t NRF_RX_PIPES_LISTEN = 0x02;

static constexpr uint8_t NRF_ADDRESS_WIDTH = 5;
static constexpr uint8_t NRF_MAX_PAYLOAD = 32;

bool Nrf24l01::setup() {
  ce_pin_->setup();
  ce_pin_->digital_write(false);
  spi_setup();

  delay(20);
  detected_status_ = command_(NRF_NOP);
  detected_config_ = read_register_(NRF_REG_CONFIG);
  detected_setup_aw_ = read_register_(NRF_REG_SETUP_AW);
  const uint8_t restore_setup_aw = detected_setup_aw_;
  write_register_(NRF_REG_SETUP_AW, 0x03);
  detected_setup_aw_ = read_register_(NRF_REG_SETUP_AW);
  write_register_(NRF_REG_SETUP_AW, restore_setup_aw);

  if (!plausible_status(detected_status_) || detected_setup_aw_ != 0x03) {
    return false;
  }
  configure_();
  detected_config_ = read_register_(NRF_REG_CONFIG);
  detected_rf_setup_ = read_register_(NRF_REG_RF_SETUP);
  return true;
}

void Nrf24l01::configure_() {
  set_ce_(false);
  write_register_(NRF_REG_CONFIG, NRF_CONFIG_EN_CRC | NRF_CONFIG_CRCO | NRF_CONFIG_PWR_UP);
  write_register_(NRF_REG_EN_AA, 0x3F);
  write_register_(NRF_REG_EN_RXADDR, NRF_RX_PIPES_TRANSMIT);
  write_register_(NRF_REG_SETUP_AW, 0x03);
  write_register_(NRF_REG_SETUP_RETR, 0x3F);
  write_register_(NRF_REG_RF_SETUP, 0x20 | (static_cast<uint8_t>(pa_level_) << 1));
  write_register_(NRF_REG_DYNPD, 0x3F);
  write_register_(NRF_REG_FEATURE, 0x04);
  if ((read_register_(NRF_REG_FEATURE) & 0x04) == 0) {
    const uint8_t activate = 0x73;
    command_(NRF_ACTIVATE, &activate, nullptr, 1);
    write_register_(NRF_REG_FEATURE, 0x04);
    write_register_(NRF_REG_DYNPD, 0x3F);
  }
  command_(NRF_FLUSH_RX);
  command_(NRF_FLUSH_TX);
  clear_status_(NRF_STATUS_RX_DR | NRF_STATUS_TX_DS | NRF_STATUS_MAX_RT);
  delay(5);
}

void Nrf24l01::set_channel(uint8_t channel) {
  write_register_(NRF_REG_RF_CH, channel);
  channel_ = channel;
}

void Nrf24l01::set_tx_address(const uint8_t *address) {
  write_register_(NRF_REG_TX_ADDR, address, NRF_ADDRESS_WIDTH);
  write_register_(NRF_REG_RX_ADDR_P0, address, NRF_ADDRESS_WIDTH);
}

void Nrf24l01::set_rx_address(const uint8_t *address) {
  write_register_(NRF_REG_RX_ADDR_P1, address, NRF_ADDRESS_WIDTH);
}

void Nrf24l01::start_listening(uint8_t channel) {
  command_(NRF_FLUSH_RX);
  clear_status_(NRF_STATUS_RX_DR | NRF_STATUS_TX_DS | NRF_STATUS_MAX_RT);
  set_channel(channel);
  write_register_(NRF_REG_EN_RXADDR, NRF_RX_PIPES_LISTEN);
  set_rx_mode_(true);
  set_ce_(true);
  listening_ = true;
  delayMicroseconds(130);
}

void Nrf24l01::stop_listening() {
  if (!listening_) {
    return;
  }
  listening_ = false;
  set_ce_(false);
  set_rx_mode_(false);
  write_register_(NRF_REG_EN_RXADDR, NRF_RX_PIPES_TRANSMIT);
  delayMicroseconds(130);
}

void Nrf24l01::begin_transmit(const uint8_t *payload, uint8_t len) {
  command_(NRF_FLUSH_TX);
  clear_status_(NRF_STATUS_RX_DR | NRF_STATUS_TX_DS | NRF_STATUS_MAX_RT);
  set_rx_mode_(false);
  command_(NRF_W_TX_PAYLOAD, payload, nullptr, len);
  // Verbose only: the extra register reads cost three SPI transactions per attempt.
  ESP_LOGV(TAG, "TX loaded fifo=0x%02X status=0x%02X config=0x%02X", read_register_(NRF_REG_FIFO_STATUS),
           read_register_(NRF_REG_STATUS), read_register_(NRF_REG_CONFIG));
  set_ce_(true);
}

Nrf24l01::TxResult Nrf24l01::poll_transmit(uint8_t *status) {
  *status = command_(NRF_NOP);
  if ((*status & NRF_STATUS_TX_DS) != 0) {
    set_ce_(false);
    clear_status_(NRF_STATUS_TX_DS);
    return TxResult::ACKED;
  }
  return (*status & NRF_STATUS_MAX_RT) != 0 ? TxResult::MAX_RT : TxResult::PENDING;
}

void Nrf24l01::abort_transmit() {
  set_ce_(false);
  clear_status_(NRF_STATUS_MAX_RT);
  command_(NRF_FLUSH_TX);
}

bool Nrf24l01::packet_available() {
  const uint8_t status = command_(NRF_NOP);
  if ((status & NRF_STATUS_RX_P_NO) != NRF_STATUS_RX_P_NO) {
    return true;
  }
  if ((status & NRF_STATUS_RX_DR) != 0) {
    clear_status_(NRF_STATUS_RX_DR);
  }
  return false;
}

uint8_t Nrf24l01::read_packet(uint8_t *payload) {
  const uint8_t width = get_dynamic_payload_size_();
  if (width == 0 || width > NRF_MAX_PAYLOAD) {
    command_(NRF_FLUSH_RX);
    return 0;
  }
  command_(NRF_R_RX_PAYLOAD, nullptr, payload, width);
  return width;
}

void Nrf24l01::set_rx_mode_(bool enabled) {
  uint8_t config = NRF_CONFIG_EN_CRC | NRF_CONFIG_CRCO | NRF_CONFIG_PWR_UP;
  if (enabled) {
    config |= NRF_CONFIG_PRIM_RX;
  }
  write_register_(NRF_REG_CONFIG, config);
}

void Nrf24l01::set_ce_(bool level) { ce_pin_->digital_write(level); }

void Nrf24l01::clear_status_(uint8_t mask) { write_register_(NRF_REG_STATUS, mask); }

uint8_t Nrf24l01::get_dynamic_payload_size_() {
  uint8_t width = 0;
  command_(NRF_R_RX_PL_WID, nullptr, &width, 1);
  return width;
}

uint8_t Nrf24l01::read_register_(uint8_t reg) {
  uint8_t value = 0xFF;
  read_register_(reg, &value, 1);
  return value;
}

void Nrf24l01::read_register_(uint8_t reg, uint8_t *data, uint8_t len) {
  command_(NRF_R_REGISTER | (reg & 0x1F), nullptr, data, len);
}

void Nrf24l01::write_register_(uint8_t reg, uint8_t value) { write_register_(reg, &value, 1); }

void Nrf24l01::write_register_(uint8_t reg, const uint8_t *data, uint8_t len) {
  command_(NRF_W_REGISTER | (reg & 0x1F), data, nullptr, len);
}

uint8_t Nrf24l01::command_(uint8_t command) { return command_(command, nullptr, nullptr, 0); }

uint8_t Nrf24l01::command_(uint8_t command, const uint8_t *tx, uint8_t *rx, uint8_t len) {
  enable();
  const uint8_t status = transfer_byte(command);
  // No caller passes both: a command either writes its payload or reads one back.
  if (tx != nullptr) {
    write_array(tx, len);
  } else if (rx != nullptr) {
    read_array(rx, len);
  }
  disable();
  return status;
}

bool Nrf24l01::plausible_status(uint8_t status) { return status != 0x00 && status != 0xFF && (status & 0x80) == 0; }

}  // namespace esphome::hoymiles_dtu
