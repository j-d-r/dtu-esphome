#include "dtu_rf24.h"

#include "esphome/core/helpers.h"
#include "esphome/core/log.h"

#include <cstdio>

namespace esphome::hoymiles_dtu {

static const char *const TAG = "hoymiles_dtu";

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

static constexpr uint32_t TX_TIMEOUT_MS = 100;
static constexpr uint32_t RX_TIMEOUT_MS = 520;
static constexpr uint32_t RX_INITIAL_PENDULUM_MS = 85;
static constexpr uint32_t RX_CHANNEL_DWELL_MS = 5;
// Acquisition burst: on no-ACK we retransmit immediately on the next channel (non-blocking, one
// attempt per loop iteration) up to this many times before giving up for this poll. ~MAX/5 full
// channel sweeps; with a tight update_interval this approximates Ahoy's steady retransmit cadence.
static constexpr uint8_t MAX_TX_ATTEMPTS = 30;
// On a partial record (link is up, some fragments missing), re-request the whole record this many
// times before failing the exchange. Each re-request keeps already-received fragments.
static constexpr uint8_t MAX_RECORD_ATTEMPTS = 4;

void HoymilesDtuRf24::setup() {
  ce_pin_->setup();
  ce_pin_->digital_write(false);
  if (irq_pin_ != nullptr) {
    irq_pin_->setup();
    irq_pin_->attach_interrupt(&HoymilesDtuRf24::irq_handler, this, gpio::INTERRUPT_FALLING_EDGE);
  } else if (irq_pin_base_ != nullptr) {
    irq_pin_base_->setup();
    ESP_LOGW(TAG, "IRQ pin is not an internal GPIO; using high-frequency polling fallback during exchanges");
  } else {
    ESP_LOGW(TAG, "IRQ pin is not configured; using high-frequency polling fallback during exchanges");
  }

  spi_setup();
  dtu_serial_ = hm_generate_dtu_serial();
  if (!setup_radio_()) {
    ESP_LOGE(TAG, "nRF24 probe registers: STATUS=0x%02X CONFIG=0x%02X SETUP_AW=0x%02X", detected_status_,
             detected_config_, detected_setup_aw_);
    this->mark_failed(LOG_STR("nRF24 radio probe failed"));
    return;
  }
  ESP_LOGCONFIG(TAG, "nRF24 radio ready, DTU serial 0x%08X", static_cast<unsigned>(dtu_serial_));
}

void HoymilesDtuRf24::dump_config() {
  ESP_LOGCONFIG(TAG, "Hoymiles DTU:");
  LOG_PIN("  CS Pin: ", this->cs_);
  LOG_PIN("  CE Pin: ", this->ce_pin_);
  LOG_PIN("  IRQ Pin: ", this->irq_pin_base_);
  ESP_LOGCONFIG(TAG, "  IRQ mode: %s",
                irq_pin_ != nullptr ? "falling-edge interrupt" : "high-frequency polling fallback");
  ESP_LOGCONFIG(TAG, "  Radio: %s", this->is_failed() ? "not connected" : "nRF24 connected");
  ESP_LOGCONFIG(TAG, "  STATUS=0x%02X CONFIG=0x%02X SETUP_AW=0x%02X RF_SETUP=0x%02X", detected_status_,
                detected_config_, detected_setup_aw_, detected_rf_setup_);
  log_dtu_config_();
}

bool HoymilesDtuRf24::setup_radio_() {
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
  configure_radio_();
  detected_config_ = read_register_(NRF_REG_CONFIG);
  detected_rf_setup_ = read_register_(NRF_REG_RF_SETUP);
  return true;
}

void HoymilesDtuRf24::configure_radio_() {
  set_ce_(false);
  write_register_(NRF_REG_CONFIG, NRF_CONFIG_EN_CRC | NRF_CONFIG_CRCO | NRF_CONFIG_PWR_UP);
  write_register_(NRF_REG_EN_AA, 0x3F);
  write_register_(NRF_REG_EN_RXADDR, 0x03);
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

// The nRF IRQ only wakes the loop promptly; poll_tx/poll_rx read STATUS directly, so there is no
// per-IRQ state to keep.
void IRAM_ATTR HoymilesDtuRf24::irq_handler(HoymilesDtuRf24 *arg) { arg->enable_loop_soon_any_context(); }

void HoymilesDtuRf24::begin_exchange(ExchangeKind kind, HoymilesDtuInverter *inverter) {
  HoymilesDtuBase::begin_exchange(kind, inverter);
  tx_status_ = 0;
  // The inverter TX/ACK address is stable for the whole exchange; program it once.
  uint8_t inverter_address[5];
  hm_radio_id_to_address(inverter->get_radio_id(), inverter_address);
  write_register_(NRF_REG_TX_ADDR, inverter_address, sizeof(inverter_address));
  write_register_(NRF_REG_RX_ADDR_P0, inverter_address, sizeof(inverter_address));
}

// Build and transmit one acquisition request. Called for the first attempt and for each
// burst retransmit. Mirrors Ahoy's acquisition: advance the TX channel each attempt (cold-start
// equivalent of its per-channel quality heuristic), transmit with auto-ack, and wait for the IRQ.
// The request payload is built once per exchange (start_request_/start_power_limit_request_ in the base) and
// reused for every retransmit in the burst, same as Ahoy keeps one payload for a whole burst.
void HoymilesDtuRf24::transmit_request(uint32_t now) {
  // Round-robin {3,23,40,61,75}. The RX reply lands rxOffset=3 indices away (rx_start_channel_index_).
  tx_channel_index_ = (tx_channel_index_ + 1) % 5;

  request_started_ms_ = now;
  stop_listening_();
  set_channel_(HM_RF_CHANNELS[tx_channel_index_]);

#ifdef ESPHOME_LOG_HAS_DEBUG
  if (tx_attempt_ == 0) {
    uint8_t inverter_address[5];
    hm_radio_id_to_address(active_inverter_->get_radio_id(), inverter_address);
    char addr_buf[format_hex_pretty_size(sizeof(inverter_address))];
    char hex_buf[format_hex_pretty_size(sizeof(request_))];
    ESP_LOGD(TAG, "TX request inverter=%012llX ch=%u addr=%s len=%u data=%s", active_inverter_->get_serial(),
             HM_RF_CHANNELS[tx_channel_index_],
             format_hex_pretty_to(addr_buf, inverter_address, sizeof(inverter_address), '.'), request_len_,
             format_hex_pretty_to(hex_buf, request_, request_len_, '.'));
  }
#endif

  tx_result_ = "no ack";
  tx_payload_(request_, request_len_);
  request_state_ = RequestState::TX_WAIT;
}

void HoymilesDtuRf24::poll_tx(uint32_t now) {
  const uint8_t status = command_(NRF_NOP);
  if ((status & NRF_STATUS_TX_DS) != 0) {
    // ACK from the inverter: it received the request and will stream data frames. Listen now.
    set_ce_(false);
    tx_status_ = status;
    tx_result_ = "TX_DS";
    clear_status_(NRF_STATUS_TX_DS);
    ESP_LOGD(TAG, "TX_DS ch=%u attempt=%u", HM_RF_CHANNELS[tx_channel_index_], tx_attempt_);
    begin_rx_window_(now);
    return;
  }

  const bool max_rt = (status & NRF_STATUS_MAX_RT) != 0;
  const bool timed_out = now - request_started_ms_ > TX_TIMEOUT_MS;
  if (max_rt || timed_out) {
    // No ACK on this channel. Ahoy-style acquisition: immediately retransmit on the next channel
    // rather than waiting a whole poll interval, so we sweep the inverter's listen window fast.
    set_ce_(false);
    tx_status_ = status;
    tx_result_ = max_rt ? "MAX_RT" : "timeout";
    clear_status_(NRF_STATUS_MAX_RT);
    command_(NRF_FLUSH_TX);
    if (++tx_attempt_ < MAX_TX_ATTEMPTS) {
      transmit_request(now);
    } else {
      finish_request_(false, "no ack", now);
    }
  }
}

void HoymilesDtuRf24::poll_rx(uint32_t now) {
  read_available_packets_();

  if (exchange_kind_ == ExchangeKind::DEV_CONTROL) {
    // Single confirmation frame (0xD1): no re-request, no channel hopping — just wait out the
    // window on the parked channel (begin_rx_window_ already put us on tx_channel+3).
    if (dev_ctrl_confirmed_) {
      finish_request_(true, "", now);
      return;
    }
    if (now - rx_started_ms_ >= RX_TIMEOUT_MS) {
      finish_request_(false, dev_ctrl_failure_reason_(), now);
    }
    return;
  }

  if (process_response_(now)) {
    finish_request_(true, "", now);
    return;
  }
  if (now - rx_started_ms_ >= RX_TIMEOUT_MS) {
    // Partial record: the inverter is answering but we missed fragment(s), or the record failed its
    // CRC16. Re-request the whole record (keeping fragments we already have — read_available_packets_
    // dedups by id) up to a small budget, instead of giving up. Mirrors Ahoy's missing-fragment
    // retransmit.
    if (record_needs_retry_() && ++record_attempt_ <= MAX_RECORD_ATTEMPTS) {
      ESP_LOGD(TAG, "Incomplete record %u/%u - re-requesting (attempt %u)", frame_count_, expected_frames_,
               record_attempt_);
      tx_attempt_ = 0;  // give the re-request a fresh acquisition burst
      transmit_request(now);
      return;
    }
    finish_request_(false, record_failure_reason_(), now);
    return;
  }

  if (now - last_channel_switch_ms_ < RX_CHANNEL_DWELL_MS) {
    return;
  }

  if (now - rx_started_ms_ > RX_INITIAL_PENDULUM_MS) {
    current_rx_channel_index_ = (current_rx_channel_index_ + 4) % 5;
  } else {
    rx_pendular_ = !rx_pendular_;
    current_rx_channel_index_ = (rx_start_channel_index_() + (rx_pendular_ ? 4 : 0)) % 5;
  }
  set_channel_(HM_RF_CHANNELS[current_rx_channel_index_]);
  last_channel_switch_ms_ = now;
}

void HoymilesDtuRf24::log_exchange_summary(bool success, const char *error, uint32_t now) {
  const uint8_t tx_channel = HM_RF_CHANNELS[tx_channel_index_];
  if (exchange_kind_ == ExchangeKind::DEV_CONTROL) {
    ESP_LOGI(TAG, "Power limit %u%% (%s): TX_DS on ch=%u -> %s", power_limit_percent_,
             power_limit_persistent_ ? "persistent" : "non-persistent", tx_channel, dev_ctrl_outcome_(success));
    return;
  }

  const uint32_t duration_ms = now - request_started_ms_;
  const uint8_t rx_channel = HM_RF_CHANNELS[rx_start_channel_index_()];
  const uint64_t serial = active_inverter_->get_serial();
  if (success) {
    ESP_LOGI(TAG,
             "Exchange %012llX complete: tx_ch=%u tx=%s rx_start=%u packets=%u accepted=%u invalid=%u "
             "duplicate=%u duration=%ums",
             serial, tx_channel, tx_result_, rx_channel, rx_packet_count_, frame_count_, invalid_frame_count_,
             duplicate_frame_count_, static_cast<unsigned>(duration_ms));
  } else {
    ESP_LOGW(TAG,
             "Exchange %012llX failed: reason=%s tx_ch=%u tx=%s status=0x%02X rx_start=%u packets=%u accepted=%u "
             "invalid=%u duplicate=%u duration=%ums",
             serial, error, tx_channel, tx_result_, tx_status_, rx_channel, rx_packet_count_, frame_count_,
             invalid_frame_count_, duplicate_frame_count_, static_cast<unsigned>(duration_ms));
  }
}

// Drain the RX FIFO into ingest_packet_, then clear RX_DR. Costs one STATUS read when nothing arrived.
void HoymilesDtuRf24::read_available_packets_() {
  uint8_t status = command_(NRF_NOP);
  if ((status & NRF_STATUS_RX_DR) == 0 && (status & NRF_STATUS_RX_P_NO) == NRF_STATUS_RX_P_NO) {
    return;
  }
  while ((status & NRF_STATUS_RX_P_NO) != NRF_STATUS_RX_P_NO) {
    uint8_t packet[HM_MAX_PACKET_SIZE];
    uint8_t len = 0;
    if (!rx_payload_(packet, &len)) {
      break;
    }
#ifdef ESPHOME_LOG_HAS_DEBUG
    char hex_buf[format_hex_pretty_size(HM_MAX_PACKET_SIZE)];
    ESP_LOGD(TAG, "RX payload ch=%u len=%u data=%s", read_register_(NRF_REG_RF_CH), len,
             format_hex_pretty_to(hex_buf, packet, len, '.'));
#endif
    ingest_packet_(packet, len);
    status = command_(NRF_NOP);
  }
  clear_status_(NRF_STATUS_RX_DR);
}

void HoymilesDtuRf24::begin_rx_window_(uint32_t now) {
  rx_started_ms_ = now;
  last_channel_switch_ms_ = now;
  current_rx_channel_index_ = rx_start_channel_index_();
  rx_pendular_ = false;
  start_listening_(HM_RF_CHANNELS[current_rx_channel_index_]);
  request_state_ = RequestState::RX_ACTIVE;
}

void HoymilesDtuRf24::start_listening_(uint8_t channel) {
  command_(NRF_FLUSH_RX);
  clear_status_(NRF_STATUS_RX_DR | NRF_STATUS_TX_DS | NRF_STATUS_MAX_RT);
  set_channel_(channel);
  uint8_t dtu_address[5];
  hm_radio_id_to_address(hm_radio_id_from_serial(dtu_serial_), dtu_address);
  write_register_(NRF_REG_RX_ADDR_P1, dtu_address, sizeof(dtu_address));
  set_rx_mode_(true);
  set_ce_(true);
  delayMicroseconds(130);
}

void HoymilesDtuRf24::stop_listening_() {
  set_ce_(false);
  set_rx_mode_(false);
  delayMicroseconds(130);
}

void HoymilesDtuRf24::set_channel_(uint8_t channel) { write_register_(NRF_REG_RF_CH, channel); }

void HoymilesDtuRf24::set_rx_mode_(bool enabled) {
  uint8_t config = NRF_CONFIG_EN_CRC | NRF_CONFIG_CRCO | NRF_CONFIG_PWR_UP;
  if (enabled) {
    config |= NRF_CONFIG_PRIM_RX;
  }
  write_register_(NRF_REG_CONFIG, config);
}

void HoymilesDtuRf24::set_ce_(bool level) { ce_pin_->digital_write(level); }

void HoymilesDtuRf24::clear_status_(uint8_t mask) { write_register_(NRF_REG_STATUS, mask); }

void HoymilesDtuRf24::tx_payload_(const uint8_t *payload, uint8_t len) {
  command_(NRF_FLUSH_TX);
  clear_status_(NRF_STATUS_RX_DR | NRF_STATUS_TX_DS | NRF_STATUS_MAX_RT);
  set_rx_mode_(false);
  command_(NRF_W_TX_PAYLOAD, payload, nullptr, len);
  ESP_LOGD(TAG, "TX loaded fifo=0x%02X status=0x%02X config=0x%02X", read_register_(NRF_REG_FIFO_STATUS),
           read_register_(NRF_REG_STATUS), read_register_(NRF_REG_CONFIG));
  set_ce_(true);
}

bool HoymilesDtuRf24::rx_payload_(uint8_t *payload, uint8_t *len) {
  const uint8_t width = get_dynamic_payload_size_();
  if (width == 0 || width > 32) {
    command_(NRF_FLUSH_RX);
    return false;
  }
  command_(NRF_R_RX_PAYLOAD, nullptr, payload, width);
  *len = width;
  return true;
}

uint8_t HoymilesDtuRf24::get_dynamic_payload_size_() {
  uint8_t width = 0;
  command_(NRF_R_RX_PL_WID, nullptr, &width, 1);
  return width;
}

uint8_t HoymilesDtuRf24::read_register_(uint8_t reg) {
  uint8_t value = 0xFF;
  read_register_(reg, &value, 1);
  return value;
}

void HoymilesDtuRf24::read_register_(uint8_t reg, uint8_t *data, uint8_t len) {
  command_(NRF_R_REGISTER | (reg & 0x1F), nullptr, data, len);
}

void HoymilesDtuRf24::write_register_(uint8_t reg, uint8_t value) { write_register_(reg, &value, 1); }

void HoymilesDtuRf24::write_register_(uint8_t reg, const uint8_t *data, uint8_t len) {
  command_(NRF_W_REGISTER | (reg & 0x1F), data, nullptr, len);
}

uint8_t HoymilesDtuRf24::command_(uint8_t command) { return command_(command, nullptr, nullptr, 0); }

uint8_t HoymilesDtuRf24::command_(uint8_t command, const uint8_t *tx, uint8_t *rx, uint8_t len) {
  enable();
  const uint8_t status = transfer_byte(command);
  for (uint8_t i = 0; i < len; i++) {
    const uint8_t tx_byte = tx == nullptr ? NRF_NOP : tx[i];
    const uint8_t rx_byte = transfer_byte(tx_byte);
    if (rx != nullptr) {
      rx[i] = rx_byte;
    }
  }
  disable();
  return status;
}

bool HoymilesDtuRf24::plausible_status(uint8_t status) {
  return status != 0x00 && status != 0xFF && (status & 0x80) == 0;
}

}  // namespace esphome::hoymiles_dtu
