#include "dtu_rf24.h"

#include "esphome/core/helpers.h"
#include "esphome/core/log.h"

namespace esphome::hoymiles_dtu {

static const char *const TAG = "hoymiles_dtu";

static constexpr uint32_t TX_TIMEOUT_MS = 100;
static constexpr uint32_t RX_TIMEOUT_MS = 520;
// Retransmits on successive channels after no ACK, ~6 sweeps of the five channels.
static constexpr uint8_t MAX_TX_ATTEMPTS = 30;
static constexpr uint8_t MAX_RECORD_ATTEMPTS = 4;
// Alternate between the reply channel and its neighbour for this long, then walk all channels.
static constexpr uint32_t RX_INITIAL_PENDULUM_MS = 85;
static constexpr uint32_t RX_CHANNEL_DWELL_MS = 5;

void HoymilesDtuRf24::setup() {
  setup_irq_pin_(gpio::INTERRUPT_FALLING_EDGE);
  if (!irq_attached_()) {
    ESP_LOGW(TAG, "IRQ pin is %s; using high-frequency polling fallback during exchanges",
             irq_pin_ == nullptr ? "not configured" : "not an internal GPIO");
  }

  if (!radio_.setup()) {
    ESP_LOGE(TAG, "nRF24 probe registers: STATUS=0x%02X CONFIG=0x%02X SETUP_AW=0x%02X", radio_.get_detected_status(),
             radio_.get_detected_config(), radio_.get_detected_setup_aw());
    this->mark_failed(LOG_STR("nRF24 radio probe failed"));
    return;
  }
  uint8_t dtu_address[5];
  hm_radio_id_to_address(hm_radio_id_from_serial(dtu_serial_), dtu_address);
  radio_.set_rx_address(dtu_address);
  ESP_LOGCONFIG(TAG, "nRF24 radio ready, DTU serial 0x%08X", static_cast<unsigned>(dtu_serial_));
}

void HoymilesDtuRf24::dump_config() {
  ESP_LOGCONFIG(TAG, "Hoymiles DTU (HM / nRF24L01+):");
  LOG_PIN("  CS Pin: ", radio_.get_cs_pin());
  LOG_PIN("  CE Pin: ", radio_.get_ce_pin());
  LOG_PIN("  IRQ Pin: ", this->irq_pin_);
  ESP_LOGCONFIG(TAG, "  IRQ mode: %s", irq_attached_() ? "falling-edge interrupt" : "high-frequency polling fallback");
  ESP_LOGCONFIG(TAG, "  STATUS=0x%02X CONFIG=0x%02X SETUP_AW=0x%02X RF_SETUP=0x%02X", radio_.get_detected_status(),
                radio_.get_detected_config(), radio_.get_detected_setup_aw(), radio_.get_detected_rf_setup());
  log_dtu_config_("nRF24");
}

void HoymilesDtuRf24::begin_exchange(ExchangeKind kind, HoymilesDtuInverter *inverter) {
  HoymilesDtuBase::begin_exchange(kind, inverter);
  tx_status_ = 0;
  hm_radio_id_to_address(inverter->get_radio_id(), inverter_address_);
  radio_.set_tx_address(inverter_address_);
}

// Each attempt moves to the next channel, the cold-start equivalent of Ahoy's channel-quality pick.
void HoymilesDtuRf24::transmit_request(uint32_t now) {
  tx_channel_index_ = (tx_channel_index_ + 1) % 5;

  request_started_ms_ = now;
  radio_.stop_listening();
  radio_.set_channel(HM_RF_CHANNELS[tx_channel_index_]);

#ifdef ESPHOME_LOG_HAS_DEBUG
  if (tx_attempt_ == 0) {
    char addr_buf[format_hex_pretty_size(sizeof(inverter_address_))];
    char hex_buf[format_hex_pretty_size(sizeof(request_))];
    ESP_LOGD(TAG, "TX request inverter=%012llX ch=%u addr=%s len=%u data=%s", active_inverter_->get_serial(),
             HM_RF_CHANNELS[tx_channel_index_],
             format_hex_pretty_to(addr_buf, inverter_address_, sizeof(inverter_address_)), request_len_,
             format_hex_pretty_to(hex_buf, request_, request_len_));
  }
#endif

  tx_result_ = "no ack";
  radio_.begin_transmit(request_, request_len_);
  request_state_ = RequestState::TX_WAIT;
}

void HoymilesDtuRf24::poll_tx(uint32_t now) {
  uint8_t status = 0;
  const Nrf24l01::TxResult result = radio_.poll_transmit(&status);
  if (result == Nrf24l01::TxResult::ACKED) {
    tx_status_ = status;
    tx_result_ = "TX_DS";
    ESP_LOGD(TAG, "TX_DS ch=%u attempt=%u", HM_RF_CHANNELS[tx_channel_index_], tx_attempt_);
    begin_rx_window_(now);
    return;
  }

  const bool max_rt = result == Nrf24l01::TxResult::MAX_RT;
  const bool timed_out = now - request_started_ms_ > TX_TIMEOUT_MS;
  if (max_rt || timed_out) {
    radio_.abort_transmit();
    tx_status_ = status;
    tx_result_ = max_rt ? "MAX_RT" : "timeout";
    if (++tx_attempt_ < MAX_TX_ATTEMPTS) {
      transmit_request(now);
    } else {
      finish_request_(false, "no ack", now);
    }
  }
}

void HoymilesDtuRf24::begin_rx_window_(uint32_t now) {
  rx_started_ms_ = now;
  last_channel_switch_ms_ = now;
  current_rx_channel_index_ = rx_start_channel_index_();
  rx_pendular_ = false;
  radio_.start_listening(HM_RF_CHANNELS[current_rx_channel_index_]);
  request_state_ = RequestState::RX_ACTIVE;
}

void HoymilesDtuRf24::poll_rx(uint32_t now) {
  read_available_packets_();

  if (exchange_kind_ == ExchangeKind::DEV_CONTROL) {
    // A single confirmation frame: no hopping, no re-request.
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
  if (record_error_ != nullptr) {
    finish_request_(false, record_error_, now);
    return;
  }
  if (now - rx_started_ms_ >= RX_TIMEOUT_MS) {
    if (record_retry_due_(MAX_RECORD_ATTEMPTS)) {
      tx_attempt_ = 0;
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
  radio_.set_channel(HM_RF_CHANNELS[current_rx_channel_index_]);
  last_channel_switch_ms_ = now;
}

void HoymilesDtuRf24::read_available_packets_() {
  while (radio_.packet_available()) {
    uint8_t packet[HM_MAX_PACKET_SIZE];
    const uint8_t len = radio_.read_packet(packet);
    if (len == 0) {
      break;
    }
    ESP_LOGD_HEX(TAG, packet, len, sizeof(packet), "RX ch=%u len=%u data=%s", radio_.get_channel(), len);
    ingest_packet_(packet, len);
  }
}

void HoymilesDtuRf24::log_exchange_summary(bool success, const char *error, uint32_t now) {
  const uint8_t tx_channel = HM_RF_CHANNELS[tx_channel_index_];
  const uint32_t duration_ms = now - request_started_ms_;
  const uint8_t rx_channel = HM_RF_CHANNELS[rx_start_channel_index_()];
  const uint64_t serial = active_inverter_->get_serial();
  if (success) {
    ESP_LOGD(TAG,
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

}  // namespace esphome::hoymiles_dtu
