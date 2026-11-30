#include "dtu_rf24.h"

#include "esphome/core/helpers.h"
#include "esphome/core/log.h"

namespace esphome::hoymiles_dtu {

static const char *const TAG = "hoymiles_dtu";

static constexpr uint32_t TX_TIMEOUT_MS = 100;
static constexpr uint32_t RX_TIMEOUT_MS = 520;
// Acquisition burst: on no-ACK we retransmit immediately on the next channel (non-blocking, one
// attempt per loop iteration) up to this many times before giving up for this poll. ~MAX/5 full
// channel sweeps; with a tight update_interval this approximates Ahoy's steady retransmit cadence.
static constexpr uint8_t MAX_TX_ATTEMPTS = 30;
// On a partial record (link is up, some fragments missing), re-request the whole record this many
// times before failing the exchange. Each re-request keeps already-received fragments.
static constexpr uint8_t MAX_RECORD_ATTEMPTS = 4;
// RX channel pendulum: alternate between the expected reply channel and its neighbour for this long,
// then walk the channels, staying at least RX_CHANNEL_DWELL_MS on each.
static constexpr uint32_t RX_INITIAL_PENDULUM_MS = 85;
static constexpr uint32_t RX_CHANNEL_DWELL_MS = 5;

void HoymilesDtuRf24::setup() {
  if (irq_pin_ != nullptr) {
    irq_pin_->setup();
    irq_pin_->attach_interrupt(&HoymilesDtuRf24::irq_handler, this, gpio::INTERRUPT_FALLING_EDGE);
  } else if (irq_pin_base_ != nullptr) {
    irq_pin_base_->setup();
    ESP_LOGW(TAG, "IRQ pin is not an internal GPIO; using high-frequency polling fallback during exchanges");
  } else {
    ESP_LOGW(TAG, "IRQ pin is not configured; using high-frequency polling fallback during exchanges");
  }

  if (!radio_.setup()) {
    ESP_LOGE(TAG, "nRF24 probe registers: STATUS=0x%02X CONFIG=0x%02X SETUP_AW=0x%02X", radio_.get_detected_status(),
             radio_.get_detected_config(), radio_.get_detected_setup_aw());
    this->mark_failed(LOG_STR("nRF24 radio probe failed"));
    return;
  }
  ESP_LOGCONFIG(TAG, "nRF24 radio ready, DTU serial 0x%08X", static_cast<unsigned>(dtu_serial_));
}

void HoymilesDtuRf24::dump_config() {
  ESP_LOGCONFIG(TAG, "Hoymiles DTU (HM / nRF24L01+):");
  LOG_PIN("  CS Pin: ", radio_.get_cs_pin());
  LOG_PIN("  CE Pin: ", radio_.get_ce_pin());
  LOG_PIN("  IRQ Pin: ", this->irq_pin_base_);
  ESP_LOGCONFIG(TAG, "  IRQ mode: %s",
                irq_pin_ != nullptr ? "falling-edge interrupt" : "high-frequency polling fallback");
  ESP_LOGCONFIG(TAG, "  STATUS=0x%02X CONFIG=0x%02X SETUP_AW=0x%02X RF_SETUP=0x%02X", radio_.get_detected_status(),
                radio_.get_detected_config(), radio_.get_detected_setup_aw(), radio_.get_detected_rf_setup());
  log_dtu_config_("nRF24");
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
  radio_.set_tx_address(inverter_address);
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
  radio_.stop_listening();
  radio_.set_channel(HM_RF_CHANNELS[tx_channel_index_]);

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
  radio_.begin_transmit(request_, request_len_);
  request_state_ = RequestState::TX_WAIT;
}

void HoymilesDtuRf24::poll_tx(uint32_t now) {
  uint8_t status = 0;
  const Nrf24l01::TxResult result = radio_.poll_transmit(&status);
  if (result == Nrf24l01::TxResult::ACKED) {
    // ACK from the inverter: it received the request and will stream data frames. Listen now.
    tx_status_ = status;
    tx_result_ = "TX_DS";
    ESP_LOGD(TAG, "TX_DS ch=%u attempt=%u", HM_RF_CHANNELS[tx_channel_index_], tx_attempt_);
    begin_rx_window_(now);
    return;
  }

  const bool max_rt = result == Nrf24l01::TxResult::MAX_RT;
  const bool timed_out = now - request_started_ms_ > TX_TIMEOUT_MS;
  if (max_rt || timed_out) {
    // No ACK on this channel. Ahoy-style acquisition: immediately retransmit on the next channel
    // rather than waiting a whole poll interval, so we sweep the inverter's listen window fast.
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
  uint8_t dtu_address[5];
  hm_radio_id_to_address(hm_radio_id_from_serial(dtu_serial_), dtu_address);
  radio_.start_listening(HM_RF_CHANNELS[current_rx_channel_index_], dtu_address);
  request_state_ = RequestState::RX_ACTIVE;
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
  radio_.set_channel(HM_RF_CHANNELS[current_rx_channel_index_]);
  last_channel_switch_ms_ = now;
}

// Drain the RX FIFO into ingest_packet_, then clear RX_DR (also when it was raised with the FIFO
// already empty, so the IRQ line is released). Costs one STATUS read when nothing arrived.
void HoymilesDtuRf24::read_available_packets_() {
  bool available = radio_.packet_available();
  if (!available && !radio_.rx_flag_raised()) {
    return;
  }
  while (available) {
    uint8_t packet[HM_MAX_PACKET_SIZE];
    const uint8_t len = radio_.read_packet(packet);
    if (len == 0) {
      break;
    }
#ifdef ESPHOME_LOG_HAS_DEBUG
    char hex_buf[format_hex_pretty_size(HM_MAX_PACKET_SIZE)];
    ESP_LOGD(TAG, "RX ch=%u len=%u data=%s", radio_.get_channel(), len,
             format_hex_pretty_to(hex_buf, packet, len, '.'));
#endif
    ingest_packet_(packet, len);
    available = radio_.packet_available();
  }
  radio_.clear_rx_flag();
}

void HoymilesDtuRf24::log_exchange_summary(bool success, const char *error, uint32_t now) {
  const uint8_t tx_channel = HM_RF_CHANNELS[tx_channel_index_];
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

}  // namespace esphome::hoymiles_dtu
