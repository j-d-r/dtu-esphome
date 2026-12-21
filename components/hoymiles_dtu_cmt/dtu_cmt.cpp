#include "dtu_cmt.h"

#include "esphome/core/helpers.h"
#include "esphome/core/log.h"

namespace esphome::hoymiles_dtu {

static const char *const TAG = "hoymiles_dtu";

// A packet takes ~30 ms on air at 20 kbps.
static constexpr uint32_t TX_TIMEOUT_MS = 150;
// Ahoy's budget for the longest HMS record (five fragments) is ~450 ms.
static constexpr uint32_t RX_TIMEOUT_MS = 700;
static constexpr uint8_t MAX_TX_ATTEMPTS = 3;
static constexpr uint8_t MAX_RECORD_ATTEMPTS = 2;

void HoymilesDtuCmt::setup() {
  const uint32_t work_frequency = frequency_hz_ != 0 ? frequency_hz_ : Cmt2300a::work_frequency_hz(region_);
  work_channel_ = Cmt2300a::channel_from_frequency(region_, work_frequency);
  boot_channel_ = Cmt2300a::channel_from_frequency(region_, Cmt2300a::boot_frequency_hz(region_));
  if (work_channel_ == 0xFF || boot_channel_ == 0xFF) {
    ESP_LOGE(TAG, "%.2f MHz is not a valid channel for this region", work_frequency / 1e6f);
    this->mark_failed(LOG_STR("Frequency outside the region's band"));
    return;
  }

  // CMT2300A GPIO3 (INT2 = packet received).
  setup_irq_pin_(gpio::INTERRUPT_RISING_EDGE);
  if (irq_pin_ != nullptr && !irq_attached_()) {
    ESP_LOGW(TAG, "IRQ pin is not an internal GPIO; polling the chip's interrupt flags instead");
  }

  if (!this->setup_check(radio_.setup(), LOG_STR("CMT2300A radio probe failed"))) {
    return;
  }
  radio_.set_channel(work_channel_);
  ESP_LOGCONFIG(TAG, "CMT2300A radio ready on %.2f MHz, DTU serial 0x%08X", radio_.frequency_hz(work_channel_) / 1e6f,
                static_cast<unsigned>(dtu_serial_));
}

void HoymilesDtuCmt::dump_config() {
  ESP_LOGCONFIG(TAG, "Hoymiles DTU (HMS / CMT2300A):");
  LOG_PIN("  SCLK Pin: ", radio_.get_sclk_pin());
  LOG_PIN("  SDIO Pin: ", radio_.get_sdio_pin());
  LOG_PIN("  CSB Pin: ", radio_.get_csb_pin());
  LOG_PIN("  FCSB Pin: ", radio_.get_fcsb_pin());
  LOG_PIN("  IRQ Pin: ", this->irq_pin_);
  ESP_LOGCONFIG(TAG, "  SPI transport: %s",
                radio_.using_hardware_spi() ? "hardware (3-wire half-duplex)" : "bit-banged");
  ESP_LOGCONFIG(TAG, "  IRQ mode: %s",
                irq_attached_() ? "rising-edge interrupt (GPIO3/INT2)" : "interrupt-flag polling");
  const char *region = region_ == HM_REGION_EU
                           ? "EU (860 MHz band)"
                           : (region_ == HM_REGION_US ? "US (900 MHz band)" : "Brazil (900 MHz band)");
  ESP_LOGCONFIG(TAG, "  Region: %s", region);
  ESP_LOGCONFIG(TAG, "  Frequency: %.2f MHz (channel %u), inverter boot frequency %.2f MHz (channel %u)",
                radio_.frequency_hz(work_channel_) / 1e6f, work_channel_, radio_.frequency_hz(boot_channel_) / 1e6f,
                boot_channel_);
  log_dtu_config_("CMT2300A");
}

void HoymilesDtuCmt::transmit_first_request(uint32_t now) {
  // An offline inverter may have fallen back to its boot frequency.
  if (active_inverter_->get_status() == OFFLINE) {
    transmit_channel_change_(now);
  } else {
    transmit_request(now);
  }
}

void HoymilesDtuCmt::transmit_channel_change_(uint32_t now) {
  uint8_t packet[32];
  const uint8_t len = hm_build_channel_change_request(active_inverter_->get_radio_id(), dtu_serial_, region_,
                                                      work_channel_, packet, sizeof(packet));
  if (len == 0) {
    transmit_request(now);
    return;
  }
  tx_step_ = TxStep::CHANNEL_CHANGE;
  request_started_ms_ = now;
  radio_.set_channel(boot_channel_);
  ESP_LOGD_HEX(TAG, packet, len, sizeof(packet),
               "TX channel-change inverter=%012llX -> channel %u (%.2f MHz) on %.2f MHz data=%s",
               active_inverter_->get_serial(), work_channel_, radio_.frequency_hz(work_channel_) / 1e6f,
               radio_.frequency_hz(boot_channel_) / 1e6f);
  if (radio_.begin_transmit(packet, len)) {
    request_state_ = RequestState::TX_WAIT;
  } else {
    transmit_request(now);
  }
}

void HoymilesDtuCmt::transmit_request(uint32_t now) {
  tx_step_ = TxStep::REQUEST;
  request_started_ms_ = now;
  tx_result_ = "not sent";
  radio_.set_channel(work_channel_);
  ESP_LOGD_HEX(TAG, request_, request_len_, sizeof(request_),
               "TX request inverter=%012llX %.2f MHz attempt=%u len=%u data=%s", active_inverter_->get_serial(),
               radio_.frequency_hz(work_channel_) / 1e6f, tx_attempt_, request_len_);
  if (radio_.begin_transmit(request_, request_len_)) {
    request_state_ = RequestState::TX_WAIT;
  } else {
    finish_request_(false, "transmit failed", now);
  }
}

void HoymilesDtuCmt::poll_tx(uint32_t now) {
  const bool done = radio_.transmit_done();
  if (!done && now - request_started_ms_ <= TX_TIMEOUT_MS) {
    return;
  }
  radio_.sleep();
  tx_result_ = done ? "TX_DONE" : "tx timeout";
  if (!done) {
    ESP_LOGW(TAG, "CMT2300A did not report TX done within %ums", static_cast<unsigned>(TX_TIMEOUT_MS));
  }
  if (tx_step_ == TxStep::CHANNEL_CHANGE) {
    // Nothing answers a channel change.
    transmit_request(now);
    return;
  }
  if (!done) {
    finish_request_(false, "tx timeout", now);
    return;
  }
  begin_rx_window_(now);
}

void HoymilesDtuCmt::begin_rx_window_(uint32_t now) {
  rx_started_ms_ = now;
  if (!radio_.start_listening()) {
    finish_request_(false, "receive mode failed", now);
    return;
  }
  request_state_ = RequestState::RX_ACTIVE;
}

void HoymilesDtuCmt::poll_rx(uint32_t now) {
  read_available_packets_();

  if (exchange_kind_ == ExchangeKind::DEV_CONTROL) {
    if (dev_ctrl_confirmed_) {
      finish_request_(true, "", now);
      return;
    }
    if (now - rx_started_ms_ >= RX_TIMEOUT_MS) {
      // Without a link-layer ACK, silence may mean a lost request. A rejection is final.
      if (!dev_ctrl_got_response_ && ++tx_attempt_ < MAX_TX_ATTEMPTS) {
        transmit_channel_change_(now);
        return;
      }
      finish_request_(false, dev_ctrl_failure_reason_(), now);
    }
    return;
  }

  if (process_response_(now)) {
    active_inverter_->publish_signal_strength(last_rssi_dbm_);
    finish_request_(true, "", now);
    return;
  }
  if (record_error_ != nullptr) {
    finish_request_(false, record_error_, now);
    return;
  }
  if (now - rx_started_ms_ < RX_TIMEOUT_MS) {
    return;
  }

  if (record_retry_due_(MAX_RECORD_ATTEMPTS)) {
    transmit_request(now);
    return;
  }
  if (frame_count_ == 0 && ++tx_attempt_ < MAX_TX_ATTEMPTS) {
    // The inverter may be back on its boot frequency whatever its status says (lost channel change,
    // restart), so move it again first, as Ahoy does.
    transmit_channel_change_(now);
    return;
  }
  finish_request_(false, record_failure_reason_(), now);
}

void HoymilesDtuCmt::read_available_packets_() {
  while (radio_.packet_available()) {
    uint8_t packet[CMT_MAX_PACKET_LEN];
    const int8_t rssi = radio_.rssi_dbm();
    const uint8_t len = radio_.read_packet(packet);
    if (len == 0) {
      break;
    }
    ESP_LOGD_HEX(TAG, packet, len, sizeof(packet), "RX %.2f MHz %d dBm len=%u data=%s",
                 radio_.frequency_hz(radio_.get_channel()) / 1e6f, rssi, len);
    if (!hm_packet_addressed_to_dtu(packet, len, dtu_serial_)) {
      continue;
    }
    last_rssi_dbm_ = rssi;
    ingest_packet_(packet, len);
  }
  if (radio_.drop_bad_packet()) {
    ESP_LOGD(TAG, "Dropped a corrupt packet");
  }
}

void HoymilesDtuCmt::log_exchange_summary(bool success, const char *error, uint32_t now) {
  const uint32_t duration_ms = now - request_started_ms_;
  const uint64_t serial = active_inverter_->get_serial();
  if (success) {
    ESP_LOGD(TAG,
             "Exchange %012llX complete: %.2f MHz tx=%s packets=%u accepted=%u invalid=%u duplicate=%u rssi=%ddBm "
             "duration=%ums",
             serial, radio_.frequency_hz(work_channel_) / 1e6f, tx_result_, rx_packet_count_, frame_count_,
             invalid_frame_count_, duplicate_frame_count_, last_rssi_dbm_, static_cast<unsigned>(duration_ms));
  } else {
    ESP_LOGW(TAG,
             "Exchange %012llX failed: reason=%s %.2f MHz tx=%s attempts=%u packets=%u accepted=%u invalid=%u "
             "duplicate=%u duration=%ums",
             serial, error, radio_.frequency_hz(work_channel_) / 1e6f, tx_result_, tx_attempt_ + 1, rx_packet_count_,
             frame_count_, invalid_frame_count_, duplicate_frame_count_, static_cast<unsigned>(duration_ms));
  }
}

}  // namespace esphome::hoymiles_dtu
