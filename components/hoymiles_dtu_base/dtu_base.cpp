#include "dtu_base.h"

#include "esphome/core/hal.h"
#include "esphome/core/log.h"

#include <cstdio>
#include <ctime>

namespace esphome::hoymiles_dtu {

static const char *const TAG = "hoymiles_dtu";

// An unset clock counts up from 1970.
static bool clock_is_set(std::time_t epoch) { return epoch > 1600000000; }

void HoymilesDtuInverter::set_serial(uint64_t serial) {
  serial_ = serial;
  radio_id_ = hm_radio_id_from_serial(serial);
}

void HoymilesDtuInverter::set_channel_sensor_(uint8_t channel, sensor::Sensor *HmChannelSensors::*field,
                                              sensor::Sensor *sensor) {
  if (channel >= 1 && channel <= HM_MAX_CHANNELS) {
    channels_[channel - 1].*field = sensor;
  }
}

void HoymilesDtuInverter::set_channel_dc_voltage_sensor(uint8_t channel, sensor::Sensor *sensor) {
  set_channel_sensor_(channel, &HmChannelSensors::dc_voltage, sensor);
}

void HoymilesDtuInverter::set_channel_dc_current_sensor(uint8_t channel, sensor::Sensor *sensor) {
  set_channel_sensor_(channel, &HmChannelSensors::dc_current, sensor);
}

void HoymilesDtuInverter::set_channel_dc_power_sensor(uint8_t channel, sensor::Sensor *sensor) {
  set_channel_sensor_(channel, &HmChannelSensors::dc_power, sensor);
}

void HoymilesDtuInverter::set_channel_yield_today_sensor(uint8_t channel, sensor::Sensor *sensor) {
  set_channel_sensor_(channel, &HmChannelSensors::yield_today, sensor);
}

void HoymilesDtuInverter::publish_telemetry(const HmTelemetry &telemetry, uint32_t now) {
  last_seen_ms_ = now;
  last_error_ = "";
  status_ = telemetry.ac_power > 0.1f ? PRODUCING : ONLINE;

  PUBLISH_STATE(ac_power_sensor_, telemetry.ac_power);
  PUBLISH_STATE(ac_voltage_sensor_, telemetry.ac_voltage);
  PUBLISH_STATE(ac_current_sensor_, telemetry.ac_current);
  PUBLISH_STATE(ac_frequency_sensor_, telemetry.ac_frequency);
  PUBLISH_STATE(reactive_power_sensor_, telemetry.reactive_power);
  PUBLISH_STATE(power_factor_sensor_, telemetry.power_factor);
  PUBLISH_STATE(temperature_sensor_, telemetry.temperature);
  PUBLISH_STATE(yield_today_sensor_, telemetry.yield_today);
  PUBLISH_STATE(yield_total_sensor_, telemetry.yield_total);
  const uint8_t channel_count = hm_model_channel_count(model_);
  for (uint8_t i = 0; i < HM_MAX_CHANNELS; i++) {
    const bool in_range = i < channel_count;
    const auto &data = telemetry.channels[i];
    const auto &sensors = channels_[i];
    PUBLISH_STATE(sensors.dc_voltage, in_range ? data.dc_voltage : NAN);
    PUBLISH_STATE(sensors.dc_current, in_range ? data.dc_current : NAN);
    PUBLISH_STATE(sensors.dc_power, in_range ? data.dc_power : NAN);
    PUBLISH_STATE(sensors.yield_today, in_range ? data.yield_today : NAN);
  }
  publish_status_();
}

void HoymilesDtuInverter::publish_signal_strength(int8_t rssi_dbm) { PUBLISH_STATE(signal_strength_sensor_, rssi_dbm); }

void HoymilesDtuInverter::mark_offline_if_expired(uint32_t now, uint32_t timeout_ms) {
  // An inverter that never answered (last_seen_ms_ 0) gets the same timeout, counted from startup, so a
  // restart does not report it offline before it had time to reply.
  if ((status_ == OFFLINE && status_published_) || now - last_seen_ms_ < timeout_ms) {
    return;
  }
  // last_error_ keeps the reason the polls are failing; the status sensor says offline.
  status_ = OFFLINE;
  ESP_LOGI(TAG, "Inverter %012llX offline: no reply for %us (%s)", serial_, static_cast<unsigned>(timeout_ms / 1000),
           last_error_);
  publish_status_();
}

void HoymilesDtuInverter::publish_status_() {
  status_published_ = true;
  PUBLISH_STATE(status_text_sensor_, hm_status_to_string(status_));
  if (last_seen_text_sensor_ != nullptr && last_seen_ms_ != 0) {
    char buffer[24];
    snprintf(buffer, sizeof(buffer), "%us", static_cast<unsigned>(last_seen_ms_ / 1000));
    last_seen_text_sensor_->publish_state(buffer);
  }
}

void HoymilesDtuBase::radio_set_power_limit(uint16_t percent, bool persistent) {
  if (this->is_failed()) {
    publish_radio_error_("radio not ready");
    return;
  }
  power_limit_percent_ = percent;
  power_limit_persistent_ = persistent;
  power_limit_pending_ = true;
  this->enable_loop();
}

void HoymilesDtuBase::update() {
  // A failed radio marks the component failed in setup(), and ESPHome then never calls update().
  // The offline check runs once per interval, so an inverter goes offline at most one interval after
  // its timeout.
  const uint32_t now = millis();
  const uint32_t offline_timeout_ms = this->get_update_interval() * 4;
  // An inverter sets its clock from the request, and resets "yield today" when the date changes. So do
  // not poll before we know the time; OpenDTU and Ahoy wait for it too. Power limits carry no time.
  const bool can_poll = poll_without_time_ || clock_is_set(std::time(nullptr));
  if (can_poll) {
    this->status_clear_warning();
  } else {
    this->status_set_warning(LOG_STR("clock not set, inverters are not polled"));
  }
  for (auto *inverter : inverters_) {
    if (!can_poll) {
      inverter->set_last_error("clock not set");
    }
    inverter->mark_offline_if_expired(now, offline_timeout_ms);
    if (can_poll) {
      inverter->queue_poll();
    }
  }
  this->enable_loop();
}

void HoymilesDtuBase::loop() {
  const uint32_t now = millis();
  switch (request_state_) {
    case RequestState::IDLE:
      run_idle_(now);
      break;
    case RequestState::TX_WAIT:
      poll_tx(now);
      break;
    case RequestState::RX_ACTIVE:
      poll_rx(now);
      break;
  }
}

void HoymilesDtuBase::finish_request_(bool success, const char *error, uint32_t now) {
  if (exchange_kind_ == ExchangeKind::DEV_CONTROL) {
    ESP_LOGI(TAG, "Power limit %u%% (%s): tx=%s -> %s", power_limit_percent_,
             power_limit_persistent_ ? "persistent" : "non-persistent", tx_result_, dev_ctrl_outcome_(success));
    if (success) {
      PUBLISH_STATE(last_radio_error_text_sensor_, "");
    } else {
      publish_radio_error_(error);
    }
  } else {
    log_exchange_summary(success, error, now);
    if (!success) {
      active_inverter_->set_last_error(error);
    }
  }
  active_inverter_ = nullptr;
  high_freq_.stop();
  stop_radio();
  request_state_ = RequestState::IDLE;
}

void HoymilesDtuBase::run_idle_(uint32_t now) {
  // A power limit goes before the polls, but right after another one a waiting poll gets its turn first:
  // limits sent faster than an unreachable inverter times out would otherwise block every poll.
  if (!power_limit_pending_ || exchange_kind_ == ExchangeKind::DEV_CONTROL) {
    if (HoymilesDtuInverter *inverter = next_due_inverter_()) {
      start_request_(inverter, now);
      return;
    }
  }
  if (power_limit_pending_) {
    power_limit_pending_ = false;
    start_power_limit_request_(now);
    return;
  }
  this->disable_loop();
}

void HoymilesDtuBase::start_request_(HoymilesDtuInverter *inverter, uint32_t now) {
  begin_exchange(ExchangeKind::TELEMETRY, inverter);
  inverter->mark_poll_started();
  if (!build_telemetry_request_(inverter, now)) {
    finish_request_(false, "request build failed", now);
    return;
  }
  transmit_first_request(now);
}

void HoymilesDtuBase::start_power_limit_request_(uint32_t now) {
  HoymilesDtuInverter *inverter = inverters_.front();
  begin_exchange(ExchangeKind::DEV_CONTROL, inverter);
  if (!build_power_limit_request_(inverter)) {
    finish_request_(false, "power-limit build failed", now);
    return;
  }
  transmit_first_request(now);
}

void HoymilesDtuBase::begin_exchange(ExchangeKind kind, HoymilesDtuInverter *inverter) {
  exchange_kind_ = kind;
  active_inverter_ = inverter;
  frame_count_ = 0;
  // Unknown until the inverter sends the fragment with the 0x80 "last" bit; until then never treat
  // the record as complete. (ingest_packet_ lowers this to the real count.)
  expected_frames_ = HM_MAX_FRAME_COUNT;
  rx_packet_count_ = 0;
  invalid_frame_count_ = 0;
  duplicate_frame_count_ = 0;
  record_crc_error_ = false;
  record_error_ = nullptr;
  dev_ctrl_got_response_ = false;
  dev_ctrl_confirmed_ = false;
  request_len_ = 0;
  tx_attempt_ = 0;
  record_attempt_ = 0;
  tx_result_ = "not sent";
  high_freq_.start();
}

bool HoymilesDtuBase::build_telemetry_request_(HoymilesDtuInverter *inverter, uint32_t now) {
  const std::time_t epoch = std::time(nullptr);
  const uint32_t request_timestamp = clock_is_set(epoch) ? static_cast<uint32_t>(epoch) : now / 1000;
  request_len_ =
      hm_build_realtime_request(inverter->get_radio_id(), dtu_serial_, request_timestamp, request_, sizeof(request_));
  return request_len_ != 0;
}

bool HoymilesDtuBase::build_power_limit_request_(HoymilesDtuInverter *inverter) {
  request_len_ =
      hm_build_power_limit_request(inverter->get_radio_id(), dtu_serial_, power_limit_percent_, power_limit_persistent_,
                                   hm_model_is_hms(inverter->get_model()), request_, sizeof(request_));
  return request_len_ != 0;
}

void HoymilesDtuBase::ingest_packet_(const uint8_t *packet, uint8_t len) {
  rx_packet_count_++;
  if (last_rx_payload_text_sensor_ != nullptr) {
    char hex_buf[format_hex_pretty_size(HM_MAX_PACKET_SIZE)];
    last_rx_payload_text_sensor_->publish_state(format_hex_pretty_to(hex_buf, packet, len, '.'));
  }
  if (exchange_kind_ == ExchangeKind::DEV_CONTROL) {
    // DevControl confirmation (0xD1) doesn't fit the 0x95 realtime-frame shape hm_parse_frame
    // expects. A reply that fails its CRC8 or comes from another inverter is not an answer.
    bool accepted = false;
    if (hm_parse_dev_control_response(packet, len, active_inverter_->get_radio_id(), &accepted)) {
      dev_ctrl_got_response_ = true;
      dev_ctrl_confirmed_ = accepted;
    } else {
      invalid_frame_count_++;
    }
    return;
  }
  HmFrame frame;
  if (!hm_parse_frame(packet, len, active_inverter_->get_radio_id(), &frame) || frame.id > expected_frames_) {
    invalid_frame_count_++;
    char hex_buf[format_hex_pretty_size(HM_MAX_PACKET_SIZE)];
    ESP_LOGW(TAG, "Ignored invalid HM frame len=%u data=%s", len, format_hex_pretty_to(hex_buf, packet, len, '.'));
    return;
  }
  for (uint8_t i = 0; i < frame_count_; i++) {
    if (frames_[i].id == frame.id) {
      frames_[i] = frame;
      duplicate_frame_count_++;
      return;
    }
  }
  // Ids are unique and at most expected_frames_ (<= HM_MAX_FRAME_COUNT), so there is always room.
  frames_[frame_count_++] = frame;
  // The high bit of the fragment counter (packet[9] & 0x80) marks the final fragment; its id is
  // the total fragment count for this inverter's record (varies, e.g. 4 here, not a fixed 7).
  // Drop any fragment already kept with a higher id: with only ids 1..expected_frames_ stored,
  // frame_count_ == expected_frames_ means the record is complete.
  if ((packet[9] & 0x80) != 0) {
    expected_frames_ = frame.id;
    uint8_t kept = 0;
    for (uint8_t i = 0; i < frame_count_; i++) {
      if (frames_[i].id <= expected_frames_) {
        frames_[kept++] = frames_[i];
      }
    }
    invalid_frame_count_ += frame_count_ - kept;
    frame_count_ = kept;
  }
  ESP_LOGD(TAG, "Accepted HM frame id=%u len=%u count=%u/%u", frame.id, frame.len, frame_count_, expected_frames_);
}

bool HoymilesDtuBase::process_response_(uint32_t now) {
  if (frame_count_ < expected_frames_) {
    return false;
  }
  uint8_t payload[HM_MAX_PAYLOAD_SIZE];
  uint8_t payload_len = 0;
  if (!hm_assemble_payload(frames_.data(), expected_frames_, payload, sizeof(payload), &payload_len)) {
    record_error_ = "record too long";
    return false;
  }
  if (!hm_payload_crc_valid(payload, payload_len)) {
    // Every fragment passed its CRC8, so the record was stitched from the wrong fragments (e.g. two
    // replies mixed up). We cannot tell which one is bad: drop them all and collect afresh.
    ESP_LOGW(TAG, "Record CRC16 mismatch (%u bytes) - discarding %u fragments", payload_len, frame_count_);
    record_crc_error_ = true;
    frame_count_ = 0;
    expected_frames_ = HM_MAX_FRAME_COUNT;
    return false;
  }
  HmTelemetry telemetry;
  const uint8_t record_len = payload_len - 2;  // without the CRC16 checked above
  if (!hm_parse_realtime_payload(active_inverter_->get_model(), payload, record_len, &telemetry)) {
    ESP_LOGD(TAG, "Record of %u bytes is not a %s record", record_len,
             hm_model_to_string(active_inverter_->get_model()));
    record_error_ = "record does not match model";
    return false;
  }
  float dc_power = 0.0f;
  for (uint8_t c = 0; c < hm_model_channel_count(active_inverter_->get_model()); c++) {
    dc_power += telemetry.channels[c].dc_power;
  }
  ESP_LOGI(TAG,
           "Telemetry %012llX: AC %.1fV %.2fHz %.1fW %.2fA %.1fvar pf=%.2f | DC %.1fW | %.1f°C | "
           "YieldToday %.0fWh YieldTotal %.3fkWh | evt=%u",
           active_inverter_->get_serial(), telemetry.ac_voltage, telemetry.ac_frequency, telemetry.ac_power,
           telemetry.ac_current, telemetry.reactive_power, telemetry.power_factor, dc_power, telemetry.temperature,
           telemetry.yield_today, telemetry.yield_total, telemetry.event_code);
  active_inverter_->publish_telemetry(telemetry, now);
  return true;
}

void HoymilesDtuBase::publish_radio_error_(const char *error) {
  ESP_LOGW(TAG, "Radio error: %s", error);
  PUBLISH_STATE(last_radio_error_text_sensor_, error);
}

HoymilesDtuInverter *HoymilesDtuBase::next_due_inverter_() {
  for (size_t i = 0; i < inverters_.size(); i++) {
    HoymilesDtuInverter *inverter = inverters_[next_inverter_];
    next_inverter_ = (next_inverter_ + 1) % inverters_.size();
    if (inverter->poll_pending()) {
      return inverter;
    }
  }
  return nullptr;
}

bool HoymilesDtuBase::setup_irq_pin_(gpio::InterruptType edge) {
  if (irq_pin_ == nullptr) {
    return false;
  }
  irq_pin_->setup();
  if (!irq_pin_->is_internal()) {
    return false;
  }
  static_cast<InternalGPIOPin *>(irq_pin_)->attach_interrupt(&HoymilesDtuBase::irq_handler, this, edge);
  return true;
}

// The IRQ only wakes the loop promptly; poll_tx/poll_rx read the chip's flags directly, so there is
// no per-IRQ state to keep.
void IRAM_ATTR HoymilesDtuBase::irq_handler(HoymilesDtuBase *arg) { arg->enable_loop_soon_any_context(); }

bool HoymilesDtuBase::record_retry_due_(uint8_t max_attempts) {
  if (!record_needs_retry_() || ++record_attempt_ > max_attempts) {
    return false;
  }
  ESP_LOGD(TAG, "Incomplete record %u/%u - re-requesting (attempt %u)", frame_count_, expected_frames_,
           record_attempt_);
  return true;
}

void HoymilesDtuBase::log_dtu_config_(const char *radio) {
  ESP_LOGCONFIG(TAG, "  Radio: %s %s", radio, this->is_failed() ? "not connected" : "connected");
  LOG_UPDATE_INTERVAL(this);
  ESP_LOGCONFIG(TAG, "  DTU serial: 0x%08X", static_cast<unsigned>(dtu_serial_));
  for (auto *inverter : inverters_) {
    ESP_LOGCONFIG(TAG, "  Inverter serial=%012llX model=%s status=%s last_seen=%us error=%s", inverter->get_serial(),
                  hm_model_to_string(inverter->get_model()), hm_status_to_string(inverter->get_status()),
                  static_cast<unsigned>(inverter->get_last_seen() / 1000), inverter->get_last_error());
  }
}

}  // namespace esphome::hoymiles_dtu
