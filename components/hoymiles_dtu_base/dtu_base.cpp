#include "dtu_base.h"

#include "esphome/core/hal.h"
#include "esphome/core/log.h"
#include "esphome/core/time.h"

#include <cstring>
#include <ctime>

namespace esphome::hoymiles_dtu {

static const char *const TAG = "hoymiles_dtu";

void HoymilesDtuBase::set_inverter_power_limit(HoymilesInverter *inverter, HmPowerLimit limit) {
  if (this->is_failed()) {
    publish_radio_error_("radio not ready");
    return;
  }
  inverter->queue_power_limit(limit);
  this->enable_loop();
}

void HoymilesDtuBase::setup() {
  for (auto *inverter : inverters_) {
    inverter->publish_default_power_limit();
  }
}

void HoymilesDtuBase::update() {
  const uint32_t now = millis();
  const uint32_t offline_timeout_ms = this->get_update_interval() * 4;
  // The inverter sets its clock from the request and resets "yield today" on a date change, so
  // a wrong time corrupts it. OpenDTU and Ahoy wait for the clock too.
  const bool can_poll = poll_without_time_ || hm_clock_is_set(std::time(nullptr));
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
    ESP_LOGI(TAG, "Power limit %012llX %.1f%s (%s): tx=%s -> %s", active_inverter_->get_serial(),
             power_limit_.tenths / 10.0f, power_limit_.watts ? " W" : "%",
             power_limit_.persistent ? "persistent" : "non-persistent", tx_result_,
             success ? "ACCEPTED by inverter" : error);
    if (success) {
      active_inverter_->power_limit_accepted(power_limit_, now);
      PUBLISH_STATE(last_radio_error_text_sensor_, "");
    } else {
      publish_radio_error_(error);
    }
  } else if (exchange_kind_ == ExchangeKind::INFO) {
    // Not an inverter error: telemetry works, and the request is repeated after the next poll.
    if (success) {
      log_exchange_summary(success, error, now);
    } else {
      ESP_LOGD(TAG, "No info 0x%02X from %012llX: %s", request_data_type_, active_inverter_->get_serial(), error);
    }
  } else {
    // An inverter that is off for the night logs one warning rather than one per poll.
    if (!success && strcmp(active_inverter_->get_last_error(), error) == 0) {
      ESP_LOGD(TAG, "Exchange %012llX failed again: %s", active_inverter_->get_serial(), error);
    } else {
      log_exchange_summary(success, error, now);
    }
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
  // Power limits go first, but alternate with polls so a stream of limits cannot block them.
  const bool request_first = exchange_kind_ == ExchangeKind::DEV_CONTROL;
  for (const bool request : {request_first, !request_first}) {
    HoymilesInverter *inverter =
        request ? next_inverter_(next_request_index_, &HoymilesInverter::request_pending)
                : next_inverter_(next_power_limit_index_, &HoymilesInverter::new_power_limit_pending);
    if (inverter == nullptr) {
      continue;
    }
    if (request) {
      start_request_(inverter, now);
    } else {
      start_power_limit_request_(inverter, now);
    }
    return;
  }
  this->disable_loop();
}

void HoymilesDtuBase::start_request_(HoymilesInverter *inverter, uint32_t now) {
  // These first: they are only pending after good telemetry, and polls that take longer than the update
  // interval would otherwise hold them back forever.
  if (inverter->info_pending()) {
    begin_exchange(ExchangeKind::INFO, inverter);
    request_data_type_ = inverter->take_info_request();
  } else {
    begin_exchange(ExchangeKind::TELEMETRY, inverter);
    request_data_type_ = HM_REAL_TIME_RUN_DATA_DEBUG;
    inverter->mark_poll_started();
  }
  if (is_rf_info_exchange_()) {
    request_ = hm_build_rf_info_request(inverter->get_radio_id(), dtu_serial_);
    transmit_first_request(now);
    return;
  }
  const std::time_t epoch = std::time(nullptr);
  const uint32_t timestamp = hm_clock_is_set(epoch) ? static_cast<uint32_t>(epoch) : now / 1000;
  request_ = hm_build_info_request(inverter->get_radio_id(), dtu_serial_, request_data_type_, timestamp);
  transmit_first_request(now);
}

void HoymilesDtuBase::start_power_limit_request_(HoymilesInverter *inverter, uint32_t now) {
  power_limit_ = inverter->take_new_power_limit();
  begin_exchange(ExchangeKind::DEV_CONTROL, inverter);
  request_ = hm_build_power_limit_request(inverter->get_radio_id(), dtu_serial_, power_limit_, is_hms());
  if (request_.len == 0) {
    finish_request_(false, "power limit above 100%", now);
    return;
  }
  transmit_first_request(now);
}

void HoymilesDtuBase::begin_exchange(ExchangeKind kind, HoymilesInverter *inverter) {
  exchange_kind_ = kind;
  active_inverter_ = inverter;
  frames_.reset();
  rx_packet_count_ = 0;
  invalid_frame_count_ = 0;
  duplicate_frame_count_ = 0;
  record_crc_error_ = false;
  record_error_ = nullptr;
  dev_ctrl_got_response_ = false;
  dev_ctrl_confirmed_ = false;
  rf_info_received_ = false;
  tx_attempt_ = 0;
  record_attempt_ = 0;
  tx_result_ = "not sent";
  high_freq_.start();
}

void HoymilesDtuBase::ingest_packet_(const uint8_t *packet, uint8_t len) {
  rx_packet_count_++;
  if (last_rx_payload_text_sensor_ != nullptr) {
    char hex_buf[format_hex_pretty_size(HM_MAX_PACKET_SIZE)];
    last_rx_payload_text_sensor_->publish_state(format_hex_pretty_to(hex_buf, packet, len, '.'));
  }
  if (exchange_kind_ == ExchangeKind::DEV_CONTROL) {
    bool accepted = false;
    if (hm_parse_dev_control_response(packet, len, active_inverter_->get_radio_id(), &accepted)) {
      dev_ctrl_got_response_ = true;
      dev_ctrl_confirmed_ = accepted;
    } else {
      invalid_frame_count_++;
    }
    return;
  }
  if (is_rf_info_exchange_()) {
    HmRfInfo info;
    if (hm_parse_rf_info(packet, len, active_inverter_->get_radio_id(), &info)) {
      active_inverter_->publish_rf_info(info);
      rf_info_received_ = true;
    } else {
      invalid_frame_count_++;
    }
    return;
  }
  HmFrame frame;
  const bool parsed = hm_parse_frame(packet, len, active_inverter_->get_radio_id(), &frame);
  switch (parsed ? frames_.add(frame) : HmFrameAssembler::AddResult::ADD_RESULT_REJECTED) {
    case HmFrameAssembler::AddResult::ADD_RESULT_ACCEPTED:
      ESP_LOGD(TAG, "Accepted HM frame id=%u len=%u count=%u/%u", frame.id, frame.len, frames_.received(),
               frames_.expected());
      return;
    case HmFrameAssembler::AddResult::ADD_RESULT_DUPLICATE:
      duplicate_frame_count_++;
      return;
    case HmFrameAssembler::AddResult::ADD_RESULT_REJECTED: {
      invalid_frame_count_++;
      char hex_buf[format_hex_pretty_size(HM_MAX_PACKET_SIZE)];
      ESP_LOGW(TAG, "Ignored invalid HM frame len=%u data=%s", len, format_hex_pretty_to(hex_buf, packet, len));
      return;
    }
  }
}

bool HoymilesDtuBase::process_response_(uint32_t now) {
  if (!frames_.complete()) {
    return false;
  }
  uint8_t payload[HM_MAX_PAYLOAD_SIZE];
  uint8_t payload_len = 0;
  if (!frames_.assemble(payload, sizeof(payload), &payload_len)) {
    record_error_ = "record too long";
    return false;
  }
  if (!hm_payload_crc_valid(payload, payload_len)) {
    // Fragments from mixed-up replies; which one is bad is unknown, so drop them all.
    ESP_LOGW(TAG, "Record CRC16 mismatch (%u bytes) - discarding %u fragments", payload_len, frames_.received());
    record_crc_error_ = true;
    frames_.reset();
    return false;
  }
  const uint8_t record_len = payload_len - 2;  // without the CRC16
  return exchange_kind_ == ExchangeKind::INFO ? publish_info_record_(payload, record_len, now)
                                              : publish_telemetry_record_(payload, record_len, now);
}

bool HoymilesDtuBase::publish_info_record_(const uint8_t *record, uint8_t len, uint32_t now) {
  if (request_data_type_ == HM_DEV_INFO_ALL) {
    HmFirmwareInfo info;
    if (hm_parse_firmware_info(record, len, &info)) {
      active_inverter_->publish_firmware_info(info);
      return true;
    }
  } else if (request_data_type_ == HM_DEV_INFO_SIMPLE) {
    HmHardwareInfo info;
    if (hm_parse_hardware_info(record, len, &info)) {
      active_inverter_->publish_hardware_info(info);
      return true;
    }
  } else if (request_data_type_ == HM_SYSTEM_CONFIG) {
    float percent;
    if (hm_parse_power_limit(record, len, &percent)) {
      active_inverter_->publish_power_limit(percent, now);
      return true;
    }
#ifdef USE_HOYMILES_LAST_ALARM
  } else if (request_data_type_ == HM_ALARM_LOG) {
    if (active_inverter_->publish_alarm_log(record, len)) {
      log_record_("Alarm log", record, len);
      log_alarms_(record, len);
      return true;
    }
#endif
  } else if (hm_grid_profile_valid(record, len)) {
    active_inverter_->publish_grid_profile(record);
    log_record_("Grid profile", record, len);
    return true;
  }
  record_error_ = "no valid data";
  return false;
}

void HoymilesDtuBase::log_record_(const char *name, const uint8_t *record, uint8_t len) {
#ifdef ESPHOME_LOG_HAS_DEBUG
  // Not ESP_LOGD_HEX: with its separators the line would not fit the logger's 512-byte buffer.
  char hex_buf[format_hex_size(HM_MAX_PAYLOAD_SIZE)];
  ESP_LOGD(TAG, "%s %012llX: %s", name, active_inverter_->get_serial(),
           format_hex_pretty_to(hex_buf, record, len, '\0'));
#endif
}

#ifdef USE_HOYMILES_LAST_ALARM
#ifdef ESPHOME_LOG_HAS_DEBUG
static constexpr int32_t DAY_S = 24 * 60 * 60;
static constexpr size_t TIME_OF_DAY_SIZE = sizeof("23:59:59");

// `utc` is in seconds since midnight; the text is in local time.
static void format_time_of_day(uint32_t utc, char (&text)[TIME_OF_DAY_SIZE]) {
  const auto local = static_cast<uint32_t>((static_cast<int32_t>(utc) + ESPTime::timezone_offset() + DAY_S) % DAY_S);
  buf_append_printf(text, sizeof(text), 0, "%02u:%02u:%02u", static_cast<unsigned>(local / 3600),
                    static_cast<unsigned>(local / 60 % 60), static_cast<unsigned>(local % 60));
}
#endif

void HoymilesDtuBase::log_alarms_(const uint8_t *record, uint8_t len) {
#ifdef ESPHOME_LOG_HAS_DEBUG
  HmAlarm alarm;
  bool empty = true;
  for (uint8_t i = 0; hm_parse_alarm(record, len, i, &alarm); i++) {
    if (alarm.id == 0) {
      continue;
    }
    empty = false;
    char start[TIME_OF_DAY_SIZE];
    char end[TIME_OF_DAY_SIZE] = "ongoing";
    format_time_of_day(alarm.start, start);
    if (alarm.ended) {
      format_time_of_day(alarm.end, end);
    }
    char text[HM_ALARM_TEXT_SIZE];
    hm_alarm_text(alarm.id, text);
    ESP_LOGD(TAG, "  #%u %s-%s %s", alarm.number, start, end, text);
  }
  if (empty) {
    ESP_LOGD(TAG, "  No alarm");
  }
#endif
}
#endif

bool HoymilesDtuBase::publish_telemetry_record_(const uint8_t *record, uint8_t len, uint32_t now) {
  HmTelemetry telemetry;
  if (!hm_parse_realtime_payload(active_inverter_->get_layout(), record, len, &telemetry)) {
    ESP_LOGD(TAG, "Record of %u bytes is not a %s record", len, active_inverter_->get_model_name());
    record_error_ = "record does not match model";
    return false;
  }
  ESP_LOGI(TAG,
           "Telemetry %012llX: AC %.1fV %.2fHz %.1fW %.2fA %.1fvar pf=%.2f | DC %.1fW | %.1f°C | "
           "YieldToday %.0fWh YieldTotal %.3fkWh | evt=%u",
           active_inverter_->get_serial(), telemetry.ac_voltage, telemetry.ac_frequency, telemetry.ac_power,
           telemetry.ac_current, telemetry.reactive_power, telemetry.power_factor, telemetry.dc_power,
           telemetry.temperature, telemetry.yield_today, telemetry.yield_total, telemetry.event_code);
  active_inverter_->publish_telemetry(telemetry, now);
  active_inverter_->queue_missing_info(now);
  record_published();
  return true;
}

bool HoymilesDtuBase::finish_if_settled_(uint32_t now) {
  if (dev_ctrl_confirmed_ || rf_info_received_ || process_response_(now)) {
    finish_request_(true, "", now);
    return true;
  }
  if (record_error_ != nullptr) {
    finish_request_(false, record_error_, now);
    return true;
  }
  return false;
}

void HoymilesDtuBase::publish_radio_error_(const char *error) {
  ESP_LOGW(TAG, "Radio error: %s", error);
  PUBLISH_STATE(last_radio_error_text_sensor_, error);
}

HoymilesInverter *HoymilesDtuBase::next_inverter_(size_t &index, bool (HoymilesInverter::*due)() const) {
  for (size_t i = 0; i < inverters_.size(); i++) {
    HoymilesInverter *inverter = inverters_[index];
    index = (index + 1) % inverters_.size();
    if ((inverter->*due)()) {
      return inverter;
    }
  }
  return nullptr;
}

void HoymilesDtuBase::setup_irq_pin_(gpio::InterruptType edge) {
  if (irq_pin_ == nullptr) {
    return;
  }
  irq_pin_->setup();
  if (irq_attached_()) {
    static_cast<InternalGPIOPin *>(irq_pin_)->attach_interrupt(&HoymilesDtuBase::irq_handler, this, edge);
  }
}

void IRAM_ATTR HoymilesDtuBase::irq_handler(HoymilesDtuBase *arg) { arg->enable_loop_soon_any_context(); }

bool HoymilesDtuBase::record_retry_due_(uint8_t max_attempts) {
  if (!record_needs_retry_() || ++record_attempt_ > max_attempts) {
    return false;
  }
  ESP_LOGD(TAG, "Incomplete record %u/%u - re-requesting (attempt %u)", frames_.received(), frames_.expected(),
           record_attempt_);
  record_crc_error_ = false;  // judge the next window on its own packets
  return true;
}

void HoymilesDtuBase::log_dtu_config_(const char *radio) {
  ESP_LOGCONFIG(TAG, "  Radio: %s %s", radio, this->is_failed() ? "not connected" : "connected");
  LOG_UPDATE_INTERVAL(this);
  ESP_LOGCONFIG(TAG, "  DTU serial: 0x%08X", static_cast<unsigned>(dtu_serial_));
  for (auto *inverter : inverters_) {
    ESP_LOGCONFIG(TAG, "  Inverter serial=%012llX model=%s status=%s producing=%s last_seen=%us error=%s",
                  inverter->get_serial(), inverter->get_model_name(), inverter->is_online() ? "online" : "offline",
                  YESNO(inverter->is_producing()), static_cast<unsigned>(inverter->get_last_seen() / 1000),
                  inverter->get_last_error());
    inverter->check_rated_power();
#ifdef ESPHOME_LOG_HAS_DEBUG
    inverter->request_grid_profile();
#ifdef USE_HOYMILES_LAST_ALARM
    inverter->request_alarm_log();
#endif
#endif
  }
}

}  // namespace esphome::hoymiles_dtu
