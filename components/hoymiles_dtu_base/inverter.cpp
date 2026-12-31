#include "inverter.h"

#include "dtu_base.h"

#include "esphome/core/helpers.h"
#include "esphome/core/log.h"

#include <algorithm>
#include <cmath>
#include <ctime>

namespace esphome::hoymiles_dtu {

static const char *const TAG = "hoymiles_dtu";

// Both as in OpenDTU. Reading a new limit earlier adds an entry to the inverter's event log.
static constexpr uint32_t POWER_LIMIT_READ_INTERVAL_MS = 2 * 60 * 1000;
static constexpr uint32_t POWER_LIMIT_READ_AFTER_SET_MS = 4 * 60 * 1000;

void HoymilesInverter::set_serial(uint64_t serial) {
  serial_ = serial;
  radio_id_ = hm_radio_id_from_serial(serial);
}

void HoymilesInverter::publish_telemetry(const HmTelemetry &telemetry, uint32_t now) {
  last_seen_ms_ = now;
  last_error_ = "";
  event_count_ = telemetry.event_code;
  online_ = true;
  producing_ = telemetry.ac_power > 0.1f;

  PUBLISH_STATE(ac_power_sensor_, telemetry.ac_power);
  PUBLISH_STATE(ac_voltage_sensor_, telemetry.ac_voltage);
  PUBLISH_STATE(ac_current_sensor_, telemetry.ac_current);
  PUBLISH_STATE(ac_frequency_sensor_, telemetry.ac_frequency);
  PUBLISH_STATE(reactive_power_sensor_, telemetry.reactive_power);
  PUBLISH_STATE(power_factor_sensor_, telemetry.power_factor);
  PUBLISH_STATE(efficiency_sensor_,
                telemetry.dc_power > 0.0f ? telemetry.ac_power / telemetry.dc_power * 100.0f : 0.0f);
  PUBLISH_STATE(temperature_sensor_, telemetry.temperature);
  PUBLISH_STATE(yield_today_sensor_, telemetry.yield_today);
  PUBLISH_STATE(yield_total_sensor_, telemetry.yield_total);
  const uint8_t channel_count = layout_->channel_count;
  for (uint8_t i = 0; i < HM_MAX_CHANNELS; i++) {
    const bool in_range = i < channel_count;
    const auto &data = telemetry.channels[i];
    const auto &sensors = channels_[i];
    PUBLISH_STATE(sensors.dc_voltage, in_range ? data.dc_voltage : NAN);
    PUBLISH_STATE(sensors.dc_current, in_range ? data.dc_current : NAN);
    PUBLISH_STATE(sensors.dc_power, in_range ? data.dc_power : NAN);
    PUBLISH_STATE(sensors.yield_today, in_range ? data.yield_today : NAN);
    PUBLISH_STATE(sensors.yield_total, in_range ? data.yield_total : NAN);
    PUBLISH_STATE(sensors.irradiation, in_range ? data.dc_power / sensors.panel_power * 100.0f : NAN);
  }
  status_published_ = true;
  PUBLISH_STATE(status_text_sensor_, "online");
  PUBLISH_STATE(producing_binary_sensor_, producing_);

  // As UTC ISO 8601, for the timestamp device class. Skipped while the clock is not set.
  const std::time_t epoch = std::time(nullptr);
  if (last_seen_text_sensor_ != nullptr && hm_clock_is_set(epoch)) {
    std::tm utc;
    gmtime_r(&epoch, &utc);
    char buffer[sizeof("2026-01-01T00:00:00Z")];
    buf_append_printf(buffer, sizeof(buffer), 0, "%04d-%02d-%02dT%02d:%02d:%02dZ", utc.tm_year + 1900, utc.tm_mon + 1,
                      utc.tm_mday, utc.tm_hour, utc.tm_min, utc.tm_sec);
    last_seen_text_sensor_->publish_state(buffer);
  }
}

void HoymilesInverter::queue_missing_info(uint32_t now) {
  firmware_info_pending_ = !firmware_info_received_ &&
                           (firmware_version_text_sensor_ != nullptr || firmware_build_date_text_sensor_ != nullptr ||
                            bootloader_version_text_sensor_ != nullptr);
  hardware_info_pending_ = !hardware_info_received_ &&
                           (rated_power_ != 0 || hardware_model_text_sensor_ != nullptr ||
                            hardware_part_number_text_sensor_ != nullptr || hardware_version_text_sensor_ != nullptr);
  rf_info_pending_ = rf_info_tries_left_ != 0 &&
                     (rf_hardware_version_text_sensor_ != nullptr || rf_firmware_version_text_sensor_ != nullptr);
#ifdef USE_HOYMILES_LAST_ALARM
  alarm_log_pending_ = last_alarm_text_sensor_ != nullptr && event_count_ != alarm_log_event_count_;
#endif
  bool power_limit_shown = power_limit_sensor_ != nullptr;
#ifdef USE_NUMBER
  power_limit_shown |= power_limit_number_ != nullptr;
#endif
  power_limit_pending_ = power_limit_shown && now - power_limit_ms_ >= power_limit_wait_ms_;
  grid_profile_pending_ = grid_profile_requested_ ||
                          (!grid_profile_received_ &&
                           (grid_profile_text_sensor_ != nullptr || grid_profile_version_text_sensor_ != nullptr));
  grid_profile_requested_ = false;
}

uint8_t HoymilesInverter::take_info_request() {
  if (firmware_info_pending_) {
    firmware_info_pending_ = false;
    return HM_DEV_INFO_ALL;
  }
  if (hardware_info_pending_) {
    hardware_info_pending_ = false;
    return HM_DEV_INFO_SIMPLE;
  }
  if (rf_info_pending_) {
    rf_info_pending_ = false;
    rf_info_tries_left_--;
    return HM_RF_INFO;
  }
#ifdef USE_HOYMILES_LAST_ALARM
  if (alarm_log_pending_) {
    alarm_log_pending_ = false;
    return HM_ALARM_LOG;
  }
#endif
  if (power_limit_pending_) {
    power_limit_pending_ = false;
    return HM_SYSTEM_CONFIG;
  }
  grid_profile_pending_ = false;
  return HM_GRID_PROFILE;
}

// 10012 is 1.0.12.
static void publish_version(text_sensor::TextSensor *sensor, uint16_t version) {
  if (sensor == nullptr) {
    return;
  }
  char buffer[sizeof("6.55.35")];
  buf_append_printf(buffer, sizeof(buffer), 0, "%u.%u.%u", version / 10000, version / 100 % 100, version % 100);
  sensor->publish_state(buffer);
}

void HoymilesInverter::publish_firmware_info(const HmFirmwareInfo &info) {
  firmware_info_received_ = true;
  publish_version(firmware_version_text_sensor_, info.version);
  publish_version(bootloader_version_text_sensor_, info.bootloader_version);
  if (firmware_build_date_text_sensor_ != nullptr) {
    char buffer[sizeof("2021-10-25 18:37:00")];
    buf_append_printf(buffer, sizeof(buffer), 0, "%04u-%02u-%02u %02u:%02u:00", info.build_year, info.build_month,
                      info.build_day, info.build_hour, info.build_minute);
    firmware_build_date_text_sensor_->publish_state(buffer);
  }
}

void HoymilesInverter::publish_hardware_info(const HmHardwareInfo &info) {
  hardware_info_received_ = true;
  char model[HM_HARDWARE_MODEL_SIZE] = "unknown";
  if (!hm_hardware_model(info.part_number, model)) {
    ESP_LOGW(TAG, "Inverter %012llX has an unknown hardware part number: 0x%08X", serial_,
             static_cast<unsigned>(info.part_number));
  }
  reported_rated_power_ = hm_rated_power(info.part_number);
  check_rated_power();
  PUBLISH_STATE(hardware_model_text_sensor_, model);
  if (hardware_part_number_text_sensor_ != nullptr) {
    char buffer[sizeof("4294967295")];
    buf_append_printf(buffer, sizeof(buffer), 0, "%u", static_cast<unsigned>(info.part_number));
    hardware_part_number_text_sensor_->publish_state(buffer);
  }
  if (hardware_version_text_sensor_ != nullptr) {
    char buffer[sizeof("255.255")];
    buf_append_printf(buffer, sizeof(buffer), 0, "%02u.%02u", info.version_major, info.version_minor);
    hardware_version_text_sensor_->publish_state(buffer);
  }
}

void HoymilesInverter::check_rated_power() const {
  if (rated_power_ != 0 && reported_rated_power_ != 0 && rated_power_ != reported_rated_power_) {
    ESP_LOGE(TAG, "Inverter %012llX has a rated power of %u W, but rated_power is %u: limits show wrong watts", serial_,
             reported_rated_power_, rated_power_);
  }
}

static void publish_rf_version(text_sensor::TextSensor *sensor, const std::array<uint8_t, 4> &version) {
  if (sensor == nullptr) {
    return;
  }
  char buffer[sizeof("00.00.00.00")];
  buf_append_printf(buffer, sizeof(buffer), 0, "%02x.%02x.%02x.%02x", version[0], version[1], version[2], version[3]);
  sensor->publish_state(buffer);
}

void HoymilesInverter::publish_rf_info(const HmRfInfo &info) {
  rf_info_tries_left_ = 0;
  publish_rf_version(rf_hardware_version_text_sensor_, info.hardware_version);
  publish_rf_version(rf_firmware_version_text_sensor_, info.firmware_version);
}

void HoymilesInverter::request_power_limit_(float value, bool watts, bool persistent) {
  // E.g. from a PID controller whose sensor has no value yet.
  if (std::isnan(value)) {
    return;
  }
  const float tenths = std::clamp(value * 10.0f, 0.0f, static_cast<float>(UINT16_MAX));
  parent_->set_inverter_power_limit(this, {static_cast<uint16_t>(std::lround(tenths)), watts, persistent});
}

void HoymilesInverter::publish_power_limit(float percent, uint32_t now) {
  power_limit_ms_ = now;
  power_limit_wait_ms_ = POWER_LIMIT_READ_INTERVAL_MS;
  PUBLISH_STATE(power_limit_sensor_, percent);
#ifdef USE_NUMBER
  PUBLISH_STATE(power_limit_number_, rated_power_ != 0 ? percent * rated_power_ / 100.0f : percent);
#endif
}

void HoymilesInverter::power_limit_accepted(const HmPowerLimit &limit, uint32_t now) {
  if (!limit.watts) {
    publish_power_limit(limit.tenths / 10.0f, now);
  } else if (rated_power_ != 0) {
    publish_power_limit(std::min(limit.tenths * 10.0f / rated_power_, 100.0f), now);
  } else {
    power_limit_ms_ = now;  // shown once it is read back
  }
  power_limit_wait_ms_ = POWER_LIMIT_READ_AFTER_SET_MS;
  power_limit_pending_ = false;
}

#ifdef USE_HOYMILES_LAST_ALARM
bool HoymilesInverter::publish_alarm_log(const uint8_t *record, uint8_t len) {
  uint16_t id;
  if (!hm_parse_last_alarm(record, len, &id)) {
    return false;
  }
  alarm_log_event_count_ = event_count_;
  char text[HM_ALARM_TEXT_SIZE] = "";
  if (id != 0) {
    hm_alarm_text(id, text);
  }
  PUBLISH_STATE(last_alarm_text_sensor_, text);
  return true;
}
#endif

void HoymilesInverter::publish_grid_profile(const uint8_t *record) {
  grid_profile_received_ = true;
  char name[HM_GRID_PROFILE_NAME_SIZE] = "unknown";
  hm_grid_profile_name(record, name);
  PUBLISH_STATE(grid_profile_text_sensor_, name);
  if (grid_profile_version_text_sensor_ != nullptr) {
    char version[HM_GRID_PROFILE_VERSION_SIZE];
    hm_grid_profile_version(record, version);
    grid_profile_version_text_sensor_->publish_state(version);
  }
}

void HoymilesInverter::publish_signal_strength(int8_t rssi_dbm) { PUBLISH_STATE(signal_strength_sensor_, rssi_dbm); }

void HoymilesInverter::mark_offline_if_expired(uint32_t now, uint32_t timeout_ms) {
  // A never-seen inverter (last_seen_ms_ 0) times out counted from boot.
  if ((!online_ && status_published_) || now - last_seen_ms_ < timeout_ms) {
    return;
  }
  online_ = false;
  producing_ = false;
  ESP_LOGI(TAG, "Inverter %012llX offline: no reply for %us (%s)", serial_, static_cast<unsigned>(timeout_ms / 1000),
           last_error_);
  status_published_ = true;
  PUBLISH_STATE(status_text_sensor_, "offline");
  PUBLISH_STATE(producing_binary_sensor_, false);
}

}  // namespace esphome::hoymiles_dtu
