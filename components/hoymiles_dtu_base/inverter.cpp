#include "inverter.h"

#include "esphome/core/log.h"

#include <cmath>
#include <ctime>

namespace esphome::hoymiles_dtu {

static const char *const TAG = "hoymiles_dtu";

void HoymilesInverter::set_serial(uint64_t serial) {
  serial_ = serial;
  radio_id_ = hm_radio_id_from_serial(serial);
}

void HoymilesInverter::publish_telemetry(const HmTelemetry &telemetry, uint32_t now) {
  last_seen_ms_ = now;
  last_error_ = "";
  online_ = true;
  producing_ = telemetry.ac_power > 0.1f;

  PUBLISH_STATE(ac_power_sensor_, telemetry.ac_power);
  PUBLISH_STATE(ac_voltage_sensor_, telemetry.ac_voltage);
  PUBLISH_STATE(ac_current_sensor_, telemetry.ac_current);
  PUBLISH_STATE(ac_frequency_sensor_, telemetry.ac_frequency);
  PUBLISH_STATE(reactive_power_sensor_, telemetry.reactive_power);
  PUBLISH_STATE(power_factor_sensor_, telemetry.power_factor);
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
    strftime(buffer, sizeof(buffer), "%Y-%m-%dT%H:%M:%SZ", &utc);
    last_seen_text_sensor_->publish_state(buffer);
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
