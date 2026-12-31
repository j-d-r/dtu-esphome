#pragma once

#include "protocol.h"
#include "esphome/components/binary_sensor/binary_sensor.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/text_sensor/text_sensor.h"
#include "esphome/core/defines.h"
#include "esphome/core/helpers.h"
#ifdef USE_NUMBER
#include "esphome/components/number/number.h"
#endif

#include <array>

namespace esphome::hoymiles_dtu {

class HoymilesDtuBase;

struct HmChannelSensors {
  sensor::Sensor *dc_voltage{nullptr};
  sensor::Sensor *dc_current{nullptr};
  sensor::Sensor *dc_power{nullptr};
  sensor::Sensor *yield_today{nullptr};
  sensor::Sensor *yield_total{nullptr};
  sensor::Sensor *irradiation{nullptr};
  uint16_t panel_power{1};  // Wp, set along with the irradiation sensor
};

class HoymilesInverter {
 public:
  void set_parent(HoymilesDtuBase *parent) { parent_ = parent; }
  void set_serial(uint64_t serial);
  void set_model(const char *name, const HmModelLayout &layout) {
    model_name_ = name;
    layout_ = &layout;
  }
  SUB_SENSOR(ac_power)
  SUB_SENSOR(ac_voltage)
  SUB_SENSOR(ac_current)
  SUB_SENSOR(ac_frequency)
  SUB_SENSOR(reactive_power)
  SUB_SENSOR(power_factor)
  SUB_SENSOR(efficiency)
  SUB_SENSOR(temperature)
  SUB_SENSOR(yield_today)
  SUB_SENSOR(yield_total)
  SUB_SENSOR(power_limit)
  SUB_SENSOR(signal_strength)
  SUB_TEXT_SENSOR(status)
  SUB_TEXT_SENSOR(last_seen)
#ifdef USE_HOYMILES_LAST_ALARM
  SUB_TEXT_SENSOR(last_alarm)
#endif
  SUB_TEXT_SENSOR(hardware_model)
  SUB_TEXT_SENSOR(hardware_part_number)
  SUB_TEXT_SENSOR(hardware_version)
  SUB_TEXT_SENSOR(firmware_version)
  SUB_TEXT_SENSOR(firmware_build_date)
  SUB_TEXT_SENSOR(bootloader_version)
  SUB_TEXT_SENSOR(rf_hardware_version)
  SUB_TEXT_SENSOR(rf_firmware_version)
  SUB_TEXT_SENSOR(grid_profile)
  SUB_TEXT_SENSOR(grid_profile_version)
  SUB_BINARY_SENSOR(producing)
#ifdef USE_NUMBER
  SUB_NUMBER(power_limit)
#endif
  // `channel` counts from 1.
  void set_channel_dc_voltage_sensor(uint8_t channel, sensor::Sensor *sensor) {
    channels_[channel - 1].dc_voltage = sensor;
  }
  void set_channel_dc_current_sensor(uint8_t channel, sensor::Sensor *sensor) {
    channels_[channel - 1].dc_current = sensor;
  }
  void set_channel_dc_power_sensor(uint8_t channel, sensor::Sensor *sensor) {
    channels_[channel - 1].dc_power = sensor;
  }
  void set_channel_yield_today_sensor(uint8_t channel, sensor::Sensor *sensor) {
    channels_[channel - 1].yield_today = sensor;
  }
  void set_channel_yield_total_sensor(uint8_t channel, sensor::Sensor *sensor) {
    channels_[channel - 1].yield_total = sensor;
  }
  void set_channel_irradiation_sensor(uint8_t channel, sensor::Sensor *sensor) {
    channels_[channel - 1].irradiation = sensor;
  }
  void set_channel_panel_power(uint8_t channel, uint16_t power) { channels_[channel - 1].panel_power = power; }

  // In W. With it, the power limit number is in watts. Checked against the hardware model.
  void set_rated_power(uint16_t rated_power) { rated_power_ = rated_power; }

  // Logs an error if the inverter reported a model with another rated power.
  void check_rated_power() const;

  uint64_t get_serial() const { return serial_; }
  uint64_t get_radio_id() const { return radio_id_; }
  const char *get_model_name() const { return model_name_; }
  const HmModelLayout &get_layout() const { return *layout_; }
  bool is_online() const { return online_; }
  bool is_producing() const { return producing_; }
  uint32_t get_last_seen() const { return last_seen_ms_; }
  const char *get_last_error() const { return last_error_; }

  bool poll_pending() const { return poll_pending_; }
  void queue_poll() { poll_pending_ = true; }
  void mark_poll_started() { poll_pending_ = false; }
  void publish_telemetry(const HmTelemetry &telemetry, uint32_t now);
  // Device info and the grid profile are asked for after a good telemetry record, until each part has
  // arrived once, the alarm log each time the inverter's event count has changed, and the power limit
  // every two minutes. Only the parts that have a sensor are. The radio module's versions are given up
  // after a few tries, as not every inverter may know them.
  void queue_missing_info(uint32_t now);
  bool info_pending() const {
    return firmware_info_pending_ || hardware_info_pending_ || rf_info_pending_ || alarm_log_pending_ ||
           power_limit_pending_ || grid_profile_pending_;
  }
  bool request_pending() const { return poll_pending_ || info_pending(); }
  // Data type, or HM_RF_INFO, of the next of these requests, which is then no longer pending.
  uint8_t take_info_request();
  void publish_firmware_info(const HmFirmwareInfo &info);
  void publish_hardware_info(const HmHardwareInfo &info);
  void publish_rf_info(const HmRfInfo &info);
  void publish_power_limit(float percent, uint32_t now);
  // Shows 100%, or the rated power, on the number until the limit is known: without a state it looks like 0%.
  void publish_default_power_limit() {
#ifdef USE_NUMBER
    PUBLISH_STATE(power_limit_number_, rated_power_ != 0 ? rated_power_ : 100.0f);
#endif
  }
  // Has the hub send it as soon as the radio is free. A newer limit replaces one that still waits.
  // NAN is ignored.
  void set_power_limit(float percent, bool persistent) { request_power_limit_(percent, false, persistent); }
  void set_power_limit_in_watts(float watts, bool persistent) { request_power_limit_(watts, true, persistent); }
  void queue_power_limit(HmPowerLimit limit) {
    new_power_limit_ = limit;
    new_power_limit_pending_ = true;
  }
  bool new_power_limit_pending() const { return new_power_limit_pending_; }
  // It is then no longer pending.
  HmPowerLimit take_new_power_limit() {
    new_power_limit_pending_ = false;
    return new_power_limit_;
  }
  // The inverter accepted a new power limit.
  void power_limit_accepted(const HmPowerLimit &limit, uint32_t now);
#ifdef USE_HOYMILES_LAST_ALARM
  // False if the record is not valid.
  bool publish_alarm_log(const uint8_t *record, uint8_t len);
  // Has it read again, so that the hub logs it. Only with the sensor.
  void request_alarm_log() { alarm_log_event_count_ = UINT32_MAX; }
#endif
  // Takes a valid record.
  void publish_grid_profile(const uint8_t *record);
  // Asks for it once more, with or without a sensor, so that the hub logs it.
  void request_grid_profile() { grid_profile_requested_ = true; }
  void mark_offline_if_expired(uint32_t now, uint32_t timeout_ms);
  void set_last_error(const char *error) { last_error_ = error; }
  // Only the CMT2300A reports RSSI.
  void publish_signal_strength(int8_t rssi_dbm) { PUBLISH_STATE(signal_strength_sensor_, rssi_dbm); }

 protected:
  void request_power_limit_(float value, bool watts, bool persistent);

  HoymilesDtuBase *parent_{nullptr};
  uint64_t serial_{0};
  uint64_t radio_id_{0};
  const char *model_name_{nullptr};
  const HmModelLayout *layout_{nullptr};
  bool online_{false};
  bool producing_{false};
  bool status_published_{false};
  bool poll_pending_{false};
  bool firmware_info_pending_{false};
  bool firmware_info_received_{false};
  bool hardware_info_pending_{false};
  bool hardware_info_received_{false};
  bool rf_info_pending_{false};
  uint8_t rf_info_tries_left_{5};  // 0 once received
  bool alarm_log_pending_{false};
  bool power_limit_pending_{false};  // to be read
  bool new_power_limit_pending_{false};
  HmPowerLimit new_power_limit_;
  bool grid_profile_requested_{false};
  bool grid_profile_pending_{false};
  bool grid_profile_received_{false};
  uint16_t event_count_{0};
#ifdef USE_HOYMILES_LAST_ALARM
  uint32_t alarm_log_event_count_{UINT32_MAX};  // event_count_ when the log was read, UINT32_MAX to read it
#endif
  uint16_t rated_power_{0};
  uint16_t reported_rated_power_{0};  // of its hardware model, 0 while not known
  uint32_t power_limit_ms_{0};        // when it was last read or set
  uint32_t power_limit_wait_ms_{0};   // from then until it is read again
  uint32_t last_seen_ms_{0};
  const char *last_error_{"never polled"};
  std::array<HmChannelSensors, HM_MAX_CHANNELS> channels_{};
};

}  // namespace esphome::hoymiles_dtu
