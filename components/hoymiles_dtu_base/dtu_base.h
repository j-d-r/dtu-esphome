#pragma once

#include "protocol.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/text_sensor/text_sensor.h"
#include "esphome/core/component.h"
#include "esphome/core/gpio.h"
#include "esphome/core/helpers.h"

#include <array>
#include <vector>

namespace esphome::hoymiles_dtu {

struct HmChannelSensors {
  sensor::Sensor *dc_voltage{nullptr};
  sensor::Sensor *dc_current{nullptr};
  sensor::Sensor *dc_power{nullptr};
  sensor::Sensor *yield_today{nullptr};
};

class HoymilesDtuInverter {
 public:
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
  SUB_SENSOR(temperature)
  SUB_SENSOR(yield_today)
  SUB_SENSOR(yield_total)
  SUB_SENSOR(signal_strength)
  SUB_TEXT_SENSOR(status)
  SUB_TEXT_SENSOR(last_seen)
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

  uint64_t get_serial() const { return serial_; }
  uint64_t get_radio_id() const { return radio_id_; }
  const char *get_model_name() const { return model_name_; }
  const HmModelLayout &get_layout() const { return *layout_; }
  HmStatus get_status() const { return status_; }
  uint32_t get_last_seen() const { return last_seen_ms_; }
  const char *get_last_error() const { return last_error_; }

  bool poll_pending() const { return poll_pending_; }
  void queue_poll() { poll_pending_ = true; }
  void mark_poll_started() { poll_pending_ = false; }
  void publish_telemetry(const HmTelemetry &telemetry, uint32_t now);
  void mark_offline_if_expired(uint32_t now, uint32_t timeout_ms);
  void set_last_error(const char *error) { last_error_ = error; }
  // Only the CMT2300A reports RSSI.
  void publish_signal_strength(int8_t rssi_dbm);

 protected:
  void publish_status_();

  uint64_t serial_{0};
  uint64_t radio_id_{0};
  const char *model_name_{nullptr};
  const HmModelLayout *layout_{nullptr};
  HmStatus status_{OFFLINE};
  bool status_published_{false};
  bool poll_pending_{false};
  uint32_t last_seen_ms_{0};
  const char *last_error_{"never polled"};
  std::array<HmChannelSensors, HM_MAX_CHANNELS> channels_{};
};

// Radio-independent part of the DTU hub: polling, exchange state machine and decoding. Subclasses
// supply the TX/RX steps: HoymilesDtuRf24 (nRF24, HM) and HoymilesDtuCmt (CMT2300A, HMS).
class HoymilesDtuBase : public PollingComponent {
 public:
  void add_inverter(HoymilesDtuInverter *inverter) { inverters_.push_back(inverter); }
  SUB_TEXT_SENSOR(last_rx_payload)
  SUB_TEXT_SENSOR(last_radio_error)
  // Optional: only wakes the loop sooner, the radios poll the chip's flags anyway.
  void set_irq_pin(GPIOPin *pin) { irq_pin_ = pin; }
  void set_poll_without_time(bool poll_without_time) { poll_without_time_ = poll_without_time; }

  // Queued; sent to the first configured inverter on the next idle loop.
  void radio_set_power_limit(uint16_t percent, bool persistent);

  // Queues a poll of every inverter; loop() runs them one exchange at a time and disables itself
  // when idle, so anything that queues work must enable it.
  void update() override;
  void loop() override;

 protected:
  enum class RequestState : uint8_t {
    IDLE,
    TX_WAIT,
    RX_ACTIVE,
  };
  enum class ExchangeKind : uint8_t {
    TELEMETRY,
    DEV_CONTROL,
  };

  void run_idle_(uint32_t now);
  void start_request_(HoymilesDtuInverter *inverter, uint32_t now);
  void start_power_limit_request_(uint32_t now);
  void finish_request_(bool success, const char *error, uint32_t now);
  // Radio hooks. Overrides of begin_exchange must call the base.
  virtual void begin_exchange(ExchangeKind kind, HoymilesDtuInverter *inverter);
  // Sends request_ and sets request_state_ to TX_WAIT. transmit_first_request lets a radio send a
  // preamble first (the CMT2300A's channel change).
  virtual void transmit_request(uint32_t now) = 0;
  virtual void transmit_first_request(uint32_t now) { transmit_request(now); }
  virtual void poll_tx(uint32_t now) = 0;
  virtual void poll_rx(uint32_t now) = 0;
  // DEBUG on success (the telemetry line is INFO), WARN on failure. Skipped for a repeated failure.
  virtual void log_exchange_summary(bool success, const char *error, uint32_t now) = 0;
  virtual void stop_radio() = 0;
  // HMS inverters encode a power limit differently.
  virtual bool is_hms() const = 0;
  void ingest_packet_(const uint8_t *packet, uint8_t len);
  // True once a record was published. A CRC16 failure sets record_crc_error_ (re-request); an
  // unusable record sets record_error_ (end the exchange, asking again would not help).
  bool process_response_(uint32_t now);
  bool record_needs_retry_() const {
    return record_crc_error_ || (frame_count_ > 0 && frame_count_ < expected_frames_);
  }
  const char *record_failure_reason_() const {
    if (record_crc_error_) {
      return "record CRC error";
    }
    return frame_count_ == 0 ? "no response" : "incomplete response";
  }
  const char *dev_ctrl_failure_reason_() const {
    return dev_ctrl_got_response_ ? "power-limit rejected" : "no confirmation";
  }
  void setup_irq_pin_(gpio::InterruptType edge);
  bool irq_attached_() const { return irq_pin_ != nullptr && irq_pin_->is_internal(); }
  static void irq_handler(HoymilesDtuBase *arg);
  bool record_retry_due_(uint8_t max_attempts);
  void publish_radio_error_(const char *error);
  // Round-robin, so a slow inverter cannot starve the others.
  HoymilesDtuInverter *next_due_inverter_();
  void log_dtu_config_(const char *radio);

  std::vector<HoymilesDtuInverter *> inverters_;
  size_t next_inverter_{0};
  bool poll_without_time_{false};
  GPIOPin *irq_pin_{nullptr};
  uint32_t dtu_serial_{hm_generate_dtu_serial()};
  RequestState request_state_{RequestState::IDLE};
  ExchangeKind exchange_kind_{ExchangeKind::TELEMETRY};
  HoymilesDtuInverter *active_inverter_{nullptr};
  uint32_t request_started_ms_{0};
  uint32_t rx_started_ms_{0};
  uint8_t expected_frames_{HM_MAX_FRAME_COUNT};
  uint8_t frame_count_{0};
  uint8_t rx_packet_count_{0};
  uint8_t invalid_frame_count_{0};
  uint8_t duplicate_frame_count_{0};
  bool record_crc_error_{false};
  const char *record_error_{nullptr};
  uint8_t tx_attempt_{0};      // resends after no reply
  uint8_t record_attempt_{0};  // re-requests of an incomplete record
  const char *tx_result_{"not sent"};
  HighFrequencyLoopRequester high_freq_;
  uint8_t request_[32]{};
  uint8_t request_len_{0};
  bool power_limit_pending_{false};
  uint16_t power_limit_percent_{100};
  bool power_limit_persistent_{true};
  bool dev_ctrl_got_response_{false};
  bool dev_ctrl_confirmed_{false};
  std::array<HmFrame, HM_MAX_FRAME_COUNT> frames_{};
};

}  // namespace esphome::hoymiles_dtu
