#pragma once

#include "protocol.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/text_sensor/text_sensor.h"
#include "esphome/core/component.h"
#include "esphome/core/gpio.h"
#include "esphome/core/helpers.h"

#include <array>
#include <cstring>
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
  void set_model(HmModel model) { model_ = model; }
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
  void set_channel_dc_voltage_sensor(uint8_t channel, sensor::Sensor *sensor);
  void set_channel_dc_current_sensor(uint8_t channel, sensor::Sensor *sensor);
  void set_channel_dc_power_sensor(uint8_t channel, sensor::Sensor *sensor);
  void set_channel_yield_today_sensor(uint8_t channel, sensor::Sensor *sensor);

  uint64_t get_serial() const { return serial_; }
  uint64_t get_radio_id() const { return radio_id_; }
  HmModel get_model() const { return model_; }
  HmStatus get_status() const { return status_; }
  uint32_t get_last_seen() const { return last_seen_ms_; }
  const char *get_last_error() const { return last_error_; }

  // One telemetry poll per update interval: update() queues every inverter, and the hub's loop
  // drains the queue one exchange at a time.
  bool poll_pending() const { return poll_pending_; }
  void queue_poll() { poll_pending_ = true; }
  void mark_poll_started() { poll_pending_ = false; }
  void publish_telemetry(const HmTelemetry &telemetry, uint32_t now);
  void mark_offline_if_expired(uint32_t now, uint32_t timeout_ms);
  void set_last_error(const char *error) { last_error_ = error; }
  // Received signal strength of the last accepted reply, in dBm. Only the CMT2300A reports it; the
  // nRF24 has no per-packet RSSI, so its hub never calls this.
  void publish_signal_strength(int8_t rssi_dbm);

 protected:
  void publish_status_();
  void set_channel_sensor_(uint8_t channel, sensor::Sensor *HmChannelSensors::*field, sensor::Sensor *sensor);

  uint64_t serial_{0};
  uint64_t radio_id_{0};
  HmModel model_{HM_1500};
  HmStatus status_{OFFLINE};
  bool status_published_{false};
  bool poll_pending_{false};
  uint32_t last_seen_ms_{0};
  const char *last_error_{"never polled"};
  std::array<HmChannelSensors, HM_MAX_CHANNELS> channels_{};
};

// Radio-independent half of the DTU hub: the inverter list, the poll scheduler, the request
// builders, fragment collection/decoding, the queued power-limit command, and every published
// entity, and the exchange state machine that loop() runs. The radio-specific halves derive from
// it and supply the TX/RX steps: HoymilesDtuRf24 (nRF24, HM models) and HoymilesDtuCmt (CMT2300A,
// HMS models).
class HoymilesDtuBase : public PollingComponent {
 public:
  void add_inverter(HoymilesDtuInverter *inverter) { inverters_.push_back(inverter); }
  SUB_TEXT_SENSOR(last_rx_payload)
  SUB_TEXT_SENSOR(last_radio_error)
  // Optional radio IRQ line. It only wakes the loop promptly; both radios poll the chip's own flags,
  // so reception works without it.
  void set_irq_pin(GPIOPin *pin) { irq_pin_ = pin; }
  // Poll even while the clock is not set, sending the uptime as the time.
  void set_poll_without_time(bool poll_without_time) { poll_without_time_ = poll_without_time; }

  // Queue an active-power-limit DevControl exchange for the first configured inverter. The radio's
  // state machine picks it up on the next idle loop, so this never blocks or transmits inline.
  void radio_set_power_limit(uint16_t percent, bool persistent);

  // Once per update interval: mark inverters that stopped answering offline, queue a poll of every
  // inverter (once the clock is set), and wake loop(). Only one exchange can be in flight, so loop() polls them back to
  // back; a poll still queued from the previous cycle (radio busy the whole time) simply stays queued. The radio hubs
  // disable their loop while there is nothing to do, so whatever queues work wakes it.
  void update() override;
  // A failed radio marks the component failed in setup(), which stops loop() for good.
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

  // The idle step of loop(): a queued power limit first, then the next due inverter poll. With
  // neither pending the loop is disabled until update() or an action wakes it.
  void run_idle_(uint32_t now);
  // Start a telemetry poll of `inverter` / a DevControl power-limit exchange with the first inverter.
  void start_request_(HoymilesDtuInverter *inverter, uint32_t now);
  void start_power_limit_request_(uint32_t now);
  // End a telemetry or DevControl exchange: log it, report a failure where it belongs (the radio
  // error sensor for DevControl, the inverter's last error otherwise), drop the exchange target,
  // release the high-frequency loop, stop the radio, and go idle.
  void finish_request_(bool success, const char *error, uint32_t now);
  // Radio hooks for the shared exchange flow.
  // Clear the per-exchange fragment/counter state, adopt `inverter` as the exchange target, and keep
  // the loop at full speed. A radio overrides it to add its own per-exchange setup.
  virtual void begin_exchange(ExchangeKind kind, HoymilesDtuInverter *inverter);
  // Send request_ (again) and set request_state_ to TX_WAIT. The first transmission of an exchange goes
  // through transmit_first_request, which a radio overrides when it needs a preamble (the CMT2300A's
  // channel change).
  virtual void transmit_request(uint32_t now) = 0;
  virtual void transmit_first_request(uint32_t now) { transmit_request(now); }
  // The loop() steps while a transmission is in flight / while the receive window is open.
  virtual void poll_tx(uint32_t now) = 0;
  virtual void poll_rx(uint32_t now) = 0;
  // The radio-specific telemetry exchange log line, and stopping the receiver, for finish_request_.
  // A completed exchange logs at DEBUG (the telemetry line already reports it at INFO), a failure at
  // WARN unless it is a repeat (repeated_failure_).
  virtual void log_exchange_summary(bool success, const char *error, uint32_t now) = 0;
  virtual void stop_radio() = 0;
  // Build the realtime-data request for `inverter` into request_/request_len_. Uses wall-clock time
  // when it is available, else uptime seconds (poll_without_time_). Returns false when the build failed.
  bool build_telemetry_request_(HoymilesDtuInverter *inverter, uint32_t now);
  // Build the queued active-power-limit request for `inverter` into request_/request_len_.
  bool build_power_limit_request_(HoymilesDtuInverter *inverter);
  // Account for one received packet: publish the raw-payload diagnostic, then either check it as a
  // DevControl confirmation or parse/deduplicate it as a realtime fragment.
  void ingest_packet_(const uint8_t *packet, uint8_t len);
  // Assemble the collected fragments, decode them for the active inverter's model, and publish.
  // Returns true only once a complete, decodable record has been published. A record that fails its
  // CRC16 is dropped and flagged (record_crc_error_) so the radio re-requests it. A complete record that
  // cannot be used sets record_error_: asking again would not help, so the radio ends the exchange.
  bool process_response_(uint32_t now);
  // True when the inverter answered but the record is not usable yet: fragments are missing, or the
  // assembled record failed its CRC16. The radio re-requests the record in that case.
  bool record_needs_retry_() const {
    return record_crc_error_ || (frame_count_ > 0 && frame_count_ < expected_frames_);
  }
  // Why a telemetry exchange ended without a record, for finish_request_.
  const char *record_failure_reason_() const {
    if (record_crc_error_) {
      return "record CRC error";
    }
    return frame_count_ == 0 ? "no response" : "incomplete response";
  }
  // True when a failed telemetry exchange ends for the same reason as the active inverter's previous
  // one. Such a repeat logs at DEBUG, so an inverter that is off for the night logs one warning
  // rather than one per poll.
  bool repeated_failure_(const char *error) const { return strcmp(active_inverter_->get_last_error(), error) == 0; }
  // Why a DevControl exchange failed, and how its outcome reads in the exchange log.
  const char *dev_ctrl_failure_reason_() const {
    return dev_ctrl_got_response_ ? "power-limit rejected" : "no confirmation";
  }
  const char *dev_ctrl_outcome_(bool success) const {
    if (success) {
      return "ACCEPTED by inverter";
    }
    return dev_ctrl_got_response_ ? "REJECTED" : "no confirmation frame";
  }
  // Set up the IRQ pin and attach a wake-the-loop interrupt on `edge`. Returns whether an interrupt
  // is attached; false when no pin is configured or it is not an internal GPIO.
  bool setup_irq_pin_(gpio::InterruptType edge);
  bool irq_attached_() const { return irq_pin_ != nullptr && irq_pin_->is_internal(); }
  static void irq_handler(HoymilesDtuBase *arg);
  // At an RX timeout with a record that needs re-requesting (record_needs_retry_), count one
  // re-request against `max_attempts` and log it. True when the caller should re-transmit.
  bool record_retry_due_(uint8_t max_attempts);
  void publish_radio_error_(const char *error);
  // The next inverter waiting for a poll, or nullptr. Continues after the one returned last, so slow
  // inverters at the top of the list cannot keep the others from being polled.
  HoymilesDtuInverter *next_due_inverter_();
  // The shared tail of dump_config(); `radio` names the chip ("nRF24", "CMT2300A").
  void log_dtu_config_(const char *radio);

  std::vector<HoymilesDtuInverter *> inverters_;
  size_t next_inverter_{0};  // where next_due_inverter_ starts looking
  bool poll_without_time_{false};
  GPIOPin *irq_pin_{nullptr};
  // Derived from the chip MAC, like Ahoy; every request carries it as the sender address.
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
  uint8_t tx_attempt_{0};              // retransmits of the request when nothing came back, within one poll
  uint8_t record_attempt_{0};          // whole-record re-requests when fragments are missing
  const char *tx_result_{"not sent"};  // how the last transmission ended, for the exchange log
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
