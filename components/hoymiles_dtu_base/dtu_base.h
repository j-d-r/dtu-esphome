#pragma once

#include "inverter.h"
#include "protocol.h"
#include "esphome/components/text_sensor/text_sensor.h"
#include "esphome/core/component.h"
#include "esphome/core/gpio.h"
#include "esphome/core/helpers.h"

#include <array>
#include <vector>

namespace esphome::hoymiles_dtu {

// Radio-independent part of the DTU hub: polling, exchange state machine and decoding. Subclasses
// supply the TX/RX steps: HoymilesDtuRf24 (nRF24, HM) and HoymilesDtuCmt (CMT2300A, HMS).
class HoymilesDtuBase : public PollingComponent {
 public:
  void add_inverter(HoymilesInverter *inverter) {
    inverters_.push_back(inverter);
    inverter->set_parent(this);
  }
  SUB_TEXT_SENSOR(last_rx_payload)
  SUB_TEXT_SENSOR(last_radio_error)
  // Optional: only wakes the loop sooner, the radios poll the chip's flags anyway.
  void set_irq_pin(GPIOPin *pin) { irq_pin_ = pin; }
  void set_poll_without_time(bool poll_without_time) { poll_without_time_ = poll_without_time; }

  // Queued; sent on the next idle loop. The first goes to the first configured inverter.
  void set_power_limit(uint16_t percent, bool persistent) { inverters_.front()->set_power_limit(percent, persistent); }
  void set_inverter_power_limit(HoymilesInverter *inverter, HmPowerLimit limit);

  // Overrides must call the base.
  void setup() override;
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
    INFO,  // device info, radio module versions, alarm log, power limit or grid profile
    DEV_CONTROL,
  };

  void run_idle_(uint32_t now);
  // The inverter's pending INFO request if it has one, otherwise a telemetry poll.
  void start_request_(HoymilesInverter *inverter, uint32_t now);
  void start_power_limit_request_(HoymilesInverter *inverter, uint32_t now);
  void finish_request_(bool success, const char *error, uint32_t now);
  // Radio hooks. Overrides of begin_exchange must call the base.
  virtual void begin_exchange(ExchangeKind kind, HoymilesInverter *inverter);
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
  // Called once a record was published, e.g. to publish what the radio measured with it.
  virtual void record_published() {}
  void ingest_packet_(const uint8_t *packet, uint8_t len);
  // True once a record was published. A CRC16 failure sets record_crc_error_ (re-request); an
  // unusable record sets record_error_ (end the exchange, asking again would not help).
  bool process_response_(uint32_t now);
  // `len` excludes the CRC16. Both return false if the record is not usable.
  bool publish_telemetry_record_(const uint8_t *record, uint8_t len, uint32_t now);
  bool publish_info_record_(const uint8_t *record, uint8_t len, uint32_t now);
  // In hex, at level DEBUG.
  void log_record_(const char *name, const uint8_t *record, uint8_t len);
#ifdef USE_HOYMILES_LAST_ALARM
  void log_alarms_(const uint8_t *record, uint8_t len);
#endif
  // Finishes the exchange if it succeeded or cannot succeed; true when it did.
  bool finish_if_settled_(uint32_t now);
  bool is_rf_info_exchange_() const { return exchange_kind_ == ExchangeKind::INFO && request_data_type_ == HM_RF_INFO; }
  bool record_needs_retry_() const { return record_crc_error_ || (frames_.received() > 0 && !frames_.complete()); }
  const char *record_failure_reason_() const {
    if (record_crc_error_) {
      return "record CRC error";
    }
    return frames_.received() == 0 ? "no response" : "incomplete response";
  }
  const char *dev_ctrl_failure_reason_() const {
    return dev_ctrl_got_response_ ? "power-limit rejected" : "no confirmation";
  }
  void setup_irq_pin_(gpio::InterruptType edge);
  bool irq_attached_() const { return irq_pin_ != nullptr && irq_pin_->is_internal(); }
  static void irq_handler(HoymilesDtuBase *arg);
  bool record_retry_due_(uint8_t max_attempts);
  void publish_radio_error_(const char *error);
  // The next inverter for which `due` is true, from `index` on. Round-robin, so a slow inverter
  // cannot starve the others.
  HoymilesInverter *next_inverter_(size_t &index, bool (HoymilesInverter::*due)() const);
  void log_dtu_config_(const char *radio);

  std::vector<HoymilesInverter *> inverters_;
  size_t next_request_index_{0};
  size_t next_power_limit_index_{0};
  bool poll_without_time_{false};
  GPIOPin *irq_pin_{nullptr};
  uint32_t dtu_serial_{hm_generate_dtu_serial()};
  RequestState request_state_{RequestState::IDLE};
  ExchangeKind exchange_kind_{ExchangeKind::TELEMETRY};
  HoymilesInverter *active_inverter_{nullptr};
  uint32_t request_started_ms_{0};
  uint32_t rx_started_ms_{0};
  uint8_t rx_packet_count_{0};
  uint8_t invalid_frame_count_{0};
  uint8_t duplicate_frame_count_{0};
  bool record_crc_error_{false};
  const char *record_error_{nullptr};
  uint8_t tx_attempt_{0};      // resends after no reply
  uint8_t record_attempt_{0};  // re-requests of an incomplete record
  const char *tx_result_{"not sent"};
  HighFrequencyLoopRequester high_freq_;
  HmPacket request_;
  uint8_t request_data_type_{HM_REAL_TIME_RUN_DATA_DEBUG};
  HmPowerLimit power_limit_;  // the one being sent
  bool dev_ctrl_got_response_{false};
  bool dev_ctrl_confirmed_{false};
  bool rf_info_received_{false};
  HmFrameAssembler frames_;
};

}  // namespace esphome::hoymiles_dtu
