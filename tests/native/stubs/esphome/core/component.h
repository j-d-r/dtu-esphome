// Stub of ESPHome's Component: just the state the hubs change and the tests look at.
#pragma once

#include "esphome/core/log.h"

#include <cstdint>

namespace esphome {

class Component {
 public:
  virtual ~Component() = default;
  virtual void setup() {}
  virtual void loop() {}
  virtual void dump_config() {}

  void enable_loop() { loop_enabled_ = true; }
  void enable_loop_soon_any_context() { loop_enabled_ = true; }
  void disable_loop() { loop_enabled_ = false; }
  void mark_failed(const LogString *) { failed_ = true; }
  bool is_failed() const { return failed_; }
  bool setup_check(bool ok, const LogString *message) {
    if (!ok) {
      mark_failed(message);
    }
    return ok;
  }
  // Counted on the transition only, which is when ESPHome logs it.
  void status_set_warning(const LogString *) {
    if (!warning_) {
      warning_count_++;
    }
    warning_ = true;
  }
  void status_clear_warning() { warning_ = false; }

  bool test_loop_enabled() const { return loop_enabled_; }
  bool test_warning() const { return warning_; }
  int test_warning_count() const { return warning_count_; }

 protected:
  bool loop_enabled_{true};
  bool failed_{false};
  bool warning_{false};
  int warning_count_{0};
};

class PollingComponent : public Component {
 public:
  virtual void update() = 0;
  void set_update_interval(uint32_t interval_ms) { update_interval_ms_ = interval_ms; }
  uint32_t get_update_interval() const { return update_interval_ms_; }

 protected:
  uint32_t update_interval_ms_{15000};
};

}  // namespace esphome
