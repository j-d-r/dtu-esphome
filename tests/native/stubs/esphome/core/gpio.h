// Stub: the native tests configure no pins, so these do nothing.
#pragma once

#include <cstdint>

namespace esphome {

namespace gpio {
enum InterruptType : uint8_t { INTERRUPT_RISING_EDGE, INTERRUPT_FALLING_EDGE };
enum Flags : uint8_t { FLAG_INPUT, FLAG_OUTPUT };
}  // namespace gpio

class GPIOPin {
 public:
  virtual ~GPIOPin() = default;
  virtual void setup() {}
  virtual void pin_mode(gpio::Flags) {}
  virtual bool digital_read() { return false; }
  virtual void digital_write(bool) {}
  virtual bool is_internal() { return false; }
};

class InternalGPIOPin : public GPIOPin {
 public:
  template<typename T> void attach_interrupt(void (*)(T *), T *, gpio::InterruptType) {}
};

}  // namespace esphome
