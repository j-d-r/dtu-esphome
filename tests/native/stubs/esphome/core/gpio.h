// Stub: the native tests configure no pins.
#pragma once

#include <cstdint>

namespace esphome {

namespace gpio {
enum InterruptType : uint8_t { INTERRUPT_RISING_EDGE, INTERRUPT_FALLING_EDGE };
}  // namespace gpio

class GPIOPin {
 public:
  virtual ~GPIOPin() = default;
  virtual void setup() {}
  virtual bool is_internal() { return false; }
};

class InternalGPIOPin : public GPIOPin {
 public:
  template<typename T> void attach_interrupt(void (*)(T *), T *, gpio::InterruptType) {}
};

}  // namespace esphome
