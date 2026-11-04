#pragma once

#include <Arduino.h>

enum class RotaryInputEvent : uint8_t {
  None,
  Next,
  Prev,
  Select,
  LongPress,
};

class RotaryInput {
public:
  virtual ~RotaryInput() = default;

  virtual bool begin() = 0;
  virtual RotaryInputEvent poll() = 0;
  virtual bool isReady() const = 0;

  // Returns -1 when the rotary device does not provide a push button.
  // UITask uses this to avoid polling the same physical button twice when
  // an encoder's switch is also configured as PIN_USER_BTN.
  virtual int buttonPin() const { return -1; }
  virtual bool isButtonPressed() const { return false; }
};
