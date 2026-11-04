#pragma once

#include <Arduino.h>
#include "RotaryInput.h"

// Polling driver for a mechanical quadrature encoder such as a KY-040.
// CLK, DT and SW are expected to be active-low and are configured with the
// MCU's internal pull-ups. Connect the module to 3.3 V on 3.3 V boards.
class GpioRotaryInput : public RotaryInput {
public:
  static constexpr int8_t defaultButtonPin() {
#ifdef PIN_USER_BTN
    return PIN_USER_BTN;
#else
    return -1;
#endif
  }

  GpioRotaryInput(int8_t clkPin, int8_t dtPin,
                  int8_t buttonPin = defaultButtonPin(),
                  uint8_t transitionsPerDetent = 4,
                  bool reverse = false);

  bool begin() override;
  RotaryInputEvent poll() override;
  bool isReady() const override { return ready; }
  int buttonPin() const override { return button_pin; }
  bool isButtonPressed() const override;

private:
  RotaryInputEvent pollRotation();
  RotaryInputEvent pollButton();

  int8_t clk_pin;
  int8_t dt_pin;
  int8_t button_pin;
  uint8_t transitions_per_detent;
  bool reverse;
  bool ready = false;
  uint8_t previous_state = 0;
  int16_t transition_accumulator = 0;
  bool button_raw_pressed = false;
  bool button_pressed = false;
  bool button_long_press_sent = false;
  uint32_t button_changed_at = 0;
  uint32_t button_down_at = 0;
};
