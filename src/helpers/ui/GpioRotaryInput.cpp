#include "GpioRotaryInput.h"

namespace {
// Signed movement for (previous AB << 2) | current AB. Invalid transitions
// produce zero, so contact bounce normally cancels rather than adding steps.
constexpr int8_t QUADRATURE_TRANSITIONS[16] = {
   0, -1,  1,  0,
   1,  0,  0, -1,
  -1,  0,  0,  1,
   0,  1, -1,  0,
};

constexpr uint32_t BUTTON_DEBOUNCE_MILLIS = 25;
constexpr uint32_t BUTTON_LONG_PRESS_MILLIS = 1200;
}

GpioRotaryInput::GpioRotaryInput(int8_t clkPin, int8_t dtPin,
                               int8_t buttonPin,
                               uint8_t transitionsPerDetent,
                               bool reverseDirection)
  : clk_pin(clkPin),
    dt_pin(dtPin),
    button_pin(buttonPin),
    transitions_per_detent(transitionsPerDetent == 0 ? 1 : transitionsPerDetent),
    reverse(reverseDirection) { }

bool GpioRotaryInput::begin() {
  ready = false;
  transition_accumulator = 0;
  button_pressed = false;
  button_long_press_sent = false;

  if (clk_pin < 0 || dt_pin < 0) {
    return false;
  }

  pinMode(clk_pin, INPUT_PULLUP);
  pinMode(dt_pin, INPUT_PULLUP);
  if (button_pin >= 0) {
    pinMode(button_pin, INPUT_PULLUP);
    button_raw_pressed = digitalRead(button_pin) == LOW;
    button_changed_at = millis();
  }

  previous_state = (digitalRead(clk_pin) ? 0x02 : 0x00) |
                   (digitalRead(dt_pin) ? 0x01 : 0x00);
  ready = true;
  return true;
}

RotaryInputEvent GpioRotaryInput::poll() {
  if (!ready && !begin()) {
    return RotaryInputEvent::None;
  }

  // Prefer a button action if it coincides with a completed detent. The next
  // poll still starts from the current AB state, preventing a phantom step.
  RotaryInputEvent rotation_event = pollRotation();
  if (button_pin >= 0) {
    RotaryInputEvent button_event = pollButton();
    if (button_event != RotaryInputEvent::None) {
      return button_event;
    }
  }

  return rotation_event;
}

bool GpioRotaryInput::isButtonPressed() const {
  return button_pin >= 0 && digitalRead(button_pin) == LOW;
}

RotaryInputEvent GpioRotaryInput::pollButton() {
  uint32_t now = millis();
  bool pressed = digitalRead(button_pin) == LOW;
  if (pressed != button_raw_pressed) {
    button_raw_pressed = pressed;
    button_changed_at = now;
  }

  if (button_raw_pressed != button_pressed &&
      (uint32_t)(now - button_changed_at) >= BUTTON_DEBOUNCE_MILLIS) {
    button_pressed = button_raw_pressed;
    if (button_pressed) {
      button_down_at = button_changed_at;
      button_long_press_sent = false;
    } else if (!button_long_press_sent) {
      return (uint32_t)(button_changed_at - button_down_at) >= BUTTON_LONG_PRESS_MILLIS
          ? RotaryInputEvent::LongPress : RotaryInputEvent::Select;
    }
  }

  if (button_pressed && button_raw_pressed && !button_long_press_sent &&
      (uint32_t)(now - button_down_at) >= BUTTON_LONG_PRESS_MILLIS) {
    button_long_press_sent = true;
    return RotaryInputEvent::LongPress;
  }

  return RotaryInputEvent::None;
}

RotaryInputEvent GpioRotaryInput::pollRotation() {
  uint8_t current_state = (digitalRead(clk_pin) ? 0x02 : 0x00) |
                          (digitalRead(dt_pin) ? 0x01 : 0x00);
  if (current_state == previous_state) {
    return RotaryInputEvent::None;
  }

  uint8_t old_state = previous_state;
  int8_t movement = QUADRATURE_TRANSITIONS[(old_state << 2) | current_state];
  previous_state = current_state;

  if (movement == 0) {
    transition_accumulator = 0;
    return RotaryInputEvent::None;
  }

  transition_accumulator += reverse ? -movement : movement;
  if (transition_accumulator >= transitions_per_detent) {
    transition_accumulator = 0;
    return RotaryInputEvent::Next;
  }
  if (transition_accumulator <= -transitions_per_detent) {
    transition_accumulator = 0;
    return RotaryInputEvent::Prev;
  }

  return RotaryInputEvent::None;
}
