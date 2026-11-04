#pragma once

#include <cstdint>
#include <cmath>
#include "Stream.h"

inline uint32_t g_mock_millis = 0;
inline int g_mock_pin_levels[128] = {};
inline int g_mock_pin_modes[128] = {};

constexpr int LOW = 0;
constexpr int HIGH = 1;
constexpr int INPUT = 0;
constexpr int INPUT_PULLUP = 2;
constexpr int INPUT_PULLDOWN = 3;

inline void pinMode(int pin, int mode) {
  g_mock_pin_modes[pin] = mode;
}

inline int digitalRead(int pin) {
  return g_mock_pin_levels[pin];
}

using std::isnan;

inline uint32_t millis() {
  return g_mock_millis;
}

inline void delay(uint32_t ms) {
  g_mock_millis += ms;
}
