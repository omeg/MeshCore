#pragma once

#include <initializer_list>
#include <stdint.h>
#include <string.h>

#define LPP_DIGITAL_INPUT 0
#define LPP_DIGITAL_OUTPUT 1
#define LPP_ANALOG_INPUT 2
#define LPP_ANALOG_OUTPUT 3
#define LPP_GENERIC_SENSOR 100
#define LPP_LUMINOSITY 101
#define LPP_PRESENCE 102
#define LPP_TEMPERATURE 103
#define LPP_RELATIVE_HUMIDITY 104
#define LPP_ACCELEROMETER 113
#define LPP_BAROMETRIC_PRESSURE 115
#define LPP_VOLTAGE 116
#define LPP_CURRENT 117
#define LPP_FREQUENCY 118
#define LPP_PERCENTAGE 120
#define LPP_ALTITUDE 121
#define LPP_CONCENTRATION 125
#define LPP_POWER 128
#define LPP_DISTANCE 130
#define LPP_ENERGY 131
#define LPP_DIRECTION 132
#define LPP_UNIXTIME 133
#define LPP_GYROMETER 134
#define LPP_COLOUR 135
#define LPP_GPS 136
#define LPP_SWITCH 142

class CayenneLPP {
public:
  explicit CayenneLPP(uint8_t max_size)
      : _max_size(max_size), _size(0) {
    memset(_buffer, 0, sizeof(_buffer));
  }

  void reset() { _size = 0; }
  uint8_t getSize() const { return _size; }
  uint8_t* getBuffer() { return _buffer; }
  const uint8_t* getBuffer() const { return _buffer; }

  bool addRaw(uint8_t channel, uint8_t type,
              std::initializer_list<uint8_t> bytes) {
    if ((uint16_t)_size + 2u + bytes.size() > _max_size)
      return false;

    _buffer[_size++] = channel;
    _buffer[_size++] = type;
    for (uint8_t value : bytes)
      _buffer[_size++] = value;
    return true;
  }

private:
  uint8_t _buffer[255];
  uint8_t _max_size;
  uint8_t _size;
};
