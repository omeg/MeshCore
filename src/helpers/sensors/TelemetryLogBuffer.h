#pragma once

#include <stdint.h>

namespace telemetry_log_detail {

struct FlushPrefix {
  uint16_t stored_size;
  uint16_t logical_size;
  uint16_t sample_count;
};

inline constexpr uint16_t alignUp(uint16_t value, uint8_t alignment) {
  if (alignment <= 1)
    return value;

  uint16_t mask = (uint16_t)(alignment - 1u);
  return (uint16_t)((value + mask) & (uint16_t)~mask);
}

// Return the largest leading run of complete samples that fits in
// max_stored_bytes. The timestamp prefix and per-record storage alignment must
// match the rules used when the samples were serialized into the RAM buffer.
inline FlushPrefix calculateFlushPrefix(uint16_t buffered_sample_count,
                                        uint32_t first_sample_index,
                                        uint16_t record_size,
                                        uint16_t timestamp_stride,
                                        uint8_t timestamp_size,
                                        uint8_t alignment,
                                        uint32_t max_stored_bytes) {
  FlushPrefix prefix = { 0, 0, 0 };
  if (record_size == 0 || timestamp_stride == 0 || timestamp_size == 0
      || alignment == 0)
    return prefix;

  for (uint16_t i = 0; i < buffered_sample_count; i++) {
    uint32_t sample_index = first_sample_index + i;
    uint16_t logical_size = record_size;
    if (sample_index % timestamp_stride == 0)
      logical_size += timestamp_size;

    uint16_t stored_size = alignUp(logical_size, alignment);
    if ((uint32_t)prefix.stored_size + stored_size > max_stored_bytes)
      break;

    prefix.stored_size += stored_size;
    prefix.logical_size += logical_size;
    prefix.sample_count++;
  }

  return prefix;
}

} // namespace telemetry_log_detail
