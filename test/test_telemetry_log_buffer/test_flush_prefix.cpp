#include <gtest/gtest.h>

#include "helpers/sensors/TelemetryLogBuffer.h"

using telemetry_log_detail::FlushPrefix;
using telemetry_log_detail::calculateFlushPrefix;

TEST(TelemetryLogBuffer, UsesStrandedEepromCapacityAtKnownBoundary) {
  // Reproduces the five-channel, 15-byte, stride-60 log that previously
  // stopped at 32,820 export bytes. At that point the EEPROM had 3,816 bytes
  // free and the RAM buffer held samples 1900..2170.
  FlushPrefix prefix = calculateFlushPrefix(
      271, 1900, 15, 60, 4, 1, 3816);

  EXPECT_EQ(253, prefix.sample_count);
  EXPECT_EQ(3811, prefix.stored_size);
  EXPECT_EQ(3811, prefix.logical_size);
}

TEST(TelemetryLogBuffer, ReachesEepromCapacityPlusRamTail) {
  constexpr uint32_t storage_capacity = 32760;
  constexpr uint16_t stored_header_size = 316;
  constexpr uint16_t export_header_size = 107;
  constexpr uint16_t buffer_capacity = 4096;
  constexpr uint16_t record_size = 15;
  constexpr uint16_t timestamp_stride = 60;

  uint32_t stored_size = stored_header_size;
  uint16_t buffered_size = 0;
  uint16_t buffered_samples = 0;
  uint32_t file_samples = 0;
  uint32_t sample_count = 0;

  while (true) {
    uint16_t sample_size =
        record_size + (sample_count % timestamp_stride == 0 ? 4 : 0);

    if ((uint32_t)buffered_size + sample_size > buffer_capacity) {
      FlushPrefix prefix = calculateFlushPrefix(
          buffered_samples, file_samples, record_size, timestamp_stride,
          4, 1, storage_capacity - stored_size);
      stored_size += prefix.stored_size;
      buffered_size -= prefix.stored_size;
      buffered_samples -= prefix.sample_count;
      file_samples += prefix.sample_count;

      if ((uint32_t)buffered_size + sample_size > buffer_capacity)
        break;
    }

    buffered_size += sample_size;
    buffered_samples++;
    sample_count++;
  }

  uint32_t export_size =
      export_header_size + (stored_size - stored_header_size) + buffered_size;
  EXPECT_EQ(2424, sample_count);
  EXPECT_EQ(32755, stored_size);
  EXPECT_EQ(4085, buffered_size);
  EXPECT_EQ(36631, export_size);
  EXPECT_LT(storage_capacity - stored_size, record_size);
}

TEST(TelemetryLogBuffer, NeverSplitsASample) {
  FlushPrefix prefix = calculateFlushPrefix(
      10, 1, 15, 60, 4, 1, 14);

  EXPECT_EQ(0, prefix.sample_count);
  EXPECT_EQ(0, prefix.stored_size);
  EXPECT_EQ(0, prefix.logical_size);
}

TEST(TelemetryLogBuffer, AccountsForTimestampAndStorageAlignment) {
  // Sample 59 is a normal 15-byte record stored as 16 bytes. Sample 60 has a
  // timestamp, so its 19 logical bytes occupy 20 stored bytes.
  FlushPrefix prefix = calculateFlushPrefix(
      3, 59, 15, 60, 4, 4, 36);

  EXPECT_EQ(2, prefix.sample_count);
  EXPECT_EQ(36, prefix.stored_size);
  EXPECT_EQ(34, prefix.logical_size);
}

TEST(TelemetryLogBuffer, RejectsInvalidLayout) {
  EXPECT_EQ(0, calculateFlushPrefix(5, 0, 15, 0, 4, 1, 100).sample_count);
  EXPECT_EQ(0, calculateFlushPrefix(5, 0, 15, 60, 4, 0, 100).sample_count);
}

int main(int argc, char** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
