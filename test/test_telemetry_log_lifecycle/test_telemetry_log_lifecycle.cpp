#include <gtest/gtest.h>

#include <memory>
#include <stdint.h>
#include <string.h>
#include <vector>

#include "helpers/sensors/TelemetryLog.h"

namespace {

class BoundedStorage : public TelemetryStorage {
public:
  explicit BoundedStorage(uint32_t capacity, uint8_t alignment = 1)
      : capacity(capacity), alignment(alignment) {}

  uint32_t getRequiredAlignment() const override { return alignment; }

  bool initialize() override {
    initialize_calls++;
    if (fail_initialize)
      return false;

    data.clear();
    return true;
  }

  uint32_t getDataSize() override { return data.size(); }

  bool read(uint32_t offset, uint32_t size, void* buffer) override {
    if (!buffer || (uint64_t)offset + size > data.size())
      return false;

    memcpy(buffer, data.data() + offset, size);
    return true;
  }

  bool append(uint32_t size, const void* buffer) override {
    append_calls++;
    if (fail_appends || !buffer || size == 0
        || (uint64_t)data.size() + size > capacity)
      return false;

    const uint8_t* bytes = static_cast<const uint8_t*>(buffer);
    data.insert(data.end(), bytes, bytes + size);
    return true;
  }

  uint32_t getCapacity() const override { return capacity; }

  const uint32_t capacity;
  const uint8_t alignment;
  bool fail_initialize = false;
  bool fail_appends = false;
  uint32_t initialize_calls = 0;
  uint32_t append_calls = 0;
  std::vector<uint8_t> data;
};

void populateVoltageSample(CayenneLPP& sample) {
  sample.reset();
  ASSERT_TRUE(sample.addRaw(1, LPP_VOLTAGE, { 0x01, 0x90 }));
}

void populateObservedSample(CayenneLPP& sample) {
  sample.reset();

  ASSERT_TRUE(sample.addRaw(1, LPP_VOLTAGE, { 0x01, 0x90 }));
  ASSERT_TRUE(sample.addRaw(1, LPP_TEMPERATURE, { 0x00, 0xc8 }));

  ASSERT_TRUE(sample.addRaw(2, LPP_TEMPERATURE, { 0x00, 0xc8 }));
  ASSERT_TRUE(sample.addRaw(2, LPP_BAROMETRIC_PRESSURE, { 0x27, 0x10 }));
  ASSERT_TRUE(sample.addRaw(2, LPP_RELATIVE_HUMIDITY, { 100 }));

  ASSERT_TRUE(sample.addRaw(3, LPP_VOLTAGE, { 0x01, 0x90 }));
  ASSERT_TRUE(sample.addRaw(3, LPP_CURRENT, { 0x00, 0x64 }));

  ASSERT_TRUE(sample.addRaw(4, LPP_LUMINOSITY, { 0x00, 0x64 }));
  ASSERT_TRUE(sample.addRaw(5, LPP_DIGITAL_INPUT, { 1 }));
}

std::vector<uint8_t> readLiveLog(const TelemetryLog& log) {
  std::vector<uint8_t> result(log.getTotalSize());
  uint32_t bytes_read = 0;
  EXPECT_TRUE(log.readRange(0, result.data(), result.size(), &bytes_read));
  EXPECT_EQ(result.size(), bytes_read);
  return result;
}

bool stopLikeMyMesh(std::unique_ptr<TelemetryLog>& log, bool force) {
  if (!log)
    return false;

  bool clean = log->stop();
  if (!clean && !force)
    return false;

  log.reset();
  return clean;
}

} // namespace

TEST(TelemetryLogLifecycle, CleanStopFlushesAndIsIdempotent) {
  BoundedStorage storage(2048);
  CayenneLPP sample(64);
  populateVoltageSample(sample);

  TelemetryLog log(&storage, TELEMETRY_TYPE_VOLTAGE, 60, 4);
  ASSERT_TRUE(log.start(sample));
  for (uint32_t i = 0; i < 10; i++)
    ASSERT_TRUE(log.update(1700000000u + i * 60u, sample));

  std::vector<uint8_t> expected = readLiveLog(log);
  ASSERT_TRUE(log.stop());
  EXPECT_EQ(0, log.getBufferedSampleCount());
  EXPECT_EQ(expected, readLiveLog(log));
  EXPECT_TRUE(log.stop());

  uint32_t offline_size = 0;
  ASSERT_TRUE(TelemetryLog::getSizeOffline(&storage, &offline_size));
  EXPECT_EQ(expected.size(), offline_size);
}

TEST(TelemetryLogLifecycle, StopUsesPartialCapacityButKeepsUnflushedTail) {
  // Header is 316 stored bytes. Seven more bytes fit the first timestamped
  // voltage record (5 bytes) and two ordinary records.
  BoundedStorage storage(323);
  CayenneLPP sample(64);
  populateVoltageSample(sample);

  TelemetryLog log(&storage, TELEMETRY_TYPE_VOLTAGE, 60, 4);
  ASSERT_TRUE(log.start(sample));
  for (uint32_t i = 0; i < 10; i++)
    ASSERT_TRUE(log.update(1700000000u + i * 60u, sample));

  std::vector<uint8_t> expected = readLiveLog(log);
  EXPECT_FALSE(log.stop());
  EXPECT_EQ(323, storage.getDataSize());
  EXPECT_EQ(7, log.getBufferedSampleCount());
  EXPECT_EQ(15, log.getBufferedSize());
  EXPECT_EQ(expected, readLiveLog(log));

  uint32_t offline_size = 0;
  ASSERT_TRUE(TelemetryLog::getSizeOffline(&storage, &offline_size));
  EXPECT_LT(offline_size, log.getTotalSize());

  uint32_t append_calls = storage.append_calls;
  EXPECT_FALSE(log.stop());
  EXPECT_EQ(append_calls, storage.append_calls);
  EXPECT_EQ(expected, readLiveLog(log));
}

TEST(TelemetryLogLifecycle, StopSucceedsWhenFinalBatchExactlyFits) {
  BoundedStorage storage(338); // 316-byte header + 22-byte body
  CayenneLPP sample(64);
  populateVoltageSample(sample);

  TelemetryLog log(&storage, TELEMETRY_TYPE_VOLTAGE, 60, 4);
  ASSERT_TRUE(log.start(sample));
  for (uint32_t i = 0; i < 10; i++)
    ASSERT_TRUE(log.update(1700000000u + i * 60u, sample));

  EXPECT_TRUE(log.stop());
  EXPECT_EQ(storage.capacity, storage.getDataSize());
  EXPECT_EQ(0, log.getBufferedSampleCount());
}

TEST(TelemetryLogLifecycle, HeaderOnlyStorageStillUsesTheWholeRamTail) {
  BoundedStorage storage(316);
  CayenneLPP sample(128);
  populateObservedSample(sample);

  TelemetryLog log(&storage, TELEMETRY_TYPE_ALL, 60, 60);
  ASSERT_TRUE(log.start(sample));

  constexpr uint32_t first_timestamp = 1700000000u;
  while (log.update(
      first_timestamp + log.getSampleCount() * 60u, sample, -100)) {
    ASSERT_LT(log.getSampleCount(), 1000);
  }

  EXPECT_EQ(271, log.getSampleCount());
  EXPECT_EQ(316, storage.getDataSize());
  EXPECT_EQ(4085, log.getBufferedSize());
  EXPECT_EQ(4192, log.getTotalSize());
  EXPECT_FALSE(log.stop());
  EXPECT_EQ(4192, readLiveLog(log).size());
}

TEST(TelemetryLogLifecycle, StartFailsWhenStorageCannotHoldTheHeader) {
  BoundedStorage storage(315);
  CayenneLPP sample(64);
  populateVoltageSample(sample);

  TelemetryLog log(&storage, TELEMETRY_TYPE_VOLTAGE, 60, 4);
  EXPECT_FALSE(log.start(sample));
  EXPECT_EQ(0, log.getSampleCount());
  EXPECT_EQ(0, storage.getDataSize());
}

TEST(TelemetryLogLifecycle, FailedAppendPreservesTailForRetry) {
  BoundedStorage storage(2048);
  CayenneLPP sample(64);
  populateVoltageSample(sample);

  TelemetryLog log(&storage, TELEMETRY_TYPE_VOLTAGE, 60, 4);
  ASSERT_TRUE(log.start(sample));
  for (uint32_t i = 0; i < 10; i++)
    ASSERT_TRUE(log.update(1700000000u + i * 60u, sample));

  std::vector<uint8_t> expected = readLiveLog(log);
  storage.fail_appends = true;
  EXPECT_FALSE(log.stop());
  EXPECT_EQ(10, log.getBufferedSampleCount());
  EXPECT_EQ(expected, readLiveLog(log));

  storage.fail_appends = false;
  EXPECT_TRUE(log.stop());
  EXPECT_EQ(0, log.getBufferedSampleCount());
  EXPECT_EQ(expected, readLiveLog(log));
}

TEST(TelemetryLogLifecycle, FullStorageStopsAcceptingWithoutCorruptingLiveLog) {
  BoundedStorage storage(32760);
  CayenneLPP sample(128);
  populateObservedSample(sample);

  auto log = std::make_unique<TelemetryLog>(
      &storage, TELEMETRY_TYPE_ALL, 60, 60);
  ASSERT_TRUE(log->start(sample));

  constexpr uint32_t first_timestamp = 1700000000u;
  while (log->update(
      first_timestamp + log->getSampleCount() * 60u, sample, -100)) {
    ASSERT_LT(log->getSampleCount(), 3000);
  }

  EXPECT_EQ(2424, log->getSampleCount());
  EXPECT_EQ(32755, storage.getDataSize());
  EXPECT_EQ(271, log->getBufferedSampleCount());
  EXPECT_EQ(4085, log->getBufferedSize());
  EXPECT_EQ(36631, log->getTotalSize());

  std::vector<uint8_t> expected = readLiveLog(*log);
  ASSERT_EQ(5, expected[5]); // channel count
  ASSERT_EQ(60, expected[6]); // timestamp stride, little-endian low byte

  size_t offset = 107; // 12-byte header + five 19-byte channel entries
  for (uint32_t i = 0; i < log->getSampleCount(); i++) {
    if (i % 60 == 0) {
      uint32_t timestamp = 0;
      memcpy(&timestamp, expected.data() + offset, sizeof(timestamp));
      EXPECT_EQ(first_timestamp + i * 60u, timestamp);
      offset += sizeof(timestamp);
    }
    offset += 15;
  }
  EXPECT_EQ(expected.size(), offset);

  uint32_t sample_count = log->getSampleCount();
  EXPECT_FALSE(log->update(
      first_timestamp + sample_count * 60u, sample, -100));
  EXPECT_EQ(sample_count, log->getSampleCount());
  EXPECT_EQ(expected, readLiveLog(*log));

  EXPECT_FALSE(log->stop());
  EXPECT_EQ(expected, readLiveLog(*log));
  EXPECT_FALSE(stopLikeMyMesh(log, false));
  EXPECT_NE(nullptr, log);
  EXPECT_EQ(expected, readLiveLog(*log));
}

TEST(TelemetryLogLifecycle, ForcedStopCanRestartAfterStorageIsFull) {
  BoundedStorage storage(323);
  CayenneLPP sample(64);
  populateVoltageSample(sample);

  auto log = std::make_unique<TelemetryLog>(
      &storage, TELEMETRY_TYPE_VOLTAGE, 60, 4);
  ASSERT_TRUE(log->start(sample));
  for (uint32_t i = 0; i < 10; i++)
    ASSERT_TRUE(log->update(1700000000u + i * 60u, sample));

  // Matches the remote restart path and MyMesh's forced-stop contract: false
  // reports that RAM was discarded, while the null instance confirms that
  // logging did stop.
  EXPECT_FALSE(stopLikeMyMesh(log, true));
  EXPECT_EQ(nullptr, log);
  EXPECT_EQ(323, storage.getDataSize()); // fitting complete records persisted

  log = std::make_unique<TelemetryLog>(
      &storage, TELEMETRY_TYPE_VOLTAGE, 120, 4);
  ASSERT_TRUE(log->start(sample));
  EXPECT_EQ(2, storage.initialize_calls);
  EXPECT_EQ(316, storage.getDataSize());
  EXPECT_EQ(0, log->getSampleCount());

  ASSERT_TRUE(log->update(1800000000u, sample));
  EXPECT_TRUE(stopLikeMyMesh(log, false));
  EXPECT_EQ(nullptr, log);

  uint32_t offline_size = 0;
  ASSERT_TRUE(TelemetryLog::getSizeOffline(&storage, &offline_size));
  EXPECT_EQ(36, offline_size); // 31-byte export header + one 5-byte sample
}

TEST(TelemetryLogLifecycle, RestartFailureLeavesLoggingStopped) {
  BoundedStorage storage(323);
  CayenneLPP sample(64);
  populateVoltageSample(sample);

  auto log = std::make_unique<TelemetryLog>(
      &storage, TELEMETRY_TYPE_VOLTAGE, 60, 4);
  ASSERT_TRUE(log->start(sample));
  ASSERT_TRUE(log->update(1700000000u, sample));

  EXPECT_TRUE(stopLikeMyMesh(log, true));
  ASSERT_EQ(nullptr, log);

  storage.fail_initialize = true;
  log = std::make_unique<TelemetryLog>(
      &storage, TELEMETRY_TYPE_VOLTAGE, 60, 4);
  EXPECT_FALSE(log->start(sample));
  log.reset(); // MyMesh deletes the failed replacement instance.
  EXPECT_EQ(nullptr, log);
}

int main(int argc, char** argv) {
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
