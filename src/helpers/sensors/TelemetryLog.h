#pragma once

#include <CayenneLPP.h>

// Type bit flags to track what is logged. Stored as u16 so up to 16 distinct
// types can be defined. Order also defines per-channel serialization order.
#define TELEMETRY_TYPE_VOLTAGE     0x0001
#define TELEMETRY_TYPE_NOISE       0x0002
#define TELEMETRY_TYPE_TEMPERATURE 0x0004
#define TELEMETRY_TYPE_PRESSURE    0x0008
#define TELEMETRY_TYPE_HUMIDITY    0x0010
#define TELEMETRY_TYPE_CURRENT     0x0020
#define TELEMETRY_TYPE_LUMINOSITY  0x0040
#define TELEMETRY_TYPE_RAIN        0x0080
#define TELEMETRY_TYPE_ALL         0x00ff

// Maximum number of channels logged.
#ifndef TELEMETRY_LOG_MAX_CHANNELS
#define TELEMETRY_LOG_MAX_CHANNELS 16
#endif

// Fixed-length per-channel name field (no required NUL when full).
#define TELEMETRY_LOG_CHANNEL_NAME_LEN 16

// Resolve FILESYSTEM typedef for storage implementations that wrap a filesystem.
#if defined(ESP32) || defined(RP2040_PLATFORM)
  #include <FS.h>
  #ifndef FILESYSTEM
  #define FILESYSTEM fs::FS
  #endif
#elif defined(NRF52_PLATFORM) || defined(STM32_PLATFORM)
  #include <Adafruit_LittleFS.h>
  #ifndef FILESYSTEM
  #define FILESYSTEM Adafruit_LittleFS
  #endif
  using namespace Adafruit_LittleFS_Namespace;
#endif

class SensorManager;
struct TelemetrySample;
#if ENABLE_I2C_EEPROM
class I2C_eeprom;
#endif

// Persistent storage backend for the telemetry log.
// Writes are append-only (no random-access write). Reads are random-access by offset.
// Implementations are responsible for any device-level paging or alignment they require.
class TelemetryStorage {
public:
  virtual ~TelemetryStorage() = default;

  // Required byte alignment for the data passed to append(). The TelemetryLog
  // pads samples to this multiple so the storage device's writes never straddle
  // a non-aligned boundary. Use 1 for devices with no alignment constraint.
  virtual uint32_t getRequiredAlignment() const { return 1; }

  // Reset to empty. Any previously stored bytes become inaccessible.
  virtual bool initialize() = 0;

  // Total bytes currently held (i.e. cumulative append() payload).
  virtual uint32_t getDataSize() = 0;

  // Random-access read. Returns false if offset+size exceeds current data size,
  // or on a hardware/filesystem error.
  virtual bool read(uint32_t offset, uint32_t size, void* buffer) = 0;

  // Append at the current end. Returns false if the device cannot fit the data
  // or a hardware/filesystem error occurs.
  virtual bool append(uint32_t size, const void* buffer) = 0;

  // Total bytes the backend can hold, or 0 if the limit is unknown / not fixed.
  // Used by callers to estimate time-to-full; treat 0 as "no ETA available".
  virtual uint32_t getCapacity() const { return 0; }

  // TODO: error reporting
};

// Filesystem-backed storage. Used for QSPI flash or similar LittleFS/fs::FS volumes.
// Writes are 4-byte aligned because the underlying QSPI flash requires aligned access.
#if !defined(NATIVE_TELEMETRY_TEST)
class QSPIFlashTelemetryStorage : public TelemetryStorage {
public:
  // `capacity` is the upper bound used for ETA computations; 0 means "unknown"
  QSPIFlashTelemetryStorage(FILESYSTEM* fs, const char* filename, uint32_t capacity = 0)
      : _fs(fs), _filename(filename), _capacity(capacity) {}

  uint32_t getRequiredAlignment() const override { return 4; }
  bool initialize() override;
  uint32_t getDataSize() override;
  bool read(uint32_t offset, uint32_t size, void* buffer) override;
  bool append(uint32_t size, const void* buffer) override;
  uint32_t getCapacity() const override { return _capacity; }

private:
  FILESYSTEM* _fs;
  const char* _filename;
  uint32_t _capacity;
};
#endif

#if ENABLE_I2C_EEPROM
// I2C EEPROM-backed storage. Designed for AT24C256C-class devices (32 KiB)
// but works with any size the I2C_eeprom library supports. No alignment
// requirement so the on-device record packing is exactly the logical layout.
//
// The last 8 bytes of the device hold a small metadata block (4-byte magic
// + u32 LE size) that lets the storage report a meaningful getDataSize()
// after a reboot. The block is rewritten on each append. The data area is
// therefore device_size - 8 bytes (reported via getCapacity()).
class EEPROMTelemetryStorage : public TelemetryStorage {
public:
  EEPROMTelemetryStorage(I2C_eeprom* eeprom, uint32_t device_size);
  ~EEPROMTelemetryStorage() override;

  uint32_t getRequiredAlignment() const override { return 1; }
  bool initialize() override;
  uint32_t getDataSize() override { return _size; }
  bool read(uint32_t offset, uint32_t size, void* buffer) override;
  bool append(uint32_t size, const void* buffer) override;
  uint32_t getCapacity() const override;

private:
  void _restoreSize();
  void _persistSize();
  void _clearMetadata();

  I2C_eeprom* _eeprom;
  uint32_t _device_size;
  uint32_t _size;
};
#endif // ENABLE_I2C_EEPROM

class TelemetryLog {
public:
  TelemetryLog(TelemetryStorage* storage, uint16_t mask, uint32_t interval_s, uint16_t timestamp_stride);
  ~TelemetryLog();

  // Discover the channel layout from LPP data template populated by the caller.
  // Writes the header to storage and prepares the in-RAM batch buffer.
  // Noise is added implicitly to the self channel when present in the global mask.
  // `sensors` (optional) supplies sensor names for non-self channels.
  bool start(CayenneLPP& sample, SensorManager* sensors = NULL);

  // Flush RAM buffer to storage. Returns false if the buffered tail cannot be
  // persisted; callers that keep this instance alive can still read the tail.
  bool stop();

  // Append one sample. The LPP layout must match what was discovered at start().
  // Noise is encoded for the self channel only when TELEMETRY_TYPE_NOISE is set.
  bool update(uint32_t timestamp, CayenneLPP& telemetry, int noise_floor = 0);

  // Read up to `len` bytes of the live log starting at `offset`.
  bool readRange(uint32_t offset, uint8_t* dest, uint32_t len, uint32_t* bytes_read) const;

  uint32_t getInterval() const { return _interval; }
  uint16_t getTimestampStride() const { return _timestamp_stride; }
  uint16_t getMask() const { return _mask; }
  uint32_t getSampleCount() const { return _sample_count; }
  uint32_t getTotalSize() const { return _file_size + _buffer_logical_size; }
  uint32_t getStoredSize() const { return _storage ? _storage->getDataSize() + _buffer_size : 0; }
  uint16_t getBufferedSampleCount() const { return _buffer_sample_count; }
  uint16_t getBufferedSize() const { return _buffer_logical_size; }
  uint16_t getBufferedStoredSize() const { return _buffer_size; }

  // Get log size from storage, without an instance.
  static bool getSizeOffline(TelemetryStorage* storage, uint32_t* file_size);

  // Get the type mask stored in the log header. Returns false if no valid log.
  static bool getMaskOffline(TelemetryStorage* storage, uint16_t* mask);

  // Read up to `len` bytes from storage starting at `offset`, without an instance.
  static bool readRangeOffline(TelemetryStorage* storage, uint32_t offset,
                               uint8_t* dest, uint32_t len, uint32_t* bytes_read);

  // Parse a comma-separated list of TELEMETRY_TYPE_* names, the literal "all",
  // or a hex mask ("0x4f") into a u16 mask. Returns false on unknown names,
  // empty input, or malformed hex. `text` is consumed in place.
  static bool parseFlags(char* text, uint16_t* out_mask);

  // Inverse of parseFlags. Writes a comma-separated lowercase list of set bits to `buf`
  // (NUL-terminated, capped at `buf_size`). Returns the number of bits formatted, or 0
  // if mask is 0. Output is "none" when mask is 0.
  static size_t formatFlags(uint16_t mask, char* buf, size_t buf_size);

private:
  TelemetryStorage* _storage;
  uint16_t _mask;
  uint32_t _interval;
  uint16_t _timestamp_stride;

  uint8_t _channel_count; // number of channels we are using
  uint8_t _channel_map[TELEMETRY_LOG_MAX_CHANNELS]; // LPP channel IDs that we are collecting
  uint16_t _channel_mask[TELEMETRY_LOG_MAX_CHANNELS]; // type masks for LPP channels
  char _channel_name[TELEMETRY_LOG_MAX_CHANNELS][TELEMETRY_LOG_CHANNEL_NAME_LEN]; // not NUL-terminated when full

  uint16_t _sample_size; // size of our sample in bytes (without timestamp)
  uint32_t _sample_count; // number of collected samples
  uint32_t _file_size; // exported/logical bytes in the storage log file
  uint32_t _file_sample_count; // number of flushed samples already in storage

  uint8_t* _buffer; // memory buffer ptr
  uint16_t _buffer_capacity; // memory buffer total size
  uint16_t _buffer_size; // on-flash/padded bytes in memory buffer
  uint16_t _buffer_logical_size; // exported/logical bytes currently buffered
  uint16_t _buffer_sample_count; // number of complete samples in memory buffer

  bool flushMemoryBuffer();
  void convertLppData(CayenneLPP& lpp_data, struct TelemetrySample* sample_data);
};
