#include "TelemetryLog.h"
#include "TelemetryLogBuffer.h"

#include <strings.h>
#include <algorithm>

#include <MeshCore.h>
#include <helpers/SensorManager.h>
#if !defined(NATIVE_TELEMETRY_TEST)
  #include "EnvironmentSensorManager.h"
#endif
#include "LPPDataHelpers.h"

#if ENABLE_I2C_EEPROM
#include <I2C_eeprom.h>
#endif

constexpr uint8_t  TELEMETRY_LOG_MAGIC[4] = { 'M', 'C', 'T', 'L' };
constexpr uint8_t  TELEMETRY_LOG_VERSION = 3; // exported/wire format version
constexpr uint8_t  TELEMETRY_LOG_TIMESTAMP_STRIDE_DEFAULT = 60; // number of samples between timestamps
constexpr size_t   TELEMETRY_LOG_TIMESTAMP_BYTES = 4; // epoch
constexpr int16_t  TELEMETRY_LOG_NOISE_BASE = -150; // dBm offset for 1-byte noise floor
constexpr uint16_t TELEMETRY_LOG_VOLTAGE_BASE = 250; // 0.01V offset for 1-byte voltage (2.5V)

/*
Sentinels written when a channel's mask declares a type but the current
sample didn't carry it (sensor read failed, etc.). Decoders map these back
to "no reading". Each value is chosen to fall outside the type's plausible
physical range:
  VOLTAGE   0x00     -> raw 250, encoded floor (also encodeVoltage's invalid result)
  NOISE     0x00     -> raw -150 dBm, encoded floor (also encodeNoise's invalid result)
  TEMP      0x7FFF   -> 3276.7 °C, impossible
  PRESSURE  0xFFFF   -> 6553.5 hPa, impossible
  HUMIDITY  0xFF     -> 127.5 %, impossible (valid is 0..100)
  CURRENT   0x7FFF   -> 32.767 A, impossible at our scale
  LUMI      0x0000   -> reserved by encodeLuminosityFP() as "no reading"
  RAIN      0xFF     -> impossible (valid is 0 or 1)
*/
constexpr uint8_t  TELEMETRY_LOG_VOLTAGE_INVALID     = 0x00;
constexpr uint8_t  TELEMETRY_LOG_NOISE_INVALID       = 0x00;
constexpr int16_t  TELEMETRY_LOG_TEMPERATURE_INVALID = INT16_MAX;
constexpr uint16_t TELEMETRY_LOG_PRESSURE_INVALID    = 0xFFFF;
constexpr uint8_t  TELEMETRY_LOG_HUMIDITY_INVALID    = 0xFF;
constexpr int16_t  TELEMETRY_LOG_CURRENT_INVALID     = INT16_MAX;
constexpr uint16_t TELEMETRY_LOG_LUMINOSITY_INVALID  = 0x0000;
constexpr uint8_t  TELEMETRY_LOG_RAIN_INVALID        = 0xFF;

// Fixed storage metadata. The exported mesh/wire format is synthesized from this.
// `alignment` records the storage's required alignment at write time so offline
// readers can reproduce the exact record sizes used when the log was written.
#pragma pack(push)
#pragma pack(1)
struct TelemetryLogLayout {
  uint32_t magic;
  uint8_t channel_count; // number of channels used
  uint8_t alignment; // storage alignment used when this log was written
  uint16_t timestamp_stride; // number of samples between timestamps
  uint32_t interval; // seconds between samples
  uint8_t channel_map[TELEMETRY_LOG_MAX_CHANNELS]; // LPP channel numbers -> our slots
  uint16_t channel_mask[TELEMETRY_LOG_MAX_CHANNELS]; // what data is logged in each channel
  char channel_name[TELEMETRY_LOG_MAX_CHANNELS][TELEMETRY_LOG_CHANNEL_NAME_LEN]; // not NUL-terminated when full
};

/*
Sample format
-------------
if (sample_index % timestamp_stride == 0) u32 epoch
  for each channel:
    for each bit set in channel_mask, in bit order:
      encoded data value (below)

Per-type encoding (all multi-byte fields are stored little-endian)
"stored = ..." shows what lands on disk; "raw" is the value carried by LPP.
Each type also has a sentinel for "type expected but no reading this sample"
(see TELEMETRY_LOG_*_INVALID).
TODO: configurable option to use 2B for voltage for higher range
TODO: delta encoding?
-----------------------------------------------------------------
VOLTAGE     1 byte  stored = raw - 250        sentinel 0x00     [LPP raw is u16BE centivolts; stored 1..255 -> 2.51..5.05 V]
NOISE       1 byte  stored = raw + 150        sentinel 0x00     [raw is i16 dBm;              stored 1..255 -> -149..105 dBm]
TEMPERATURE 2 bytes stored = raw (i16)        sentinel 0x7FFF   [LPP raw is i16BE temp*10 °C]
PRESSURE    2 bytes stored = raw (u16)        sentinel 0xFFFF   [LPP raw is u16BE pressure*10 hPa]
HUMIDITY    1 byte  stored = raw              sentinel 0xFF     [LPP raw is u8 humidity*2 %]
CURRENT     2 bytes stored = raw (i16)        sentinel 0x7FFF   [LPP raw is i16BE current*1000 mA; negative = charging]
LUMINOSITY  2 bytes stored = u16 pseudo-float sentinel 0x0000   [see encodeLuminosityFP() in EnvironmentSensorManager]
RAIN        1 byte  stored = raw ? 1 : 0      sentinel 0xFF     [LPP raw is u8 digital input]
*/

// Size of RAM buffer for samples. Once this fills we flush it to storage.
// RAM buffer is used to reduce storage wear.
#ifndef TELEMETRY_LOG_BUFFER_BYTES
#define TELEMETRY_LOG_BUFFER_BYTES 4096
#endif

// Sample data already encoded in our format.
// NOT the log format, we only save fields that are requested.
struct TelemetrySample {
  uint8_t voltage;
  uint8_t noise;
  int16_t temperature;
  uint16_t pressure;
  uint8_t humidity;
  int16_t current;
  uint16_t luminosity;
  uint8_t rain;
  uint8_t flags; // which fields are valid
};
#pragma pack(pop)

// Largest possible serialized per-channel data size (all data types).
constexpr size_t TELEMETRY_LOG_DATA_SIZE_MAX = sizeof(TelemetrySample) - 1 /* flags */;
constexpr size_t TELEMETRY_LOG_EXPORT_HEADER_BYTES = 12;

// The header struct is naturally 4-byte aligned regardless of which storage is
// used, so QSPI flash and EEPROM share the same on-storage shape and the body
// that follows lands at a 4-byte boundary when QSPI alignment is in effect.
static_assert((sizeof(TelemetryLogLayout) % 4) == 0, "TelemetryLogLayout must be 4-byte aligned");

uint8_t lppDataSize(uint8_t lpp_type) {
  switch (lpp_type) {
    case LPP_DIGITAL_INPUT:
    case LPP_DIGITAL_OUTPUT:
    case LPP_PRESENCE:
    case LPP_RELATIVE_HUMIDITY:
    case LPP_PERCENTAGE:
    case LPP_SWITCH:
      return 1;
    case LPP_ANALOG_INPUT:
    case LPP_ANALOG_OUTPUT:
    case LPP_LUMINOSITY:
    case LPP_TEMPERATURE:
    case LPP_BAROMETRIC_PRESSURE:
    case LPP_VOLTAGE:
    case LPP_CURRENT:
    case LPP_CONCENTRATION:
    case LPP_ALTITUDE:
    case LPP_DIRECTION:
    case LPP_POWER:
      return 2;
    case LPP_COLOUR:
      return 3;
    case LPP_GENERIC_SENSOR:
    case LPP_FREQUENCY:
    case LPP_DISTANCE:
    case LPP_ENERGY:
    case LPP_UNIXTIME:
      return 4;
    case LPP_ACCELEROMETER:
    case LPP_GYROMETER:
      return 6;
    case LPP_GPS:
      return 9;
    default:
      return 0;
  }
}

// Map LPP type to corresponding TELEMETRY_TYPE_* bit, 0 if not supported.
uint16_t lppTypeToFlag(uint8_t lpp_type) {
  switch (lpp_type) {
    case LPP_VOLTAGE:
      return TELEMETRY_TYPE_VOLTAGE;
    case LPP_TEMPERATURE:
      return TELEMETRY_TYPE_TEMPERATURE;
    case LPP_BAROMETRIC_PRESSURE:
      return TELEMETRY_TYPE_PRESSURE;
    case LPP_RELATIVE_HUMIDITY:
      return TELEMETRY_TYPE_HUMIDITY;
    case LPP_CURRENT:
      return TELEMETRY_TYPE_CURRENT;
    case LPP_LUMINOSITY:
      return TELEMETRY_TYPE_LUMINOSITY;
    case LPP_DIGITAL_INPUT:
      // For now, the only producer of LPP_DIGITAL_INPUT in this firmware is
      // the RAK12005 rain sensor. If another binary-input sensor is added
      // later, switch to a packed "digital bits" type instead of binding
      // LPP_DIGITAL_INPUT to a single semantic flag.
      return TELEMETRY_TYPE_RAIN;
    default:
      return 0;
  }
}

// Stable name <-> flag mapping for the CLI. Order matches TELEMETRY_TYPE_* bit
// order so formatFlags emits a predictable sequence.
namespace {
struct FlagName {
  const char* name;
  uint16_t    flag;
};

constexpr FlagName TELEMETRY_FLAG_NAMES[] = {
  { "volt",  TELEMETRY_TYPE_VOLTAGE },
  { "noise", TELEMETRY_TYPE_NOISE },
  { "temp",  TELEMETRY_TYPE_TEMPERATURE },
  { "press", TELEMETRY_TYPE_PRESSURE },
  { "humi",  TELEMETRY_TYPE_HUMIDITY },
  { "curr",  TELEMETRY_TYPE_CURRENT },
  { "lumi",  TELEMETRY_TYPE_LUMINOSITY },
  { "rain",  TELEMETRY_TYPE_RAIN },
};

// Returns the bit (or composite mask for "all") matching the given name, or 0
// if no entry matches. Empty input also returns 0.
uint16_t lookupFlag(const char* name) {
  if (*name == 0)
    return 0;

  if (strcasecmp(name, "all") == 0)
    return TELEMETRY_TYPE_ALL;

  for (const auto& fn : TELEMETRY_FLAG_NAMES) {
    if (strcasecmp(name, fn.name) == 0)
      return fn.flag;
  }

  return 0;
}

} // namespace

bool TelemetryLog::parseFlags(char* text, uint16_t* out_mask) {
  if (!text || !out_mask)
    return false;

  // Hex form: "0x..." — read raw mask, intersected with known bits.
  if (text[0] == '0' && (text[1] == 'x' || text[1] == 'X')) {
    char* end;
    unsigned long v = strtoul(text + 2, &end, 16);
    if (end == text + 2 || *end != 0 || v > 0xFFFF)
      return false;

    *out_mask = (uint16_t)(v & TELEMETRY_TYPE_ALL);
    return *out_mask != 0;
  }

  // Name list: comma-separated, e.g. "volt,temp,all".
  const char* tokens[16];
  int num = mesh::Utils::parseTextParts(text, tokens, 16, ',');
  if (num == 0)
    return false;

  uint16_t mask = 0;
  for (int i = 0; i < num; i++) {
    const char* t = tokens[i];
    while (*t == ' ')
      t++;

    uint16_t bit = lookupFlag(t);
    if (!bit)
      return false;

    mask |= bit;
  }

  *out_mask = mask;
  return true;
}

size_t TelemetryLog::formatFlags(uint16_t mask, char* buf, size_t buf_size) {
  if (!buf || buf_size == 0)
    return 0;

  if (mask == 0) {
    if (buf_size >= 5)
      memcpy(buf, "none", 5);
    else
      buf[0] = 0;

    return 0;
  }

  size_t off = 0;
  size_t count = 0;
  for (const auto& fn : TELEMETRY_FLAG_NAMES) {
    if (!(mask & fn.flag))
      continue;

    size_t n = strlen(fn.name);
    size_t need = (count == 0 ? 0u : 1u) + n;

    if (off + need + 1 > buf_size)
      break;

    if (count > 0)
      buf[off++] = ',';

    memcpy(buf + off, fn.name, n);
    off += n;
    count++;
  }

  buf[off] = 0;
  return count;
}

// Our encoded data sizes.
uint16_t dataBytes(uint16_t mask) {
  uint16_t size = 0;
  if (mask & TELEMETRY_TYPE_VOLTAGE)
    size += 1;
  if (mask & TELEMETRY_TYPE_NOISE)
    size += 1;
  if (mask & TELEMETRY_TYPE_TEMPERATURE)
    size += 2;
  if (mask & TELEMETRY_TYPE_PRESSURE)
    size += 2;
  if (mask & TELEMETRY_TYPE_HUMIDITY)
    size += 1;
  if (mask & TELEMETRY_TYPE_CURRENT)
    size += 2;
  if (mask & TELEMETRY_TYPE_LUMINOSITY)
    size += 2;
  if (mask & TELEMETRY_TYPE_RAIN)
    size += 1;
  return size;
}

uint8_t encodeVoltage(uint16_t lpp_value) {
  if (lpp_value <= TELEMETRY_LOG_VOLTAGE_BASE || lpp_value > INT16_MAX)
    return 0; // invalid
  return (uint8_t)(lpp_value - TELEMETRY_LOG_VOLTAGE_BASE);
}

uint8_t encodeNoise(int16_t value) {
  if (value <= TELEMETRY_LOG_NOISE_BASE || value > (UINT8_MAX + TELEMETRY_LOG_NOISE_BASE))
    return 0; // invalid
  return (uint8_t)(value - TELEMETRY_LOG_NOISE_BASE);
}

static uint16_t recordSize(const TelemetryLogLayout& layout) {
  uint16_t size = 0;
  for (uint8_t i = 0; i < layout.channel_count; i++)
    size += dataBytes(layout.channel_mask[i]);
  return size;
}

// Per-channel entry in the export header: 1B lpp channel + 2B mask (LE) + N bytes name.
static constexpr uint16_t TELEMETRY_LOG_EXPORT_CHANNEL_ENTRY_BYTES =
    3u + TELEMETRY_LOG_CHANNEL_NAME_LEN;

static uint16_t exportHeaderSize(const TelemetryLogLayout& layout) {
  return (uint16_t)(TELEMETRY_LOG_EXPORT_HEADER_BYTES
      + TELEMETRY_LOG_EXPORT_CHANNEL_ENTRY_BYTES * layout.channel_count);
}

static constexpr uint16_t storedHeaderSize() {
  return sizeof(TelemetryLogLayout);
}

static uint16_t storedRecordSize(const TelemetryLogLayout& layout) {
  return telemetry_log_detail::alignUp(recordSize(layout), layout.alignment);
}

static uint16_t storedAnchorRecordSize(const TelemetryLogLayout& layout) {
  return telemetry_log_detail::alignUp(
      (uint16_t)(TELEMETRY_LOG_TIMESTAMP_BYTES + recordSize(layout)),
      layout.alignment);
}

static uint32_t exportBlockSize(const TelemetryLogLayout& layout) {
  return TELEMETRY_LOG_TIMESTAMP_BYTES + (uint32_t)layout.timestamp_stride * recordSize(layout);
}

static uint32_t storedBlockSize(const TelemetryLogLayout& layout) {
  return storedAnchorRecordSize(layout)
      + (uint32_t)(layout.timestamp_stride - 1u) * storedRecordSize(layout);
}

static uint16_t logicalSampleSize(const TelemetryLogLayout& layout, uint32_t sample_index) {
  uint16_t sample_size = recordSize(layout);
  return (sample_index % layout.timestamp_stride == 0)
      ? (uint16_t)(TELEMETRY_LOG_TIMESTAMP_BYTES + sample_size)
      : sample_size;
}

static uint32_t storedBodyOffsetForSample(const TelemetryLogLayout& layout, uint32_t sample_index) {
  uint32_t block = sample_index / layout.timestamp_stride;
  uint32_t sample_in_block = sample_index % layout.timestamp_stride;
  uint32_t offset = block * storedBlockSize(layout);

  if (sample_in_block == 0)
    return offset;

  return offset + storedAnchorRecordSize(layout) + (sample_in_block - 1u) * storedRecordSize(layout);
}

static bool locateLogicalBodyOffset(const TelemetryLogLayout& layout, uint32_t logical_offset,
                                    uint32_t* sample_index, uint16_t* sample_offset) {
  uint16_t sample_size = recordSize(layout);
  uint32_t block = logical_offset / exportBlockSize(layout);
  uint32_t rem = logical_offset % exportBlockSize(layout);
  uint16_t anchor_size = (uint16_t)(TELEMETRY_LOG_TIMESTAMP_BYTES + sample_size);

  if (rem < anchor_size) {
    *sample_index = block * layout.timestamp_stride;
    *sample_offset = (uint16_t)rem;
    return true;
  }

  rem -= anchor_size;
  *sample_index = block * layout.timestamp_stride + 1u + rem / sample_size;
  *sample_offset = (uint16_t)(rem % sample_size);
  return true;
}

static bool deriveSampleCountFromStoredBodySize(const TelemetryLogLayout& layout,
                                                uint32_t stored_body_size,
                                                uint32_t* sample_count,
                                                uint32_t* logical_body_size) {
  uint32_t count = 0;
  uint32_t logical = 0;
  uint16_t sample_size = recordSize(layout);
  uint16_t anchor_size = storedAnchorRecordSize(layout);
  uint16_t stored_size = storedRecordSize(layout);
  uint32_t block_size = storedBlockSize(layout);

  if (block_size > 0) {
    uint32_t full_blocks = stored_body_size / block_size;
    count = full_blocks * layout.timestamp_stride;
    logical = full_blocks * exportBlockSize(layout);
    stored_body_size -= full_blocks * block_size;
  }

  if (stored_body_size == 0) {
    if (sample_count)
      *sample_count = count;

    if (logical_body_size)
      *logical_body_size = logical;

    return true;
  }

  if (stored_body_size < anchor_size)
    return false;

  count++;
  logical += TELEMETRY_LOG_TIMESTAMP_BYTES + sample_size;
  stored_body_size -= anchor_size;

  if (stored_body_size % stored_size != 0)
    return false;

  uint32_t extra_samples = stored_body_size / stored_size;
  count += extra_samples;
  logical += extra_samples * sample_size;

  if (sample_count)
    *sample_count = count;

  if (logical_body_size)
    *logical_body_size = logical;

  return true;
}

static void buildExportHeader(const TelemetryLogLayout& layout, uint8_t* out) {
  memcpy(out, TELEMETRY_LOG_MAGIC, sizeof(TELEMETRY_LOG_MAGIC));
  out[4] = TELEMETRY_LOG_VERSION;
  out[5] = layout.channel_count;
  memcpy(&out[6], &layout.timestamp_stride, sizeof(layout.timestamp_stride));
  memcpy(&out[8], &layout.interval, sizeof(layout.interval));
  for (uint8_t i = 0; i < layout.channel_count; i++) {
    uint16_t base = TELEMETRY_LOG_EXPORT_HEADER_BYTES + TELEMETRY_LOG_EXPORT_CHANNEL_ENTRY_BYTES * i;
    out[base] = layout.channel_map[i];
    memcpy(&out[base + 1], &layout.channel_mask[i], sizeof(layout.channel_mask[i]));
    memcpy(&out[base + 3], layout.channel_name[i], TELEMETRY_LOG_CHANNEL_NAME_LEN);
  }
}

static bool initLayout(TelemetryLogLayout* layout, uint8_t channel_count,
                       uint8_t alignment,
                       uint16_t timestamp_stride, uint32_t interval,
                       const uint8_t* channel_map, const uint16_t* channel_mask,
                       const char (*channel_name)[TELEMETRY_LOG_CHANNEL_NAME_LEN]) {
  if (!layout || timestamp_stride == 0 || channel_count == 0 || channel_count > TELEMETRY_LOG_MAX_CHANNELS)
    return false;

  if (alignment == 0)
    return false;

  memset(layout, 0, sizeof(*layout));
  memcpy(&layout->magic, TELEMETRY_LOG_MAGIC, sizeof(layout->magic));
  layout->channel_count = channel_count;
  layout->alignment = alignment;
  layout->timestamp_stride = timestamp_stride;
  layout->interval = interval;
  memcpy(layout->channel_map, channel_map, channel_count);
  memcpy(layout->channel_mask, channel_mask, channel_count * sizeof(*channel_mask));
  if (channel_name)
    memcpy(layout->channel_name, channel_name, channel_count * TELEMETRY_LOG_CHANNEL_NAME_LEN);

  return recordSize(*layout) > 0;
}

static bool readStoredLayout(TelemetryStorage* storage, TelemetryLogLayout* layout) {
  if (!storage->read(0, sizeof(*layout), layout))
    return false;

  if (memcmp(&layout->magic, TELEMETRY_LOG_MAGIC, sizeof(TELEMETRY_LOG_MAGIC)) != 0)
    return false;

  if (layout->timestamp_stride == 0 || layout->channel_count == 0
      || layout->channel_count > TELEMETRY_LOG_MAX_CHANNELS) {
    return false;
  }

  if (layout->alignment == 0)
    return false;

  return recordSize(*layout) > 0;
}

// `flushed_logical_body_size` is the number of logical body bytes already on
// disk before this buffer's first sample. Together with `first_sample_index`
// it lets us translate a buffer-relative logical offset to an absolute sample
// index (locateLogicalBodyOffset expects absolute body offsets) and then back
// to a buffer-relative physical offset.
static bool copyLogicalBodyFromBuffer(const TelemetryLogLayout& layout, const uint8_t* src,
                                      uint32_t first_sample_index,
                                      uint32_t flushed_logical_body_size,
                                      uint32_t offset,
                                      uint8_t* dest, uint32_t len, uint32_t* copied) {
  uint32_t done = 0;
  uint32_t buffer_start_physical = storedBodyOffsetForSample(layout, first_sample_index);
  while (done < len) {
    uint32_t abs_logical = flushed_logical_body_size + offset + done;
    uint32_t sample_index = 0;
    uint16_t sample_offset = 0;
    locateLogicalBodyOffset(layout, abs_logical, &sample_index, &sample_offset);
    if (sample_index < first_sample_index)
      return false;

    uint32_t abs_physical = storedBodyOffsetForSample(layout, sample_index) + sample_offset;
    uint32_t buffer_physical = abs_physical - buffer_start_physical;
    uint16_t available = logicalSampleSize(layout, sample_index) - sample_offset;
    uint32_t chunk = std::min<uint32_t>(len - done, available);
    memcpy(dest + done, src + buffer_physical, chunk);
    done += chunk;
  }

  if (copied)
    *copied = done;

  return true;
}

static bool copyLogicalBodyFromFile(TelemetryStorage* storage, const TelemetryLogLayout& layout,
                                    uint32_t offset, uint8_t* dest, uint32_t len, uint32_t* copied) {
  uint32_t done = 0;
  while (done < len) {
    uint32_t sample_index = 0;
    uint16_t sample_offset = 0;
    locateLogicalBodyOffset(layout, offset + done, &sample_index, &sample_offset);

    uint32_t physical = storedHeaderSize()
        + storedBodyOffsetForSample(layout, sample_index)
        + sample_offset;
    uint16_t available = logicalSampleSize(layout, sample_index) - sample_offset;
    uint32_t chunk = std::min<uint32_t>(len - done, available);
    if (!storage->read(physical, chunk, dest + done))
      return false;

    done += chunk;
  }

  if (copied)
    *copied = done;

  return true;
}

TelemetryLog::TelemetryLog(TelemetryStorage* storage, uint16_t mask, uint32_t interval_s, uint16_t timestamp_stride)
  : _storage(storage),
    _mask(mask & TELEMETRY_TYPE_ALL), _interval(interval_s),
    _timestamp_stride(timestamp_stride == 0 ? TELEMETRY_LOG_TIMESTAMP_STRIDE_DEFAULT : timestamp_stride),
    _channel_count(0), _sample_size(0),
    _sample_count(0), _file_size(0), _file_sample_count(0),
    _buffer(nullptr), _buffer_capacity(0), _buffer_size(0),
    _buffer_logical_size(0), _buffer_sample_count(0)
{
  for (uint8_t i = 0; i < TELEMETRY_LOG_MAX_CHANNELS; i++) {
    _channel_map[i] = 0;
    _channel_mask[i] = 0;
  }

  memset(_channel_name, 0, sizeof(_channel_name));

  _buffer = (uint8_t*)malloc(TELEMETRY_LOG_BUFFER_BYTES);
  if (_buffer)
    _buffer_capacity = TELEMETRY_LOG_BUFFER_BYTES;
}

TelemetryLog::~TelemetryLog() {
  free(_buffer);
}

bool TelemetryLog::flushMemoryBuffer() {
  if (_buffer_size == 0)
    return true;

  uint16_t append_size = _buffer_size;
  uint16_t append_logical_size = _buffer_logical_size;
  uint16_t append_sample_count = _buffer_sample_count;

  // A fixed-size backend may have room for part of the batch but not all of
  // it. Append the largest prefix ending on a sample boundary so that space
  // is not stranded merely because writes are batched in RAM. The suffix
  // remains readable in RAM and can continue growing after storage fills.
  uint32_t capacity = _storage->getCapacity();
  if (capacity > 0) {
    uint32_t stored_size = _storage->getDataSize();
    if (stored_size >= capacity)
      return false;

    uint32_t remaining = capacity - stored_size;
    if (append_size > remaining) {
      telemetry_log_detail::FlushPrefix prefix =
          telemetry_log_detail::calculateFlushPrefix(
              _buffer_sample_count, _file_sample_count, _sample_size,
              _timestamp_stride, TELEMETRY_LOG_TIMESTAMP_BYTES,
              (uint8_t)_storage->getRequiredAlignment(), remaining);
      append_size = prefix.stored_size;
      append_logical_size = prefix.logical_size;
      append_sample_count = prefix.sample_count;

      // The remaining backend space cannot hold even one complete sample.
      if (append_sample_count == 0)
        return false;
    }
  }

  // `_buffer_size` is the storage-aligned (padded) size that we wrote; `_file_size`
  // tracks the logical/exported size for the readRange offsets below.
  if (!_storage->append(append_size, _buffer))
    return false;

  _file_size += append_logical_size;
  _file_sample_count += append_sample_count;

  uint16_t suffix_size = _buffer_size - append_size;
  if (suffix_size > 0)
    memmove(_buffer, _buffer + append_size, suffix_size);

  _buffer_size = suffix_size;
  _buffer_logical_size -= append_logical_size;
  _buffer_sample_count -= append_sample_count;
  return _buffer_size == 0;
}

// channel numbers in LPP are uint8_t
constexpr size_t LPP_MAX_CHANNELS = 256;

bool TelemetryLog::start(CayenneLPP& lpp_data, SensorManager* sensors) {
  _sample_count = 0;
  _file_size = 0;
  _file_sample_count = 0;
  _buffer_size = 0;
  _buffer_logical_size = 0;
  _buffer_sample_count = 0;
  memset(_channel_name, 0, sizeof(_channel_name));

  uint8_t lpp_size = lpp_data.getSize();
  uint8_t* lpp_buf = lpp_data.getBuffer();

  uint16_t* channel_flags = (uint16_t*)malloc(LPP_MAX_CHANNELS * sizeof(uint16_t)); // keep this out of stack
  if (!channel_flags)
    goto fail;

  memset(channel_flags, 0, LPP_MAX_CHANNELS * sizeof(uint16_t));

  // Parse provided LPP data.
  for (uint8_t i = 0; i + 1 < lpp_size;) {
    uint8_t channel = lpp_buf[i++];
    uint8_t type = lpp_buf[i++];
    uint8_t data_size = lppDataSize(type);
    if (data_size == 0 || i + data_size > lpp_size) {
      MESH_DEBUG_PRINTLN("TelemetryLog: bad LPP entry during enumeration: type=0x%02x", type);
      goto fail;
    }

    uint16_t flag = lppTypeToFlag(type);
    if (flag && (_mask & flag))
      channel_flags[channel] |= flag;

    i += data_size;
  }

  // Noise is not produced by sensors, add it to the self channel if requested.
  if (_mask & TELEMETRY_TYPE_NOISE)
    channel_flags[TELEM_CHANNEL_SELF] |= TELEMETRY_TYPE_NOISE;

  _channel_count = 0;
  for (int channel = 0; channel < (int)LPP_MAX_CHANNELS && _channel_count < TELEMETRY_LOG_MAX_CHANNELS; channel++) {
    if (channel_flags[channel]) {
      _channel_map[_channel_count] = (uint8_t)channel;
      _channel_mask[_channel_count] = channel_flags[channel];
      _channel_count++;
    }
  }

  if (_channel_count == 0) {
    MESH_DEBUG_PRINTLN("TelemetryLog: no channels match requested mask 0x%04x", _mask);
    goto fail;
  }

  // Resolve channel names. Self channel uses "Board". Empty when not provided.
  for (uint8_t i = 0; i < _channel_count; i++) {
    const char* name = NULL;
    if (_channel_map[i] == TELEM_CHANNEL_SELF) {
      name = "Board";
    } else if (sensors) {
      name = sensors->getChannelName(_channel_map[i]);
    }

    if (name) {
      size_t n = strlen(name);
      if (n > TELEMETRY_LOG_CHANNEL_NAME_LEN)
        n = TELEMETRY_LOG_CHANNEL_NAME_LEN;
      memcpy(_channel_name[i], name, n);
    }
  }

  TelemetryLogLayout layout;
  {
    uint32_t align = _storage->getRequiredAlignment();
    if (align == 0 || align > UINT8_MAX)
      goto fail;

    if (!initLayout(&layout, _channel_count, (uint8_t)align,
                    _timestamp_stride, _interval,
                    _channel_map, _channel_mask, _channel_name))
      goto fail;
  }

  _sample_size = recordSize(layout);
  // Reset any existing data and append the header at storage offset 0.
  if (!_storage->initialize())
    goto fail;

  if (!_storage->append(sizeof(layout), &layout))
    goto fail;

  _file_size = exportHeaderSize(layout);
  free(channel_flags);
  return true;

fail:
  free(channel_flags);
  MESH_DEBUG_PRINTLN("TelemetryLog::start: ERROR");
  return false;
}

bool TelemetryLog::stop() {
  return flushMemoryBuffer();
}

// Convert LPP buffer into our data format. Channels not matching any LPP entry remain zeroed.
// `sample_data` is an array of `_channel_count` slots.
void TelemetryLog::convertLppData(CayenneLPP& lpp_data, TelemetrySample* sample_data) {
  uint8_t lpp_size = lpp_data.getSize();
  const uint8_t* lpp_buf = lpp_data.getBuffer();
  for (uint8_t i = 0; i + 1 < lpp_size;) {
    uint8_t channel = lpp_buf[i++];
    uint8_t type = lpp_buf[i++];
    uint8_t data_size = lppDataSize(type);
    if (data_size == 0 || i + data_size > lpp_size) {
      MESH_DEBUG_PRINTLN("convertLppData: bad LPP entry type=0x%02x", type);
      return;
    }

    int slot = -1;
    for (uint8_t s = 0; s < _channel_count; s++) {
      if (_channel_map[s] == channel) {
        slot = s;
        break;
      }
    }

    if (slot >= 0) {
      switch (type) {
        case LPP_VOLTAGE: {
          uint16_t lpp_val;
          memcpy(&lpp_val, &lpp_buf[i], sizeof(lpp_val));
          lpp_val = __builtin_bswap16(lpp_val); // LPP data is big endian
          sample_data[slot].voltage = encodeVoltage(lpp_val);
          sample_data[slot].flags |= TELEMETRY_TYPE_VOLTAGE;
          //MESH_DEBUG_PRINTLN("CH %u = volt %u (%.2fV) -> 0x%02x", slot, lpp_val, (float)lpp_val/100.0f, sample_data[slot].voltage);
          break;
        }

        case LPP_TEMPERATURE: {
          int16_t lpp_val;
          memcpy(&lpp_val, &lpp_buf[i], sizeof(lpp_val));
          lpp_val = __builtin_bswap16(lpp_val);
          sample_data[slot].temperature = lpp_val;
          sample_data[slot].flags |= TELEMETRY_TYPE_TEMPERATURE;
          //MESH_DEBUG_PRINTLN("CH %u = temp %d (%.1fC) -> 0x%04x", slot, lpp_val, (float)lpp_val/10.0f, sample_data[slot].temperature);
          break;
        }

        case LPP_BAROMETRIC_PRESSURE: {
          uint16_t lpp_val;
          memcpy(&lpp_val, &lpp_buf[i], sizeof(lpp_val));
          lpp_val = __builtin_bswap16(lpp_val);
          sample_data[slot].pressure = lpp_val;
          sample_data[slot].flags |= TELEMETRY_TYPE_PRESSURE;
          //MESH_DEBUG_PRINTLN("CH %u = pres %u (%.1fhPa) -> 0x%04x", slot, lpp_val, (float)lpp_val/10.0f, sample_data[slot].pressure);
          break;
        }

        case LPP_RELATIVE_HUMIDITY: {
          sample_data[slot].humidity = lpp_buf[i];
          sample_data[slot].flags |= TELEMETRY_TYPE_HUMIDITY;
          //MESH_DEBUG_PRINTLN("CH %u = humi %d (%.1f%%) -> 0x%02x", slot, lpp_buf[i], (float)lpp_buf[i]/2.0f, sample_data[slot].humidity);
          break;
        }

        case LPP_CURRENT: {
          int16_t lpp_val;
          memcpy(&lpp_val, &lpp_buf[i], sizeof(lpp_val));
          lpp_val = (int16_t)__builtin_bswap16((uint16_t)lpp_val);
          sample_data[slot].current = lpp_val;
          sample_data[slot].flags |= TELEMETRY_TYPE_CURRENT;
          //MESH_DEBUG_PRINTLN("CH %u = curr %d mA", slot, lpp_val);
          break;
        }

        case LPP_LUMINOSITY: {
          // The LPP buffer contains integer lux (kept LPP-standard so mesh
          // clients still decode it). Pull the un-truncated pseudo-float
          // straight from the sensor manager's cache to preserve sub-lux
          // resolution in the log.
          #if defined(NATIVE_TELEMETRY_TEST)
          uint16_t encoded = 0;
          #else
          uint16_t encoded = EnvironmentSensorManager::getCachedLuminosityFP();
          #endif
          sample_data[slot].luminosity = encoded;
          sample_data[slot].flags |= TELEMETRY_TYPE_LUMINOSITY;
          //MESH_DEBUG_PRINTLN("CH %u = lumi (encoded 0x%04x)", slot, encoded);
          break;
        }

        case LPP_DIGITAL_INPUT: {
          sample_data[slot].rain = lpp_buf[i] ? 1 : 0;
          sample_data[slot].flags |= TELEMETRY_TYPE_RAIN;
          //MESH_DEBUG_PRINTLN("CH %u = rain %u", slot, sample_data[slot].rain);
          break;
        }

        default:
          //MESH_DEBUG_PRINTLN("convertLppData: CH %u ignored type 0x%x", slot, type);
          break;
      }
    }

    i += data_size;
  }
}

bool TelemetryLog::update(uint32_t timestamp, CayenneLPP& lpp_data, int noise_floor) {
  if (_channel_count == 0 || _sample_size == 0)
    return false;

  TelemetrySample sample_data[TELEMETRY_LOG_MAX_CHANNELS];
  memset(sample_data, 0, sizeof(sample_data));
  convertLppData(lpp_data, sample_data);

  // Add noise to the slot containing the self channel if needed.
  if (_mask & TELEMETRY_TYPE_NOISE) {
    for (uint8_t channel = 0; channel < _channel_count; channel++) {
      if (_channel_map[channel] == TELEM_CHANNEL_SELF && (_channel_mask[channel] & TELEMETRY_TYPE_NOISE)) {
        sample_data[channel].noise = encodeNoise(noise_floor);
        sample_data[channel].flags |= TELEMETRY_TYPE_NOISE;
        //MESH_DEBUG_PRINTLN("update: noise (0x%x) added to channel %u", sample_data[channel].noise, channel);
        break;
      }
    }
  }

  // Buffer large enough for the padded on-storage sample layout. Sized for the
  // worst case (timestamp + all channels at max data size, rounded up to 4 so
  // a 4-byte-aligned storage backend always has room).
  alignas(4) uint8_t sample[((TELEMETRY_LOG_TIMESTAMP_BYTES
      + TELEMETRY_LOG_MAX_CHANNELS * TELEMETRY_LOG_DATA_SIZE_MAX) + 3u) & ~0x3u];
  uint8_t* ptr = sample;

  if (_sample_count % _timestamp_stride == 0) {
    memcpy(ptr, &timestamp, sizeof(timestamp));
    ptr += sizeof(timestamp);
  }

  uint8_t* data_start = ptr;
  // Serialize sample data ordered by channels and type bit flags.
  for (uint8_t channel = 0; channel < _channel_count; channel++) {
    uint16_t mask = _channel_mask[channel];
    const TelemetrySample& sd = sample_data[channel];

    uint16_t missing = mask & ~sd.flags;
    if (missing)
      MESH_DEBUG_PRINTLN("[!] update: channel %u missing types 0x%04x", channel, missing);

    if (mask & TELEMETRY_TYPE_VOLTAGE) {
      // value is already encoded
      *ptr = (sd.flags & TELEMETRY_TYPE_VOLTAGE) ? sd.voltage
                                                 : TELEMETRY_LOG_VOLTAGE_INVALID;
      ptr++;
    }

    if (mask & TELEMETRY_TYPE_NOISE) {
      *ptr = (sd.flags & TELEMETRY_TYPE_NOISE) ? sd.noise
                                               : TELEMETRY_LOG_NOISE_INVALID;
      ptr++;
    }

    if (mask & TELEMETRY_TYPE_TEMPERATURE) {
      int16_t v = (sd.flags & TELEMETRY_TYPE_TEMPERATURE) ? sd.temperature
                                                          : TELEMETRY_LOG_TEMPERATURE_INVALID;
      memcpy(ptr, &v, sizeof(v));
      ptr += sizeof(v);
    }

    if (mask & TELEMETRY_TYPE_PRESSURE) {
      uint16_t v = (sd.flags & TELEMETRY_TYPE_PRESSURE) ? sd.pressure
                                                        : TELEMETRY_LOG_PRESSURE_INVALID;
      memcpy(ptr, &v, sizeof(v));
      ptr += sizeof(v);
    }

    if (mask & TELEMETRY_TYPE_HUMIDITY) {
      *ptr = (sd.flags & TELEMETRY_TYPE_HUMIDITY) ? sd.humidity
                                                  : TELEMETRY_LOG_HUMIDITY_INVALID;
      ptr++;
    }

    if (mask & TELEMETRY_TYPE_CURRENT) {
      int16_t v = (sd.flags & TELEMETRY_TYPE_CURRENT) ? sd.current
                                                      : TELEMETRY_LOG_CURRENT_INVALID;
      memcpy(ptr, &v, sizeof(v));
      ptr += sizeof(v);
    }

    if (mask & TELEMETRY_TYPE_LUMINOSITY) {
      uint16_t v = (sd.flags & TELEMETRY_TYPE_LUMINOSITY) ? sd.luminosity
                                                          : TELEMETRY_LOG_LUMINOSITY_INVALID;
      memcpy(ptr, &v, sizeof(v));
      ptr += sizeof(v);
    }

    if (mask & TELEMETRY_TYPE_RAIN) {
      *ptr = (sd.flags & TELEMETRY_TYPE_RAIN) ? sd.rain
                                              : TELEMETRY_LOG_RAIN_INVALID;
      ptr++;
    }
  }

  if ((uint32_t)(ptr - data_start) != _sample_size) {
    MESH_DEBUG_PRINTLN("update: serialized %u bytes != _sample_size %u", ptr - data_start, _sample_size);
    return false;
  }

  uint32_t sample_size = (uint32_t)(ptr - sample); // includes timestamp prefix when present
  uint8_t align = _storage->getRequiredAlignment();
  uint32_t stored_sample_size =
      telemetry_log_detail::alignUp((uint16_t)sample_size, align);
  if (stored_sample_size > sample_size)
    memset(sample + sample_size, 0, stored_sample_size - sample_size);
  //MESH_DEBUG_PRINTLN("sample size: %u (stored %u)", sample_size, stored_sample_size);

  // Keep accepting samples into RAM even when fixed-size storage is full. A
  // flush failure is only fatal once the RAM buffer cannot fit another sample.
  // Until then, readRange() can still export storage plus the live RAM tail.
  //
  // Flush to storage if the RAM buffer can't fit this sample.
  if (_buffer && _buffer_size + stored_sample_size > _buffer_capacity) {
    // A fixed-size backend may accept only a record-aligned prefix. That is
    // sufficient as long as it makes room for the new sample; flush failure
    // remains fatal when the RAM tail is still full.
    flushMemoryBuffer();
    if (_buffer_size + stored_sample_size > _buffer_capacity)
      return false;
  }

  if (_buffer && _buffer_size + stored_sample_size <= _buffer_capacity) {
    memcpy(&_buffer[_buffer_size], sample, stored_sample_size);
    _buffer_size += stored_sample_size;
    _buffer_logical_size += sample_size;
    _buffer_sample_count++;
  } else {
    // Buffer unavailable or sample larger than the entire buffer: write directly.
    if (!_storage->append(stored_sample_size, sample))
      return false;
    _file_size += sample_size;
    _file_sample_count++;
  }

  _sample_count++;
  //MESH_DEBUG_PRINTLN("Update end: %u samples, %u B in RAM, %u B in storage", _sample_count, _buffer_size, _file_size);
  return true;
}

bool TelemetryLog::readRange(uint32_t offset, uint8_t* dest, uint32_t len, uint32_t* bytes_read) const {
  //MESH_DEBUG_PRINTLN("readRange %lu, size %lu", offset, len);
  uint32_t total = getTotalSize();
  if (bytes_read)
    *bytes_read = 0;

  if (len == 0 || offset >= total)
    return true;

  TelemetryLogLayout layout;
  uint8_t align = (uint8_t)_storage->getRequiredAlignment();
  if (!initLayout(&layout, _channel_count, align, _timestamp_stride, _interval,
                  _channel_map, _channel_mask, _channel_name))
    return false;

  uint32_t copied = 0;
  if (offset < _file_size) {
    uint32_t disk_len = std::min<uint32_t>(len, _file_size - offset);
    uint32_t want = disk_len;

    if (offset < exportHeaderSize(layout)) {
      uint8_t header[TELEMETRY_LOG_EXPORT_HEADER_BYTES
          + TELEMETRY_LOG_EXPORT_CHANNEL_ENTRY_BYTES * TELEMETRY_LOG_MAX_CHANNELS];
      buildExportHeader(layout, header);
      uint32_t head_len = std::min<uint32_t>(want, exportHeaderSize(layout) - offset);
      memcpy(dest, header + offset, head_len);
      copied = head_len;
    }

    if (copied < want) {
      uint32_t body_offset = (offset + copied) - exportHeaderSize(layout);
      if (!copyLogicalBodyFromFile(_storage, layout, body_offset, dest + copied,
                                   want - copied, NULL))
        return false;

      copied = want;
    }
    //MESH_DEBUG_PRINTLN("readRange: read from %u size %u", offset, disk_len);
  }

  uint32_t next_offset = offset + copied;
  if (copied < len && next_offset >= _file_size && _buffer_sample_count > 0) {
    uint32_t buffer_offset = next_offset - _file_size;
    uint32_t buffer_len =
        std::min<uint32_t>(len - copied, _buffer_logical_size - buffer_offset);
    uint32_t flushed_logical_body_size = _file_size - exportHeaderSize(layout);
    if (!copyLogicalBodyFromBuffer(layout, _buffer, _file_sample_count, flushed_logical_body_size,
                                   buffer_offset, dest + copied, buffer_len, NULL))
      return false;

    copied += buffer_len;
    //MESH_DEBUG_PRINTLN("readRange: read buffer from %u size %u", buffer_offset, buffer_len);
  }

  if (bytes_read)
    *bytes_read = copied;

  //MESH_DEBUG_PRINTLN("readRange: read total size %u", copied);
  return true;
}

bool TelemetryLog::readRangeOffline(TelemetryStorage* storage,
                                    uint32_t offset, uint8_t* dest, uint32_t len,
                                    uint32_t* bytes_read) {
  //MESH_DEBUG_PRINTLN("readRangeOffline %u, size %u", offset, len);
  if (bytes_read)
    *bytes_read = 0;

  TelemetryLogLayout layout;
  if (!readStoredLayout(storage, &layout))
    return false;

  uint32_t physical_size = storage->getDataSize();
  if (physical_size < storedHeaderSize())
    return false;

  uint32_t logical_body_size = 0;
  if (!deriveSampleCountFromStoredBodySize(layout, physical_size - storedHeaderSize(),
                                           NULL, &logical_body_size))
    return false;

  uint32_t logical_size = exportHeaderSize(layout) + logical_body_size;
  if (offset >= logical_size || len == 0)
    return true;

  uint32_t want = std::min<uint32_t>(len, logical_size - offset);
  uint32_t copied = 0;

  if (offset < exportHeaderSize(layout)) {
    uint8_t header[TELEMETRY_LOG_EXPORT_HEADER_BYTES
        + TELEMETRY_LOG_EXPORT_CHANNEL_ENTRY_BYTES * TELEMETRY_LOG_MAX_CHANNELS];
    buildExportHeader(layout, header);
    uint32_t head_len = std::min<uint32_t>(want, exportHeaderSize(layout) - offset);
    memcpy(dest, header + offset, head_len);
    copied = head_len;
  }

  if (copied < want) {
    uint32_t body_offset = (offset + copied) - exportHeaderSize(layout);
    if (!copyLogicalBodyFromFile(storage, layout, body_offset, dest + copied, want - copied, NULL))
      return false;

    copied = want;
  }

  if (bytes_read)
    *bytes_read = copied;

  return true;
}

bool TelemetryLog::getSizeOffline(TelemetryStorage* storage, uint32_t* file_size) {
  TelemetryLogLayout layout;
  if (!readStoredLayout(storage, &layout))
    return false;

  uint32_t size = storage->getDataSize();
  if (size < storedHeaderSize())
    return false;

  uint32_t logical_body_size = 0;
  if (!deriveSampleCountFromStoredBodySize(layout, size - storedHeaderSize(),
                                           NULL, &logical_body_size))
    return false;

  *file_size = exportHeaderSize(layout) + logical_body_size;
  return true;
}

bool TelemetryLog::getMaskOffline(TelemetryStorage* storage, uint16_t* mask) {
  if (!mask)
    return false;

  TelemetryLogLayout layout;
  if (!readStoredLayout(storage, &layout))
    return false;

  uint16_t m = 0;
  for (uint8_t i = 0; i < layout.channel_count; i++)
    m |= layout.channel_mask[i];

  *mask = m;
  return true;
}

#if !defined(NATIVE_TELEMETRY_TEST)
namespace {
// Filesystem-backed storage (QSPI flash via LittleFS / fs::FS)

File openTelemetryFileForRead(FILESYSTEM* fs, const char* filename) {
#if defined(NRF52_PLATFORM) || defined(STM32_PLATFORM)
  return fs->open(filename, FILE_O_READ);
#elif defined(RP2040_PLATFORM)
  return fs->open(filename, "r");
#else
  return fs->open(filename, "r");
#endif
}

File openTelemetryFileForWrite(FILESYSTEM* fs, const char* filename) {
#if defined(NRF52_PLATFORM) || defined(STM32_PLATFORM)
  return fs->open(filename, FILE_O_WRITE);
#elif defined(RP2040_PLATFORM)
  return fs->open(filename, "a");
#else
  return fs->open(filename, "a", true);
#endif
}
} // namespace

bool QSPIFlashTelemetryStorage::initialize() {
  if (!_fs)
    return false;

  _fs->remove(_filename);
  return true;
}

uint32_t QSPIFlashTelemetryStorage::getDataSize() {
  if (!_fs)
    return 0;

  File f = openTelemetryFileForRead(_fs, _filename);
  if (!f)
    return 0;

  uint32_t sz = f.size();
  f.close();
  return sz;
}

bool QSPIFlashTelemetryStorage::read(uint32_t offset, uint32_t size, void* buffer) {
  if (!_fs || !buffer)
    return false;

  File f = openTelemetryFileForRead(_fs, _filename);
  if (!f)
    return false;

  bool ok = false;
  if ((uint32_t)f.size() >= offset + size && f.seek(offset)) {
    int n = f.read((uint8_t*)buffer, size);
    ok = (n >= 0 && (uint32_t)n == size);
  }

  f.close();
  return ok;
}

bool QSPIFlashTelemetryStorage::append(uint32_t size, const void* buffer) {
  if (!_fs || !buffer || size == 0)
    return false;

  File f = openTelemetryFileForWrite(_fs, _filename);
  if (!f)
    return false;

  // Be explicit about position rather than relying on FILE_O_WRITE semantics
  // (which differ across NRF52 LittleFS vs RP2040 vs ESP32).
  uint32_t end = f.size();
  if (!f.seek(end)) {
    f.close();
    return false;
  }

  size_t n = f.write((const uint8_t*)buffer, size);
  f.close();
  return n == size;
}
#endif // !NATIVE_TELEMETRY_TEST


// I2C EEPROM storage (AT24C256C and similar)
#if ENABLE_I2C_EEPROM
// Size metadata block: 4-byte magic + u32 LE size, written at the very end of
// the EEPROM. Magic is checked alongside the log-header magic at offset 0 so
// stale device contents can't masquerade as a valid persisted size.
constexpr uint8_t  EEPROM_META_MAGIC[4] = { 'M', 'C', 'T', 'S' };
constexpr uint32_t EEPROM_META_BYTES    = sizeof(EEPROM_META_MAGIC) + sizeof(uint32_t);

EEPROMTelemetryStorage::EEPROMTelemetryStorage(I2C_eeprom* eeprom, uint32_t device_size)
    : _eeprom(eeprom), _device_size(device_size), _size(0) {
  _restoreSize();
}

EEPROMTelemetryStorage::~EEPROMTelemetryStorage() {
  delete _eeprom;
}

uint32_t EEPROMTelemetryStorage::getCapacity() const {
  return _device_size > EEPROM_META_BYTES ? _device_size - EEPROM_META_BYTES : 0;
}

bool EEPROMTelemetryStorage::initialize() {
  if (!_eeprom)
    return false;

  _size = 0;
  _clearMetadata();
  return true;
}

bool EEPROMTelemetryStorage::read(uint32_t offset, uint32_t size, void* buffer) {
  if (!_eeprom || !buffer)
    return false;

  if (offset + size > _size)
    return false;

  // I2C_eeprom addresses are uint16_t. AT24C256 has a 32 KB address space
  // so anything within _size fits.
  uint16_t got = _eeprom->readBlock((uint16_t)offset, (uint8_t*)buffer, (uint16_t)size);
  return got == size;
}

bool EEPROMTelemetryStorage::append(uint32_t size, const void* buffer) {
  if (!_eeprom || !buffer || size == 0)
    return false;

  if (_size + size > getCapacity())
    return false;

  int rc = _eeprom->writeBlock((uint16_t)_size, (const uint8_t*)buffer, (uint16_t)size);
  if (rc != 0) {
    MESH_DEBUG_PRINTLN("EEPROMTelemetryStorage::append: writeBlock rc=%d", rc);
    return false;
  }

  _size += size;
  // Update the size record AFTER the data write. A power loss between the
  // two leaves the data on the device but the size record one append behind,
  // so reboot recovers the previous logical size and the unrecorded bytes
  // are unreadable until the next successful append refreshes the size.
  _persistSize();
  return true;
}

void EEPROMTelemetryStorage::_restoreSize() {
  if (!_eeprom || _device_size < EEPROM_META_BYTES)
    return;

  uint8_t meta[EEPROM_META_BYTES];
  uint16_t meta_offset = (uint16_t)(_device_size - EEPROM_META_BYTES);
  uint16_t got = _eeprom->readBlock(meta_offset, meta, EEPROM_META_BYTES);
  if (got != EEPROM_META_BYTES)
    return;

  if (memcmp(meta, EEPROM_META_MAGIC, sizeof(EEPROM_META_MAGIC)) != 0)
    return;

  uint32_t persisted = 0;
  memcpy(&persisted, meta + sizeof(EEPROM_META_MAGIC), sizeof(persisted));
  if (persisted == 0 || persisted > getCapacity())
    return;

  // Cross-check the head of the EEPROM holds a real log header. Guards
  // against false positives if the EEPROM happens to contain MCTS bytes
  // at the end without any actual log written.
  uint8_t head_magic[sizeof(TELEMETRY_LOG_MAGIC)];
  if (_eeprom->readBlock(0, head_magic, sizeof(head_magic)) != sizeof(head_magic))
    return;

  if (memcmp(head_magic, TELEMETRY_LOG_MAGIC, sizeof(TELEMETRY_LOG_MAGIC)) != 0)
    return;

  _size = persisted;
}

void EEPROMTelemetryStorage::_persistSize() {
  if (!_eeprom || _device_size < EEPROM_META_BYTES)
    return;

  uint8_t meta[EEPROM_META_BYTES];
  memcpy(meta, EEPROM_META_MAGIC, sizeof(EEPROM_META_MAGIC));
  memcpy(meta + sizeof(EEPROM_META_MAGIC), &_size, sizeof(_size));
  uint16_t meta_offset = (uint16_t)(_device_size - EEPROM_META_BYTES);
  int rc = _eeprom->writeBlock(meta_offset, meta, EEPROM_META_BYTES);
  if (rc != 0)
    MESH_DEBUG_PRINTLN("EEPROMTelemetryStorage::_persistSize: writeBlock rc=%d", rc);
}

void EEPROMTelemetryStorage::_clearMetadata() {
  if (!_eeprom || _device_size < EEPROM_META_BYTES)
    return;

  uint8_t zeros[EEPROM_META_BYTES] = { 0 };
  uint16_t meta_offset = (uint16_t)(_device_size - EEPROM_META_BYTES);
  _eeprom->writeBlock(meta_offset, zeros, EEPROM_META_BYTES);
}
#endif // ENABLE_I2C_EEPROM
