# Telemetry

MeshCore nodes report sensor and radio measurements through two complementary
mechanisms:

1. **On-demand telemetry**: a remote node issues
   `REQ_TYPE_GET_TELEMETRY_DATA` and the responder replies with a single
   [CayenneLPP][lpp]-encoded snapshot of "right now". This is the lightweight
   path used by chat clients to show a node's current battery, temperature,
   etc.
2. **Telemetry logging**: the node samples itself on a fixed interval and
   appends the readings to a compact binary log on local storage. The log can
   later be fetched over the mesh, parsed offline, and pushed into a
   time-series database. This is the path used to build long-running graphs
   of repeater health and environmental sensors.

This document covers both, with most of the depth on telemetry logging.
For the underlying wire envelopes see
[Companion Protocol](./companion_protocol.md) and
[Payloads](./payloads.md); for operator-facing controls see
[CLI Commands → Telemetry Logging](./cli_commands.md#telemetry-logging).

[lpp]: https://docs.mydevices.com/docs/lorawan/cayenne-lpp

## Table of Contents

- [Telemetry](#telemetry)
  - [Table of Contents](#table-of-contents)
  - [Overview](#overview)
  - [Channels and Types](#channels-and-types)
  - [On-Demand Telemetry](#on-demand-telemetry)
  - [Telemetry Logging](#telemetry-logging)
    - [Storage backends](#storage-backends)
    - [Operator workflow](#operator-workflow)
    - [Mesh request/response](#mesh-requestresponse)
    - [Export (wire) format](#export-wire-format)
    - [Per-type encoding and sentinels](#per-type-encoding-and-sentinels)
  - [End-to-End Pipeline](#end-to-end-pipeline)
  - [Tooling](#tooling)

---

## Overview

The firmware groups its sensors into **channels**, each identified by a small
integer (the CayenneLPP "channel" byte). The repeater itself uses
`TELEM_CHANNEL_SELF = 0`; external sensors register their own channel numbers
through `SensorManager`. Each channel can produce one or more typed readings
(voltage, temperature, ...); the same value types repeat across channels, so a
two-channel node with a battery and an environmental sensor might report
voltage on channel 0 and temperature/humidity on channel 1.

Both telemetry paths share this channel/type model. The on-demand path emits
a snapshot of all readings the requester is permitted to see; the logging
path captures a fixed subset (chosen at `tlog start`) at a fixed cadence.

---

## Channels and Types

Logged types are identified by a `TELEMETRY_TYPE_*` bit mask (declared in
`src/helpers/sensors/TelemetryLog.h`). Bit order is also the serialization
order in the log.

| Bit    | Name                       | Source                                | Per-sample bytes |
|--------|----------------------------|---------------------------------------|------------------|
| `0x01` | `TELEMETRY_TYPE_VOLTAGE`   | Battery / supply voltage              | 1                |
| `0x02` | `TELEMETRY_TYPE_NOISE`     | Radio noise floor (self channel only) | 1                |
| `0x04` | `TELEMETRY_TYPE_TEMPERATURE` | Temperature sensor                  | 2                |
| `0x08` | `TELEMETRY_TYPE_PRESSURE`  | Barometric pressure                   | 2                |
| `0x10` | `TELEMETRY_TYPE_HUMIDITY`  | Relative humidity                     | 1                |
| `0x20` | `TELEMETRY_TYPE_CURRENT`   | Current (charge/discharge)            | 2                |
| `0x40` | `TELEMETRY_TYPE_LUMINOSITY`| Ambient light                         | 2                |
| `0x80` | `TELEMETRY_TYPE_RAIN`      | Rain (digital input, boolean)         | 1                |

`TELEMETRY_TYPE_ALL` (`0x00FF`) is the union of the bits above. Noise is
intentionally restricted to the self channel because it is a radio metric of
the node itself, not of any attached sensor.

The CLI accepts the lowercase short names (`volt`, `noise`, `temp`, `press`,
`humi`, `curr`, `lumi`, `rain`) and the literal `all`, or a raw hex mask
(e.g. `0x4f`). See [`tlog start`](./cli_commands.md#start-telemetry-logging).

---

## On-Demand Telemetry

A current snapshot is fetched by sending `REQ_TYPE_GET_TELEMETRY_DATA` over a
`PAYLOAD_TYPE_REQ`-typed mesh packet. The response carries a CayenneLPP buffer
(channel/type-tagged, big-endian) with every reading the responder is willing
to share with the requester:

| Field        | Size (bytes)    | Description                                                      |
|--------------|-----------------|------------------------------------------------------------------|
| req type     | 1               | `0x03` (`REQ_TYPE_GET_TELEMETRY_DATA`)                           |
| perm mask    | 1               | Inverse permission mask; remaining bytes reserved for future use |

| Reply field     | Size (bytes)    | Description                                                                                                                                                                                              |
|-----------------|-----------------|----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------|
| timestamp tag   | 4               | Reflected sender timestamp                                                                                                                                                                               |
| CayenneLPP data | rest of payload | Per-channel readings. Guests are limited to `TELEM_PERM_BASE \| TELEM_PERM_ENVIRONMENT` (battery + environmental sensors); admins receive everything the responder's sensor manager exposes |

Companion apps trigger this via `CMD_SEND_TELEMETRY_REQ` (deprecated) or the
generic `CMD_SEND_BINARY_REQ` (`0x32`) and receive
`PUSH_CODE_TELEMETRY_RESPONSE` (`0x8B`) when the remote responds.

The on-demand path is fully captured by the existing request/response
mechanism described in [Payloads](./payloads.md#request) and exposes no
firmware-side state beyond the live sensor readings.

---

## Telemetry Logging

Telemetry logging adds two things on top of the on-demand path:

1. **A scheduled sampler** on the node. Every `interval_s` seconds the node
   re-runs the same sensor query, encodes the selected fields into a fixed
   binary record, and appends the record to a `TelemetryStorage` backend.
2. **A pull protocol** so an admin client can fetch the accumulated bytes
   later and decode them.

Both pieces are gated behind `ENABLE_TELEMETRY_LOG`. The current implementation
lives in `src/helpers/sensors/TelemetryLog.{h,cpp}` and is wired up by the
example repeater in `examples/simple_repeater/`.

### Storage backends

`TelemetryStorage` is an abstract append-only blob:

- **`QSPIFlashTelemetryStorage`**: wraps an Adafruit_LittleFS / `fs::FS`
  filesystem and stores the log as a single file. Used on nRF52 boards with
  QSPI flash. Requires 4-byte aligned writes; the log layout pads samples
  accordingly.
- **`EEPROMTelemetryStorage`**: wraps an `I2C_eeprom` device (designed
  around AT24C256C-class 32 KiB parts, but works with any size the library
  supports). Survives reboots by reserving the last 8 bytes for a metadata
  block (4-byte magic + 4-byte LE size). Available only when the firmware
  was built with `ENABLE_I2C_EEPROM`.

Both backends report their byte count via `getDataSize()` and an optional
upper bound via `getCapacity()`. `tlog status` uses the capacity (when known)
to print a coarse "fills in ~Nd Nh" ETA. Status distinguishes export bytes
(the compact wire/file format fetched by host tools) from storage bytes (the
physical bytes needed on the backend, including alignment padding and any
unflushed RAM batch).

When fixed-size storage fills, the logger continues appending samples to its
RAM batch buffer. While the logger remains active, fetches read the stored log
plus that RAM-only tail. Commands that would stop telemetry logging refuse to
discard an unflushed tail unless the operator adds `force`.

If the storage has less than one full RAM batch left, the logger first writes
the largest prefix that ends on a complete sample. This avoids stranding the
last partial batch of storage capacity; only the few bytes too small for one
more complete stored record remain unused before the RAM-only tail fills.

Once neither storage nor RAM can hold the next complete sample, no further
samples are accepted and the existing stored-plus-RAM log remains fetchable.
A normal stop continues to protect that RAM tail; a forced stop or remote
restart may discard the tail and then start with freshly initialized storage.

### Operator workflow

The on-device half is driven entirely from the CLI:

```
tlog start 60 volt,temp,humi 30   # 60s interval, three types, anchor every 30 samples
tlog status                       # current state, sample count, export/storage bytes, ETA
tlog flags                        # currently-captured types
tlog stop                         # flush RAM buffer, leave log on storage
tlog stop force                   # stop anyway if the RAM tail cannot be flushed
tlog erase                        # discard storage contents (requires stop first)
```

See [CLI Commands -> Telemetry Logging](./cli_commands.md#telemetry-logging)
for the full reference. Once a log is running, the node also exposes it to
admin clients via the mesh request below.

### Mesh request/response

Telemetry-log fetching uses request type `0x08`
(`REQ_TYPE_GET_TELEMETRY_LOG`) inside a normal `PAYLOAD_TYPE_REQ`. Companion
apps usually generate the request through `CMD_SEND_BINARY_REQ` (see
[Companion Protocol -> Send Binary Request](./companion_protocol.md#8-send-binary-request));
the node's `PUSH_CODE_BINARY_RESPONSE` (`0x8C`) carries the reply.

Request body (12 bytes):

| Offset | Size | Field         | Description                                                   |
|--------|------|---------------|---------------------------------------------------------------|
| 0      | 1    | req type      | `0x08` (`REQ_TYPE_GET_TELEMETRY_LOG`)                         |
| 1      | 1    | version       | `0x01` (`TELEM_LOG_REQ_VERSION`)                              |
| 2      | 1    | chunk_len     | Max bytes of log data to return (0 = max allowed)             |
| 3      | 1    | command       | `0x00` fetch chunk, `0x01` restart active log with current parameters |
| 4      | 4    | offset (LE)   | Byte offset into the log to start reading                     |
| 8      | 4    | nonce (LE)    | Caller-supplied nonce; opaque to the responder                |

Response body (header is always 19 bytes; data follows for the OK status):

| Offset | Size | Field          | Description                                                                                          |
|--------|------|----------------|------------------------------------------------------------------------------------------------------|
| 0      | 4    | timestamp (LE) | Sender timestamp reflected from the request                                                          |
| 4      | 1    | status         | Status code (see below). Bit `0x80` is set when telemetry logging is **active** on the responder.    |
| 5      | 1    | version        | `0x01` (`TELEM_LOG_RESP_VERSION`)                                                                    |
| 6      | 1    | chunk_len      | Number of payload bytes in `chunk_data`                                                              |
| 7      | 4    | total_size     | Total log size on the responder, in exported (logical) bytes                                         |
| 11     | 4    | offset (LE)    | Offset of `chunk_data` within the log                                                                |
| 15     | 4    | remaining (LE) | Bytes remaining after this chunk (`total_size - (offset + chunk_len)`)                               |
| 19     | n    | chunk_data     | `chunk_len` bytes of raw log data starting at `offset`                                               |

Status values (low 7 bits):

| Value  | Name                       | Meaning                                                  |
|--------|----------------------------|----------------------------------------------------------|
| `0x00` | `RESP_TELEM_LOG_OK`        | Header (and `chunk_data` if any) valid                   |
| `0x01` | `RESP_TELEM_LOG_NO_FILE`   | No log present (storage empty / no active session)       |
| `0x02` | `RESP_TELEM_LOG_BAD_REQ`   | Wrong version or malformed request                       |
| `0x03` | `RESP_TELEM_LOG_READ_FAIL` | Storage read error (`total_size` / `offset` still valid) |
| `0x04` | `RESP_TELEM_LOG_UNAUTH`    | Sender is not an admin client                            |
| `0x05` | `RESP_TELEM_LOG_NOT_ACTIVE` | Restart requested, but telemetry logging is not active   |
| `0x06` | `RESP_TELEM_LOG_RESTART_FAIL` | Restart requested, but the new log could not be started |

For command `0x01`, the responder discards the active log, reinitializes the
storage backend, and starts a new telemetry log using the current active
`interval_s`, flags, and `timestamp_stride`.

Chunk size considerations:

- Each request specifies `chunk_len`; the responder caps it at
  `TELEM_LOG_MAX_CHUNK_LEN` (currently 144) and at `MAX_PACKET_PAYLOAD - 19`.
  The companion radio further fragments responses into BLE notifications, so
  client libraries should not assume any particular notification carries a
  whole chunk.
- The export header (12 bytes plus 19 per channel — see below) may exceed
  one chunk for logs with many channels; clients must be prepared to read
  the header across multiple chunks before they know the channel layout.

Mesh routing details:

- Telemetry log **requests** can travel flood or direct, but **responses**
  are always returned direct (via the known out-path) or zero-hop. This keeps
  the responder from broadcasting potentially large payloads back across the
  whole mesh.
- Logging access is admin-only; guests get `RESP_TELEM_LOG_UNAUTH` regardless
  of whether the log exists.

### Export (wire) format

The bytes returned in `chunk_data` form the firmware's *export* representation
of the log. Storage alignment padding is stripped on the way out; what the
client sees is the logical stream a parser can read sequentially.

Header (12 bytes + 19 per channel):

```
magic[4]            = "MCTL"
version[1]          = 3
channel_count[1]
timestamp_stride[2 LE]   number of samples between epoch anchors
interval_s[4 LE]         seconds between samples
for each channel:
  lpp_channel[1]                LPP channel number (0 = self)
  flags[2 LE]                   TELEMETRY_TYPE_* bit mask for this channel
  name[16]                      ASCII channel label, NUL-padded
```

Body (repeats until the log ends):

```
if sample_index % timestamp_stride == 0:
  anchor_timestamp[4 LE]        epoch seconds, or 0xFFFFFFFF if RTC was unset
for each channel, in TELEMETRY_TYPE_* bit order:
  for each bit set in that channel's flags, in bit order:
    encoded value (per-type size below)
```

`interval_s` and the anchor stream together let consumers timestamp every
sample without storing per-sample timestamps:

```
sample_time(i) = anchor_for_block(i) + (i % timestamp_stride) * interval_s
```

The on-storage layout is similar but pads each sample (and each anchor +
sample) up to the backend's `getRequiredAlignment()`. Offline readers
re-derive the count of stored samples from the on-storage size and the
alignment recorded in the stored layout. The exported format never includes
that padding.

### Per-type encoding and sentinels

All multi-byte fields in the exported body are stored **little-endian** (the
header is also LE, note that this differs from CayenneLPP's big-endian
on-the-wire payloads). "Raw" is the value as it appears in the live LPP
buffer; "stored" is what lands in the log. A sentinel value is emitted when
the channel's mask declares a type but the sample didn't carry one (sensor
read failed, etc.):

| Type        | Bytes | Encoding (stored)                           | Sentinel | Value range / notes                                       |
|-------------|------:|---------------------------------------------|---------:|-----------------------------------------------------------|
| Voltage     | 1     | `raw - 250` (raw is centivolts, u16BE)      | `0x00`   | 2.51 V .. 5.05 V (1 .. 255)                               |
| Noise       | 1     | `raw + 150` (raw is dBm, i16)               | `0x00`   | −149 dBm .. +105 dBm (1 .. 255)                           |
| Temperature | 2     | i16 (`raw * 10` deg C)                      | `0x7FFF` | 3276.7 deg C is impossible; valid range covers normal env |
| Pressure    | 2     | u16 (`raw * 10` hPa)                        | `0xFFFF` | 6553.5 hPa is impossible                                  |
| Humidity    | 1     | u8 (`raw * 2` %)                            | `0xFF`   | 127.5 % is impossible                                     |
| Current     | 2     | i16 (`raw * 1000` mA; negative = charging)  | `0x7FFF` | 32.767 A is impossible at our scale                       |
| Luminosity  | 2     | u16 pseudo-float (see `encodeLuminosityFP`) | `0x0000` | Reserved-as-invalid by the encoder                        |
| Rain        | 1     | `raw ? 1 : 0`                               | `0xFF`   | Digital input                                             |

The Python parsing library returns `None` for any field that equals its
sentinel, so downstream callers see "no reading" rather than a wild number.

The voltage and noise dynamic ranges are narrowed in exchange for fitting
them in a single byte each. If you need a value outside the supported range
on a specific deployment, switch to a 2-byte encoding by changing the
relevant constants in `TelemetryLog.cpp` (and bumping the wire version).

---

## End-to-End Pipeline

The reference operator workflow looks like this:

```
┌──────────────────────┐   ┌─────────────────────┐   ┌──────────────────────┐
│ Repeater (firmware)  │   │ Companion node      │   │ Operator host        │
│                      │   │ (BLE + mesh)        │   │ (Python tools)       │
│ samples sensors      │   │                     │   │                      │
│ -> TelemetryStorage  │<--| CMD_SEND_BINARY_REQ │<--│ telem_fetch.py       │
│                      │   │ (REQ_TYPE_GET_      │   │                      │
│ TelemetryLog::read   │-->│   TELEMETRY_LOG)    │-->│ writes .telemetry    │
│ chunked responses    │   │ PUSH_CODE_BINARY_   │   │ file + .state.json   │
│                      │   │   RESPONSE          │   │                      │
└──────────────────────┘   └─────────────────────┘   │ telem_import.py      │
                                                     │   parses .telemetry  │
                                                     │   -> InfluxDB v2     │
                                                     └──────────────────────┘
```

The operator runs `tlog start` on each repeater they care about, lets the
nodes accumulate samples, then periodically uses the host-side scripts under
`telemetry/` to pull and ingest the data.

## Tooling

A reference Python toolchain lives in [`telemetry/`](../telemetry) at the
repository root:

- [`telemetry.py`](../telemetry/telemetry.py): pure parsing library for the
  export-format byte stream. Has no I/O or transport dependency; useful from
  notebooks or other importers.
- [`telem_fetch.py`](../telemetry/telem_fetch.py): BLE fetcher built on the
  upstream `meshcore` Python library. Pulls the log from one repeater, saves
  it as a session-stamped `.telemetry` file alongside a small JSON state
  file, and resumes in place across runs.
- [`telem_import.py`](../telemetry/telem_import.py): InfluxDB v2 importer.
  Reads `.telemetry` files, derives per-sample timestamps, and writes
  per-(channel, type) points to a `telemetry` measurement.

The fetcher's file convention is:

```
<pubkey-8hex>-<YYYYMMDDTHHMMSSZ>.telemetry           # session-stamped log
<pubkey-8hex>-<wallclock>-nortc.telemetry            # device RTC was unset
<pubkey-8hex>.state.json                             # resume state
```

When the fetcher detects that the on-device log was reset (header or
first-anchor changed, or `total_size` shrunk), it starts a fresh session
file. The importer then sees the new filename, finishes ingesting any
remaining bytes of the old file, and removes obsolete session files on the
next run.

The InfluxDB schema is documented in the header comment of
[`telem_import.py`](../telemetry/telem_import.py).
