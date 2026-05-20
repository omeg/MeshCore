"""Pure parsing library for MeshCore telemetry logs.

Decodes the export-format byte stream produced by the firmware's TelemetryLog
(see src/helpers/sensors/TelemetryLog.cpp). This module has no I/O, transport,
or storage dependencies — it just turns bytes into structured samples.

Export format:
  magic[4] = "MCTL"
  version[1]
  channel_count[1]
  timestamp_stride[2 LE]
  interval_s[4 LE]
  channels:
    lpp_channel[1]
    flags[2 LE]                    # subset of TELEM_LOG_* bits
    name[TELEMETRY_LOG_CHANNEL_NAME_LEN]   # NUL-padded ASCII

Body (repeats):
  if sample_index % timestamp_stride == 0:
    anchor_timestamp[4 LE]         # epoch s, or 0xFFFFFFFF = RTC not set
  for each channel, in TELEM_LOG_* bit order:
    fields per the channel's flags (sizes from _BIT_BYTE_SIZE)
"""

from __future__ import annotations

import io
import struct
import sys
from dataclasses import dataclass
from typing import Any, Iterator


# ----------------------------------------------------------------------
# Wire constants (must match firmware src/helpers/sensors)
# ----------------------------------------------------------------------

TELEMETRY_LOG_MAGIC = b"MCTL"
TELEMETRY_LOG_VERSION = 3
TELEMETRY_LOG_CHANNEL_NAME_LEN = 16
TELEMETRY_LOG_TIMESTAMP_INVALID = 0xFFFFFFFF

TELEM_LOG_VOLTAGE     = 0x01
TELEM_LOG_NOISE       = 0x02
TELEM_LOG_TEMPERATURE = 0x04
TELEM_LOG_PRESSURE    = 0x08
TELEM_LOG_HUMIDITY    = 0x10
TELEM_LOG_CURRENT     = 0x20
TELEM_LOG_LUMINOSITY  = 0x40
TELEM_LOG_RAIN        = 0x80
TELEM_LOG_ALL         = 0xFF

# Per-bit byte widths in the firmware's on-disk record format. iter_samples()
# reads in TELEM_LOG_* bit order (low bit first), matching how update() in
# TelemetryLog.cpp serializes each channel.
_TYPE_BYTE_SIZE = {
    TELEM_LOG_VOLTAGE:     1,
    TELEM_LOG_NOISE:       1,
    TELEM_LOG_TEMPERATURE: 2,
    TELEM_LOG_PRESSURE:    2,
    TELEM_LOG_HUMIDITY:    1,
    TELEM_LOG_CURRENT:     2,
    TELEM_LOG_LUMINOSITY:  2,
    TELEM_LOG_RAIN:        1,
}

TELEMETRY_LOG_VOLTAGE_BASE = 250
TELEMETRY_LOG_NOISE_BASE   = -150


# ----------------------------------------------------------------------
# Decoded data types
# ----------------------------------------------------------------------

class ProtocolError(RuntimeError):
    pass


@dataclass
class TelemetryLogHeader:
    version: int
    channel_count: int
    timestamp_stride: int
    interval_s: int


@dataclass
class TelemetryChannel:
    lpp_channel: int
    flags: int  # subset of TELEM_LOG_*
    name: str = ""  # human-readable label, may be empty


@dataclass
class TelemetrySample:
    sample_index: int
    is_anchor: bool
    timestamp: int                       # epoch seconds (or relative if RTC unset)
    lpp_channel: int
    voltage_v: float | None
    noise_dbm: float | None
    temperature_c: float | None
    pressure_hpa: float | None
    humidity_pct: float | None
    current_a: float | None
    luminosity_lux: float | None
    rain: int | None


# ----------------------------------------------------------------------
# Encoding helpers
# ----------------------------------------------------------------------

def flag_bytes(flags: int) -> int:
    """Number of body bytes a record contributes for a given flag mask."""
    return sum(size for bit, size in _TYPE_BYTE_SIZE.items() if flags & bit)


def header_size(channel_count: int) -> int:
    """Byte length of the export-format header for a log with N channels.

    Mirrors buildExportHeader() in TelemetryLog.cpp: 12 fixed bytes + per-channel
    entry of (1 lpp + 2 flags + TELEMETRY_LOG_CHANNEL_NAME_LEN name).
    """
    return 12 + (3 + TELEMETRY_LOG_CHANNEL_NAME_LEN) * channel_count


def first_anchor_ts(data: bytes, hdr_size: int) -> int | None:
    """Return the timestamp of the first anchor (sample 0), or None if the
    device's RTC wasn't set when the log was started.

    The body always begins with sample_index 0, which is always an anchor
    (sample_index % timestamp_stride == 0 for index 0 regardless of stride),
    so the four bytes immediately after the header are its u32 LE epoch ts.
    """
    if len(data) < hdr_size + 4:
        raise ProtocolError("data too short for first anchor timestamp")
    ts = struct.unpack("<I", data[hdr_size:hdr_size + 4])[0]
    return None if ts == TELEMETRY_LOG_TIMESTAMP_INVALID else ts


def body_offset_for_sample(
    sample_index: int, timestamp_stride: int, record_size: int
) -> int:
    """Byte offset (within the body) of `sample_index`.

    Walks blocks of (4-byte anchor + stride * record_size) so the result lands
    on the start of the requested sample's anchor (if it IS one) or on the
    start of its record bytes (if not). Useful for seeking to a partial
    re-import position.
    """
    blocks = sample_index // timestamp_stride
    leftover = sample_index - blocks * timestamp_stride
    body = blocks * (4 + timestamp_stride * record_size)
    if leftover > 0:
        body += 4 + leftover * record_size
    return body


# Per-type "no reading" sentinels written by the firmware when a sample is
# missing the type its channel mask declares. Mirrors the TELEMETRY_LOG_*_INVALID
# constants in src/helpers/sensors/TelemetryLog.cpp.
_SENTINEL_VOLTAGE     = 0x00
_SENTINEL_NOISE       = 0x00
_SENTINEL_TEMPERATURE = 0x7FFF       # int16 max positive
_SENTINEL_PRESSURE    = 0xFFFF
_SENTINEL_HUMIDITY    = 0xFF
_SENTINEL_CURRENT     = 0x7FFF       # int16 max positive
_SENTINEL_LUMINOSITY  = 0x0000
_SENTINEL_RAIN        = 0xFF


def _decode_voltage(b: int) -> float | None:
    if b == _SENTINEL_VOLTAGE:
        return None
    return (b + TELEMETRY_LOG_VOLTAGE_BASE) / 100.0


def _decode_temperature(raw_i16: int) -> float | None:
    if raw_i16 == _SENTINEL_TEMPERATURE:
        return None
    return raw_i16 / 10.0


def _decode_humidity(b: int) -> float | None:
    if b == _SENTINEL_HUMIDITY:
        return None
    return b / 2.0


def _decode_pressure(raw_u16: int) -> float | None:
    if raw_u16 == _SENTINEL_PRESSURE:
        return None
    return raw_u16 / 10.0


def _decode_noise(b: int) -> float | None:
    if b == _SENTINEL_NOISE:
        return None
    return float(b + TELEMETRY_LOG_NOISE_BASE)


def _decode_current(raw_i16: int) -> float | None:
    # Firmware writes signed mA (i16 LE). Convert to amps; negative = charging.
    if raw_i16 == _SENTINEL_CURRENT:
        return None
    return raw_i16 / 1000.0


def _decode_luminosity_fp(raw_u16: int) -> float | None:
    # Normalized 16-bit pseudo-float: bits 15..11 = biased exponent,
    # bits 10..0 = mantissa fraction with implicit leading 1.
    # value (lux) = (1 + m/2048) * 2^(e - 10). Mirrors encodeLuminosityFP()
    # in EnvironmentSensorManager.cpp. 0x0000 is the "no reading" sentinel.
    if raw_u16 == _SENTINEL_LUMINOSITY:
        return None
    e = (raw_u16 >> 11) & 0x1F
    m = raw_u16 & 0x7FF
    return (1.0 + m / 2048.0) * (2.0 ** (e - 10))


def normalize_pubkey(value: str) -> str:
    pk = value.strip().lower()
    if not pk:
        raise ValueError("empty pubkey")
    try:
        bytes.fromhex(pk)
    except ValueError as exc:
        raise ValueError("pubkey must be hex") from exc
    return pk


def short_pubkey(pubkey: str, n: int = 8) -> str:
    return pubkey[:n]


# ----------------------------------------------------------------------
# Stream-level parsers
# ----------------------------------------------------------------------

def parse_log_header(fh: Any) -> tuple[TelemetryLogHeader, list[TelemetryChannel]]:
    raw = fh.read(12)
    if len(raw) < 12:
        raise ProtocolError("data too short for telemetry log header")
    if raw[:4] != TELEMETRY_LOG_MAGIC:
        raise ProtocolError(f"bad magic: {raw[:4]!r}")
    version = raw[4]
    if version != TELEMETRY_LOG_VERSION:
        raise ProtocolError(f"unsupported log version: {version}")
    channel_count = raw[5]
    timestamp_stride = struct.unpack("<H", raw[6:8])[0]
    if timestamp_stride == 0:
        raise ProtocolError("timestamp stride must be non-zero")
    if channel_count == 0:
        raise ProtocolError("channel count must be non-zero")
    interval_s = struct.unpack("<I", raw[8:12])[0]

    channels: list[TelemetryChannel] = []
    entry_size = 3 + TELEMETRY_LOG_CHANNEL_NAME_LEN
    table = fh.read(entry_size * channel_count)
    if len(table) < entry_size * channel_count:
        raise ProtocolError("truncated channel table")
    for i in range(channel_count):
        base = entry_size * i
        lpp = table[base]
        cf = struct.unpack("<H", table[base + 1:base + 3])[0]
        raw_name = table[base + 3:base + 3 + TELEMETRY_LOG_CHANNEL_NAME_LEN]
        name = raw_name.split(b"\x00", 1)[0].decode("ascii", errors="replace").strip()
        channels.append(TelemetryChannel(lpp_channel=lpp, flags=cf, name=name))

    return (
        TelemetryLogHeader(
            version=version,
            channel_count=channel_count,
            timestamp_stride=timestamp_stride,
            interval_s=interval_s,
        ),
        channels,
    )


def aligned_byte_count(
    received_bytes: int,
    start_sample_index: int,
    timestamp_stride: int,
    record_size: int,
) -> int:
    """Return the number of received bytes covering whole samples.

    Truncating the buffer to this length means iter_samples() will never see a
    half-record. Anchor-vs-record-only depends on sample index, so we walk.
    """
    pos = 0
    n = 0
    while pos < received_bytes:
        cur = start_sample_index + n
        need = (4 if cur % timestamp_stride == 0 else 0) + record_size
        if pos + need > received_bytes:
            break
        pos += need
        n += 1
    return pos


def iter_samples(
    fh: Any,
    header: TelemetryLogHeader,
    channels: list[TelemetryChannel],
    start_sample_index: int = 0,
    prior_anchor_ts: int = 0,
    prior_anchor_index: int = 0,
    has_prior_anchor: bool = False,
) -> Iterator[list[TelemetrySample]]:
    """Yield, per sample-tick, a list of per-channel TelemetrySamples.

    A tick is one moment in time; each channel emits its own measurement at
    that tick. `prior_anchor_*` are used when resuming mid-block — the very
    first sample we see may not be an anchor, in which case we need the
    previous anchor's timestamp+index to derive `timestamp`.
    """
    record_size = sum(flag_bytes(c.flags) for c in channels)
    sample_index = start_sample_index
    anchor_ts = prior_anchor_ts
    anchor_idx = prior_anchor_index
    has_valid_anchor = has_prior_anchor
    warned_invalid_anchor = False

    while True:
        is_anchor = (sample_index % header.timestamp_stride) == 0
        if is_anchor:
            ts_bytes = fh.read(4)
            if len(ts_bytes) == 0:
                return
            if len(ts_bytes) < 4:
                raise ProtocolError(f"truncated anchor timestamp at sample {sample_index}")
            raw_ts = struct.unpack("<I", ts_bytes)[0]
            if raw_ts == TELEMETRY_LOG_TIMESTAMP_INVALID:
                if not warned_invalid_anchor:
                    warned_invalid_anchor = True
                    print(
                        "warning: anchor timestamp is 0xFFFFFFFF (RTC not set); "
                        "using relative timestamps",
                        file=sys.stderr,
                    )
                if not has_valid_anchor:
                    anchor_ts = 0
                    anchor_idx = sample_index
                    has_valid_anchor = True
            else:
                anchor_ts = raw_ts
                anchor_idx = sample_index
                has_valid_anchor = True

        record = fh.read(record_size)
        if len(record) == 0:
            if is_anchor:
                raise ProtocolError(f"missing record body for anchored sample {sample_index}")
            return
        if len(record) < record_size:
            raise ProtocolError(f"truncated record body at sample {sample_index}")

        if not has_valid_anchor:
            raise ProtocolError(
                f"sample {sample_index} has no preceding anchor; "
                f"resume must pass prior_anchor_ts/index"
            )
        timestamp = anchor_ts + (sample_index - anchor_idx) * header.interval_s
        per_channel: list[TelemetrySample] = []
        offset = 0
        for ch in channels:
            voltage_v = noise_dbm = temperature_c = pressure_hpa = humidity_pct = None
            current_a = luminosity_lux = None
            rain: int | None = None
            if ch.flags & TELEM_LOG_VOLTAGE:
                voltage_v = _decode_voltage(record[offset]); offset += 1
            if ch.flags & TELEM_LOG_NOISE:
                noise_dbm = _decode_noise(record[offset]); offset += 1
            if ch.flags & TELEM_LOG_TEMPERATURE:
                t_raw = struct.unpack("<h", record[offset:offset + 2])[0]
                temperature_c = _decode_temperature(t_raw); offset += 2
            if ch.flags & TELEM_LOG_PRESSURE:
                p_raw = struct.unpack("<H", record[offset:offset + 2])[0]
                pressure_hpa = _decode_pressure(p_raw); offset += 2
            if ch.flags & TELEM_LOG_HUMIDITY:
                humidity_pct = _decode_humidity(record[offset]); offset += 1
            if ch.flags & TELEM_LOG_CURRENT:
                c_raw = struct.unpack("<h", record[offset:offset + 2])[0]
                current_a = _decode_current(c_raw); offset += 2
            if ch.flags & TELEM_LOG_LUMINOSITY:
                l_raw = struct.unpack("<H", record[offset:offset + 2])[0]
                luminosity_lux = _decode_luminosity_fp(l_raw); offset += 2
            if ch.flags & TELEM_LOG_RAIN:
                rain_byte = record[offset]; offset += 1
                rain = None if rain_byte == _SENTINEL_RAIN else (1 if rain_byte else 0)

            per_channel.append(TelemetrySample(
                sample_index=sample_index,
                is_anchor=is_anchor,
                timestamp=timestamp,
                lpp_channel=ch.lpp_channel,
                voltage_v=voltage_v,
                noise_dbm=noise_dbm,
                temperature_c=temperature_c,
                pressure_hpa=pressure_hpa,
                humidity_pct=humidity_pct,
                current_a=current_a,
                luminosity_lux=luminosity_lux,
                rain=rain,
            ))

        yield per_channel
        sample_index += 1


# ----------------------------------------------------------------------
# Convenience wrapper around a complete .telemetry file or byte blob
# ----------------------------------------------------------------------

class TelemetryLog:
    """High-level view of a complete telemetry log in export format.

    Accepts the raw bytes a .telemetry file contains (or any bytes-like blob
    matching the export layout). Parses the header eagerly so callers can
    inspect channel layout before iterating samples.
    """

    def __init__(self, data: bytes) -> None:
        self.data = data
        self._stream = io.BytesIO(data)
        self.header, self.channels = parse_log_header(self._stream)
        self.body_offset = self._stream.tell()
        self.record_size = sum(flag_bytes(c.flags) for c in self.channels)
        if self.record_size == 0:
            raise ProtocolError("record size is zero (no enabled flags on any channel)")

    @classmethod
    def from_file(cls, path: str) -> "TelemetryLog":
        with open(path, "rb") as fh:
            return cls(fh.read())

    def iter_samples(self) -> Iterator[list[TelemetrySample]]:
        """Iterate over every sample-tick in the log body."""
        body = io.BytesIO(self.data[self.body_offset:])
        # Trim to a sample-aligned tail so a truncated trailing record can't
        # raise mid-iteration. iter_samples already enforces this internally,
        # but pre-aligning gives callers a stable byte budget to reason about.
        aligned = aligned_byte_count(
            len(self.data) - self.body_offset,
            0,
            self.header.timestamp_stride,
            self.record_size,
        )
        body = io.BytesIO(self.data[self.body_offset:self.body_offset + aligned])
        yield from iter_samples(body, self.header, self.channels)
