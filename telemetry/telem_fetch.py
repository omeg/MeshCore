#!/usr/bin/env python3
"""Pull a telemetry log from a MeshCore repeater and save the raw bytes
to disk in the firmware's export format (see meshcore_telem.parse_log_header
for the layout).

One file per device log session, appended in place across pulls.
----------------------------------------------------------------
The filename's timestamp is the device's first anchor (sample 0).
Subsequent pulls of the same session resume into the same file: prior
bytes are read from disk, only the new tail is fetched from the device,
and the file is rewritten atomically. The fetcher decides "same session"
by comparing the device's current header bytes and first-anchor timestamp
against a per-node JSON state file (``<pubkey8>.state.json`` alongside
the binary log). A header / first-anchor change, or a shrunk total_size,
is treated as a device-side log reset and starts a brand-new session file.

Filename: ``<pubkey_8hex>-<YYYYMMDDTHHMMSSZ>.telemetry`` (UTC of the first
anchor), or ``<pubkey_8hex>-<wallclock>-nortc.telemetry`` if the device's
RTC wasn't set when the log was started. Output directory is configurable
via --output-dir (default: current working directory).

The state file also carries the importer's state, preserved untouched
by the fetcher so the two tools share a single source of truth without
stepping on each other.

The first read of each pull may span multiple chunks: the export header
plus the first anchor timestamp can exceed a single chunk for logs with
many channels (about 6+ at TELEM_LOG_MAX_CHUNK_LEN), so the fetcher loops
until it has enough bytes to derive the session filename and resume state.

Transport (BLE connection management, framing, reconnect, event dispatch)
is delegated to the ``meshcore`` PyPI library. The binary-request command
frame is built and sent directly via ``mc.commands.send()``; the response
is read off the generic ``BINARY_RESPONSE`` event matched by its 4-byte
tag (the ``expected_ack`` returned in the ``MSG_SENT`` event for the send).
"""

from __future__ import annotations

import argparse
import asyncio
import io
import json
import os
import random
import struct
import sys
from dataclasses import dataclass
from datetime import datetime, timezone
from typing import TYPE_CHECKING, Any

from telemetry import (
    ProtocolError,
    first_anchor_ts,
    header_size,
    normalize_pubkey,
    parse_log_header,
    short_pubkey,
)


# Real imports happen lazily so --scan works without meshcore installed.
if TYPE_CHECKING:
    from bleak import BleakScanner  # noqa: F401
    from meshcore import MeshCore  # noqa: F401
    from meshcore.events import EventType  # noqa: F401
else:
    try:
        from bleak import BleakScanner
    except ImportError:
        BleakScanner = None

    try:
        from meshcore import MeshCore
        from meshcore.events import EventType
    except ImportError:
        MeshCore = None
        EventType = None


# ----------------------------------------------------------------------
# Wire protocol constants (must match firmware)
# ----------------------------------------------------------------------

REQ_TYPE_GET_TELEMETRY_LOG = 0x08
TELEM_LOG_REQ_VERSION      = 0x01

RESP_TELEM_LOG_OK          = 0x00
RESP_TELEM_LOG_NO_FILE     = 0x01
RESP_TELEM_LOG_BAD_REQ     = 0x02
RESP_TELEM_LOG_READ_FAIL   = 0x03
RESP_TELEM_LOG_UNAUTH      = 0x04
RESP_TELEM_LOG_NOT_ACTIVE  = 0x05
RESP_TELEM_LOG_RESTART_FAIL = 0x06

TELEM_LOG_CMD_FETCH        = 0x00
TELEM_LOG_CMD_RESTART      = 0x01

TELEM_LOG_STATUS_NAMES = {
    RESP_TELEM_LOG_OK:        "ok",
    RESP_TELEM_LOG_NO_FILE:   "no_file",
    RESP_TELEM_LOG_BAD_REQ:   "bad_request",
    RESP_TELEM_LOG_READ_FAIL: "read_failed",
    RESP_TELEM_LOG_UNAUTH:    "unauthorized",
    RESP_TELEM_LOG_NOT_ACTIVE: "not_active",
    RESP_TELEM_LOG_RESTART_FAIL: "restart_failed",
}

# Per-chunk byte ceiling. The companion's BLE notification framing tops out at
# MAX_FRAME_SIZE = 172. Each binary response frame is:
#   PUSH_CODE_BINARY_RESPONSE(1) + reserved(1) + tag(4) + reply_payload(N)
# = 6-byte PUSH wrapper. reply_payload is the 19-byte response header plus
# chunk_data, but the 4-byte sender_timestamp is lifted out and reused as the
# wrapper's tag, so it's counted once: total frame = 6 + 19 - 4 + chunk_len =
# 21 + chunk_len. That leaves 151 bytes for chunk_data.
# Testing shows that anything above 136 is very unreliable.
TELEM_LOG_MAX_CHUNK_LEN  = 136
TELEM_LOG_CHUNK_ATTEMPTS = 5
TELEM_LOG_CHUNK_RETRY_DELAY_S = 5


@dataclass
class LogChunk:
    status: int
    version: int
    chunk_len: int
    active: bool
    total_size: int
    offset: int
    remaining: int
    data: bytes


# ----------------------------------------------------------------------
# Library availability checks
# ----------------------------------------------------------------------

def _require_meshcore() -> None:
    if MeshCore is None:
        raise SystemExit(
            "Missing dependency: meshcore\n"
            "Install it with: python -m pip install meshcore"
        )


def _require_bleak() -> None:
    if BleakScanner is None:
        raise SystemExit("Missing dependency: bleak\nInstall it with: python -m pip install bleak")


# Companion-protocol command byte that says "send this as a binary request to
# the given mesh destination". The framed payload that follows it on the wire
# is: 32-byte destination pubkey || 1-byte request_type || request_data.
COMPANION_CMD_BINARY_REQ = 0x32


# ----------------------------------------------------------------------
# BLE discovery
# ----------------------------------------------------------------------

def _parse_pubkey(hex_value: str) -> bytes:
    raw = bytes.fromhex(hex_value)
    if len(raw) != 32:
        raise argparse.ArgumentTypeError("repeater pubkey must be 32 bytes / 64 hex chars")
    return raw


async def _scan_for_devices(timeout: float, name_prefix: str) -> int:
    _require_bleak()
    devices = await BleakScanner.discover(timeout=timeout)
    found = 0
    for device in sorted(devices, key=lambda item: (item.name or "", item.address)):
        if device.name and device.name.startswith(name_prefix):
            print(f"{device.address}\t{device.name}")
            found += 1
    return 0 if found else 1


async def _resolve_ble_address(args: argparse.Namespace) -> str:
    if args.address:
        return args.address

    _require_bleak()
    devices = await BleakScanner.discover(timeout=args.scan_timeout)
    matches = []
    for device in devices:
        if args.ble_name and device.name == args.ble_name:
            matches.append(device)
        elif args.ble_name_prefix and device.name and device.name.startswith(args.ble_name_prefix):
            matches.append(device)

    if not matches:
        target = args.ble_name or args.ble_name_prefix
        raise SystemExit(f"no BLE device found for {target!r}")
    if len(matches) > 1 and not args.ble_name:
        print("Multiple matching companion devices found:", file=sys.stderr)
        for device in sorted(matches, key=lambda item: (item.name or "", item.address)):
            print(f"  {device.address}  {device.name}", file=sys.stderr)
        raise SystemExit("rerun with --address or --ble-name")

    return matches[0].address


# ----------------------------------------------------------------------
# Fetch session: owns the MeshCore handle and one chunk-request method.
# Transport-level reconnect is handled by the meshcore lib via auto_reconnect.
# ----------------------------------------------------------------------

class FetchSession:
    def __init__(self, args: argparse.Namespace) -> None:
        self.args = args
        self.mc: Any | None = None
        self.repeater: dict[str, Any] | None = None
        self.repeater_pubkey_hex: str = ""

    async def connect(self) -> None:
        _require_meshcore()
        address = await _resolve_ble_address(self.args)
        self.mc = await MeshCore.create_ble(
            address=address,
            auto_reconnect=True,
            max_reconnect_attempts=self.args.reconnect_attempts,
            default_timeout=self.args.timeout,
        )
        if self.mc is None:
            raise SystemExit("failed to connect to BLE device")

        await self.mc.ensure_contacts()
        contact = self._lookup_repeater()
        if contact is None:
            raise SystemExit(self._lookup_failure_msg())
        self.repeater = contact
        self.repeater_pubkey_hex = normalize_pubkey(contact.get("public_key", ""))

        if self.args.password:
            login = await self.mc.commands.send_login_sync(contact, self.args.password)
            if login is None or login.type == EventType.ERROR:
                raise SystemExit("login to repeater failed")

    def _lookup_repeater(self) -> dict[str, Any] | None:
        assert self.mc is not None
        # Prefer pubkey when both are given, it's unambiguous.
        if self.args.repeater_pubkey:
            return self.mc.get_contact_by_key_prefix(self.args.repeater_pubkey.hex())
        if self.args.repeater_name:
            return self.mc.get_contact_by_name(self.args.repeater_name)
        return None

    def _lookup_failure_msg(self) -> str:
        if self.args.repeater_pubkey:
            return f"repeater with pubkey prefix {self.args.repeater_pubkey.hex()[:8]}... not in contacts"
        return f"repeater named {self.args.repeater_name!r} not in contacts"

    async def close(self) -> None:
        if self.mc is not None:
            try:
                await self.mc.disconnect()
            except Exception:
                pass
            self.mc = None

    async def request_chunk(self, offset: int, chunk_size: int, timeout: float | None = None) -> LogChunk:
        return await self._request_log_command(TELEM_LOG_CMD_FETCH, offset, chunk_size, timeout)

    async def restart_log(self, timeout: float | None = None) -> LogChunk:
        return await self._request_log_command(TELEM_LOG_CMD_RESTART, 0, 0, timeout)

    async def _request_log_command(
        self,
        command: int,
        offset: int,
        chunk_size: int,
        timeout: float | None = None,
    ) -> LogChunk:
        """One round trip: request -> BINARY_RESPONSE -> parsed LogChunk."""
        assert self.mc is not None and self.repeater is not None
        actual_timeout = self.args.timeout if timeout is None else timeout

        # Telemetry-log request payload (the "request_data" tail of a binary
        # request on the companion protocol):
        #   [version][chunk_len][command][offset(4 LE)][nonce(4 LE)]
        nonce = random.getrandbits(32)
        req = bytes([TELEM_LOG_REQ_VERSION, chunk_size & 0xFF, command & 0xFF]) \
            + struct.pack("<I", offset) \
            + struct.pack("<I", nonce)

        # Full binary-request frame: command byte || dst pubkey || request
        # type || request_data. Sent through commands.send() directly so the
        # request_type byte is just a literal int.
        dst_pubkey = bytes.fromhex(self.repeater_pubkey_hex)
        wire = (
            bytes([COMPANION_CMD_BINARY_REQ])
            + dst_pubkey
            + bytes([REQ_TYPE_GET_TELEMETRY_LOG])
            + req
        )

        # Subscribe to BINARY_RESPONSE before sending so the listener is in
        # place by the time the response arrives.
        pending: list = []
        arrived = asyncio.Event()

        def collect(event):
            pending.append(event)
            arrived.set()

        subscription = self.mc.dispatcher.subscribe(EventType.BINARY_RESPONSE, collect)
        try:
            sent = await self.mc.commands.send(
                wire,
                [EventType.MSG_SENT, EventType.ERROR],
                timeout=actual_timeout,
            )
            if sent is None or sent.type == EventType.ERROR:
                raise ProtocolError("companion rejected binary request")
            tag_hex = sent.payload["expected_ack"].hex()

            loop = asyncio.get_running_loop()
            deadline = loop.time() + actual_timeout
            event = None
            while event is None:
                # Drain whatever the subscription has collected, looking for our
                # tag. Anything else is either a stale response from a prior
                # timed-out request or noise -> discard.
                while pending:
                    candidate = pending.pop(0)
                    if candidate.attributes.get("tag") == tag_hex:
                        event = candidate
                        break
                if event is not None:
                    break
                arrived.clear()
                remaining = deadline - loop.time()
                if remaining <= 0:
                    raise TimeoutError(f"no BINARY_RESPONSE for chunk @ {offset}")
                try:
                    await asyncio.wait_for(arrived.wait(), timeout=remaining)
                except asyncio.TimeoutError:
                    raise TimeoutError(f"no BINARY_RESPONSE for chunk @ {offset}")
        finally:
            subscription.unsubscribe()

        body = bytes.fromhex(event.payload["data"])
        # Body layout (after the lib stripped the 4-byte tag):
        #   [status(1)][version(1)][chunk_len(1)][total_size(4)][offset(4)]
        #   [remaining(4)][chunk_data(N)]
        if len(body) < 15:
            raise ProtocolError(f"BINARY_RESPONSE too short: {len(body)} bytes")
        status     = body[0]
        version    = body[1]
        chunk_len  = body[2]
        total_size = struct.unpack("<I", body[3:7])[0]
        ret_offset = struct.unpack("<I", body[7:11])[0]
        remaining  = struct.unpack("<I", body[11:15])[0]
        if version != TELEM_LOG_REQ_VERSION:
            raise ProtocolError(f"unsupported telemetry log response version: {version}")
        chunk = body[15:15 + chunk_len]
        if len(chunk) != chunk_len:
            raise ProtocolError(
                f"chunk length mismatch: header says {chunk_len}, body has {len(chunk)}"
            )
        return LogChunk(
            status=status & 0x7f,
            version=version,
            chunk_len=chunk_len,
            active=((status & 0x80) != 0),
            total_size=total_size,
            offset=ret_offset,
            remaining=remaining,
            data=bytes(chunk),
        )


# ----------------------------------------------------------------------
# Fetch loop
# ----------------------------------------------------------------------

async def _request_chunk_with_retries(
    session: FetchSession,
    offset: int,
    chunk_size: int,
) -> LogChunk:
    for attempt in range(1, TELEM_LOG_CHUNK_ATTEMPTS + 1):
        try:
            return await session.request_chunk(offset, chunk_size)
        except TimeoutError as exc:
            if attempt >= TELEM_LOG_CHUNK_ATTEMPTS:
                raise
            print(
                f"chunk @{offset} attempt {attempt}/{TELEM_LOG_CHUNK_ATTEMPTS} "
                f"timed out: {exc}; retrying in {TELEM_LOG_CHUNK_RETRY_DELAY_S}s",
                file=sys.stderr,
            )
            await asyncio.sleep(TELEM_LOG_CHUNK_RETRY_DELAY_S)

    raise TimeoutError(f"no BINARY_RESPONSE for chunk @ {offset}")


# ----------------------------------------------------------------------
# Per-node resume state
# ----------------------------------------------------------------------
#
# State lives next to the binary logs as <pubkey8>.state.json. There is one
# .telemetry file per device log session: the filename encodes the first
# anchor's timestamp, so a fresh log on the device (which produces a new
# first-anchor timestamp) lands in a new file. Resume appends bytes into
# the current session's file.
#
# The importer's state lives in the same file but we don't touch it.

STATE_SUFFIX = ".state.json"


def _state_path(output_dir: str, pubkey_hex: str) -> str:
    return os.path.join(output_dir, f"{short_pubkey(pubkey_hex)}{STATE_SUFFIX}")


def _load_state(path: str) -> dict:
    try:
        with open(path, "r") as f:
            return json.load(f)
    except FileNotFoundError:
        return {}
    except (json.JSONDecodeError, OSError) as exc:
        print(f"warning: ignoring corrupt state file {path}: {exc}", file=sys.stderr)
        return {}


def _save_state(path: str, state: dict) -> None:
    os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
    tmp = path + ".tmp"
    with open(tmp, "w") as f:
        json.dump(state, f, indent=2, sort_keys=True)
    os.replace(tmp, path)


def _atomic_write(path: str, data: bytes) -> None:
    """Write `data` to `path` atomically via temp + rename."""
    os.makedirs(os.path.dirname(path) or ".", exist_ok=True)
    tmp = path + ".tmp"
    with open(tmp, "wb") as f:
        f.write(data)
    os.replace(tmp, path)


def _session_filename(pubkey_hex: str, log_start_ts: int | None,
                      fetched_at: datetime) -> str:
    """Filename for a fresh log session.

    Uses the first anchor's timestamp when the device's RTC was set; falls
    back to wall-clock so the file always has *some* label. Resume reuses
    the filename from state, so the fallback only happens once per log
    session and is purely cosmetic — the actual data carries its own
    (invalid) anchor timestamps that the importer handles separately.
    """
    if log_start_ts is None:
        suffix = fetched_at.strftime("%Y%m%dT%H%M%SZ") + "-nortc"
    else:
        suffix = datetime.fromtimestamp(log_start_ts, tz=timezone.utc).strftime(
            "%Y%m%dT%H%M%SZ"
        )
    return f"{short_pubkey(pubkey_hex)}-{suffix}.telemetry"


async def _fetch_log(args: argparse.Namespace) -> int:
    requested_chunk_size = max(1, min(args.chunk_size, TELEM_LOG_MAX_CHUNK_LEN))
    session = FetchSession(args)

    fetched_at = datetime.now(timezone.utc)
    buffer = bytearray()
    total_size = 0
    complete = False
    logging_active = False
    header_hex = ""
    header = None
    log_start_ts: int | None = None
    out_path = ""
    used_resume = False
    pubkey_hex = ""

    try:
        await session.connect()
        pubkey_hex = session.repeater_pubkey_hex

        chunk_size = requested_chunk_size

        # The export header + first anchor must be in memory before we can
        # decide on a filename or check resume state. With many channels the
        # header alone exceeds a single chunk, so loop until we have enough.
        # Byte 5 is channel_count, which lets us size the read after the first
        # chunk lands.
        accumulated = bytearray()
        chunk_active = False
        first_total_size = 0

        first = await _request_chunk_with_retries(session, 0, chunk_size)
        if first.status != RESP_TELEM_LOG_OK:
            status_name = TELEM_LOG_STATUS_NAMES.get(first.status, f"unknown({first.status})")
            raise ProtocolError(f"telemetry log request failed: {status_name}")
        accumulated.extend(first.data)
        first_total_size = first.total_size
        chunk_active = first.active

        if first_total_size == 0:
            print("repeater has no telemetry log", file=sys.stderr)
            return 0
        if len(accumulated) < 6:
            raise ProtocolError(
                f"first chunk too small to read channel_count "
                f"({len(accumulated)} bytes)"
            )
        needed = header_size(accumulated[5]) + 4  # header + first anchor ts
        while len(accumulated) < needed and len(accumulated) < first_total_size:
            extra = await _request_chunk_with_retries(
                session, len(accumulated), chunk_size
            )
            if extra.status != RESP_TELEM_LOG_OK:
                status_name = TELEM_LOG_STATUS_NAMES.get(
                    extra.status, f"unknown({extra.status})"
                )
                raise ProtocolError(f"telemetry log request failed: {status_name}")
            if extra.offset != len(accumulated):
                raise ProtocolError(
                    f"unexpected chunk offset while reading header: "
                    f"got {extra.offset}, expected {len(accumulated)}"
                )
            if extra.chunk_len == 0:
                raise ProtocolError("empty chunk while reading log header")
            accumulated.extend(extra.data)
            chunk_active = extra.active

        total_size = first_total_size
        logging_active = chunk_active
        print(
            f"repeater {short_pubkey(pubkey_hex)} reports {total_size} bytes"
            f"{' (logging active)' if logging_active else ''}",
            file=sys.stderr,
        )

        # Header + first anchor: we need both to (a) detect a device-side log
        # reset and (b) derive the session-stable filename.
        first_chunk_data = bytes(accumulated)
        first_chunk_len = len(first_chunk_data)
        probe = io.BytesIO(first_chunk_data)
        header, _channels = parse_log_header(probe)
        header_bytes_len = probe.tell()
        header_hex = first_chunk_data[:header_bytes_len].hex()
        if first_chunk_len < header_bytes_len + 4:
            # Edge case: device has the header but hasn't logged any sample
            # yet, so there's nothing to fetch beyond the header itself.
            print(
                f"repeater {short_pubkey(pubkey_hex)} log has no samples yet",
                file=sys.stderr,
            )
            return 0
        log_start_ts = first_anchor_ts(first_chunk_data, header_bytes_len)

        # Compare against stored state to decide: append into existing file, or
        # start a new session file because the device's log was reset.
        state_path = _state_path(args.output_dir, pubkey_hex)
        node_state = _load_state(state_path)
        last_pull_offset = int(node_state.get("last_pull_offset", 0))
        last_total_size = int(node_state.get("last_total_size", 0))
        stored_header_hex = node_state.get("header_hex", "")
        stored_start_ts = node_state.get("log_start_ts")
        stored_filename = node_state.get("log_filename", "")

        same_session = (
            stored_header_hex == header_hex
            and stored_start_ts == log_start_ts
            and stored_filename
            and last_pull_offset > 0
            and total_size >= last_total_size
        )

        prior_bytes = b""
        prior_path = (
            os.path.join(args.output_dir, stored_filename) if stored_filename else None
        )
        resume = False
        if same_session and prior_path and os.path.exists(prior_path):
            try:
                with open(prior_path, "rb") as f:
                    prior_bytes = f.read()
            except OSError as exc:
                print(
                    f"warning: failed to read {prior_path}: {exc}; "
                    "starting a new session file",
                    file=sys.stderr,
                )
            else:
                if len(prior_bytes) < last_pull_offset:
                    print(
                        f"prior file {prior_path} shorter than stored offset "
                        f"({len(prior_bytes)} < {last_pull_offset}); "
                        "starting a new session file",
                        file=sys.stderr,
                    )
                    prior_bytes = b""
                else:
                    resume = True

        if resume:
            # Append into the same file: reuse on-disk bytes up to the stored
            # offset and only pull the tail the device added since.
            buffer.extend(prior_bytes[:last_pull_offset])
            used_resume = True
            out_path = prior_path  # keep the same filename
            print(
                f"resuming into {os.path.basename(out_path)} from offset "
                f"{last_pull_offset} of {total_size}",
                file=sys.stderr,
            )
            if first_chunk_len > last_pull_offset:
                buffer.extend(first_chunk_data[last_pull_offset:first_chunk_len])
                fetch_offset = first_chunk_len
            else:
                fetch_offset = last_pull_offset
        else:
            # Fresh session: derive a new filename from the first anchor ts so
            # the file is timestamped by when the device started logging.
            out_path = os.path.join(
                args.output_dir, _session_filename(pubkey_hex, log_start_ts, fetched_at)
            )
            buffer.extend(first_chunk_data)
            fetch_offset = first_chunk_len
            if stored_filename and stored_filename != os.path.basename(out_path):
                print(
                    f"device log reset detected (was {stored_filename}); "
                    f"starting fresh file {os.path.basename(out_path)}",
                    file=sys.stderr,
                )

        while fetch_offset < total_size:
            chunk = await _request_chunk_with_retries(session, fetch_offset, chunk_size)
            if chunk.status != RESP_TELEM_LOG_OK:
                status_name = TELEM_LOG_STATUS_NAMES.get(chunk.status, f"unknown({chunk.status})")
                raise ProtocolError(f"telemetry log request failed: {status_name}")
            if chunk.offset != fetch_offset:
                raise ProtocolError(f"unexpected chunk offset: got {chunk.offset}, expected {fetch_offset}")
            if chunk.data:
                buffer.extend(chunk.data)
            fetch_offset += chunk.chunk_len
            print(
                f"fetched {fetch_offset}/{total_size} bytes",
                file=sys.stderr,
            )
            if chunk.remaining == 0:
                break
            if chunk.chunk_len == 0:
                raise ProtocolError("repeater reported remaining bytes but returned an empty chunk")

        complete = True

    finally:
        await session.close()

        if buffer and out_path:
            _atomic_write(out_path, bytes(buffer))
            label = "wrote" if complete else "partial pull, wrote"
            note = " (resumed)" if used_resume else ""
            print(
                f"{label} {len(buffer)} bytes to {out_path}"
                f"{note}{' (logging active)' if logging_active else ''}",
                file=sys.stderr,
            )

        # Persist state matching the bytes just written to disk so partial
        # pulls advance the resume offset instead of redoing the same range.
        if pubkey_hex and len(buffer) > 0 and header is not None:
            prior_state = _load_state(_state_path(args.output_dir, pubkey_hex))
            new_state = dict(prior_state)
            new_state.update({
                "pubkey": pubkey_hex,
                "log_filename": os.path.basename(out_path),
                "log_start_ts": log_start_ts,
                "header_hex": header_hex,
                "last_pull_offset": len(buffer),
                "last_total_size": total_size,
                "interval_s": header.interval_s,
                "timestamp_stride": header.timestamp_stride,
                "channel_count": header.channel_count,
                "updated_at": fetched_at.strftime("%Y-%m-%dT%H:%M:%SZ"),
            })
            # Only fetcher-owned fields are written here; any other keys in
            # prior_state are preserved unchanged.
            _save_state(_state_path(args.output_dir, pubkey_hex), new_state)

        if complete and args.restart_after_fetch and pubkey_hex:
            if not logging_active:
                raise ProtocolError("telemetry log restart failed: not_active")

            restart_session = FetchSession(args)
            try:
                await restart_session.connect()
                restart = await restart_session.restart_log()
                if restart.status != RESP_TELEM_LOG_OK:
                    status_name = TELEM_LOG_STATUS_NAMES.get(
                        restart.status, f"unknown({restart.status})"
                    )
                    raise ProtocolError(f"telemetry log restart failed: {status_name}")
                print(
                    f"restarted telemetry log on {short_pubkey(restart_session.repeater_pubkey_hex)}",
                    file=sys.stderr,
                )
            finally:
                await restart_session.close()

    return 0 if complete else 1


# ----------------------------------------------------------------------
# CLI
# ----------------------------------------------------------------------

def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Pull a telemetry log from a MeshCore repeater via companion protocol and "
                    "save the raw bytes to a .telemetry file.",
    )

    # BLE transport / discovery
    parser.add_argument("--address", help="Companion BLE MAC address / identifier to connect to")
    parser.add_argument("--ble-name", help="Exact BLE device name, e.g. MeshCore-ABCD1234")
    parser.add_argument(
        "--ble-name-prefix",
        default="MeshCore-",
        help="Name prefix used when scanning. Default: MeshCore-",
    )
    parser.add_argument("--scan", action="store_true",
                        help="List nearby companion BLE devices and exit")
    parser.add_argument("--scan-timeout", type=float, default=10.0,
                        help="BLE scan timeout in seconds. Default: 10")
    parser.add_argument("--timeout", type=float, default=10.0,
                        help="Per-step timeout in seconds. Default: 10")

    # Repeater (target contact) — either name or pubkey is required
    parser.add_argument("--repeater-pubkey", type=_parse_pubkey,
                        help="Full 32-byte target repeater pubkey as hex. "
                             "Wins over --repeater-name if both given.")
    parser.add_argument("--repeater-name",
                        help="Repeater contact name (adv_name) as the companion knows it")
    parser.add_argument("--password",
                        help="Repeater admin password (required for log access)")
    parser.add_argument(
        "--chunk-size", type=int, default=TELEM_LOG_MAX_CHUNK_LEN,
        help=f"Bytes to request per chunk (1..{TELEM_LOG_MAX_CHUNK_LEN}). "
             f"Default: {TELEM_LOG_MAX_CHUNK_LEN}",
    )

    # BLE reliability
    parser.add_argument(
        "--reconnect-attempts", type=int, default=3,
        help="BLE auto-reconnect attempts (handled by the meshcore lib). Default: 3",
    )

    # Output
    parser.add_argument(
        "--output-dir", default=".",
        help="Directory for the .telemetry output file. Created if missing. Default: .",
    )
    parser.add_argument(
        "--restart-after-fetch",
        action="store_true",
        help="After a complete pull, ask the repeater to discard the fetched log "
             "and restart telemetry logging with the current active parameters.",
    )

    return parser


async def _async_main(args: argparse.Namespace) -> int:
    if args.scan:
        return await _scan_for_devices(args.scan_timeout, args.ble_name_prefix)

    if not args.repeater_pubkey and not args.repeater_name:
        print("error: pass --repeater-pubkey or --repeater-name "
              "(use --scan to list nearby companions)", file=sys.stderr)
        return 2

    return await _fetch_log(args)


def main() -> int:
    parser = _build_parser()
    args = parser.parse_args()
    try:
        return asyncio.run(_async_main(args))
    except KeyboardInterrupt:
        return 130
    except Exception as exc:
        message = str(exc) or exc.__class__.__name__
        print(f"error: {message}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
