#!/usr/bin/env python3
"""Ingest raw .telemetry files into InfluxDB v2.

Reads one or more .telemetry files produced by telem_fetch.py, decodes them
with the elemetry parsing library, and writes per-tick / per-channel
points to InfluxDB. Re-running on the same file is safe: each point has a
deterministic timestamp (anchor_ts + sample_index * interval) and InfluxDB
treats a write with identical (measurement, tag-set, time) as an upsert.

InfluxDB schema
---------------

Bucket (default: ``meshcore``) is auto-created if missing.

Measurement ``telemetry`` — one point per (tick, channel):
  tags:
    node          full repeater pubkey hex (low cardinality: one per repeater)
    channel       LPP channel number as a string
    channel_name  human label from the log header (omitted if empty)
  fields (only set when present on the sample):
    voltage_v, noise_dbm, temperature_c, pressure_hpa, humidity_pct,
    current_a, luminosity_lux, rain
  time:
    UNIX epoch seconds derived from the anchor + interval_s * sample_index
"""

from __future__ import annotations

import argparse
import io
import json
import os
import re
import sys
from datetime import datetime, timezone
from typing import TYPE_CHECKING, Any

from telemetry import (
    ProtocolError,
    TelemetryChannel,
    TelemetryLog,
    TelemetrySample,
    aligned_byte_count,
    iter_samples,
    short_pubkey,
)


if TYPE_CHECKING:
    from influxdb_client import InfluxDBClient, Point, WritePrecision  # noqa: F401
    from influxdb_client.client.write_api import SYNCHRONOUS  # noqa: F401
else:
    try:
        from influxdb_client import InfluxDBClient, Point, WritePrecision
        from influxdb_client.client.write_api import SYNCHRONOUS
    except ImportError:
        InfluxDBClient = None
        Point = None
        WritePrecision = None
        SYNCHRONOUS = None


MEASUREMENT_SAMPLES = "telemetry"

# Filename pattern produced by telem_fetch.py: "<pubkey8>-<timestamp>.telemetry".
# Used to locate the per-node state file.
_FILENAME_RE = re.compile(r"^([0-9a-fA-F]{8})-")


def _require_influxdb() -> None:
    if InfluxDBClient is None:
        raise SystemExit(
            "Missing dependency: influxdb-client\n"
            "Install it with: python -m pip install influxdb-client"
        )


class InfluxStore:
    """Thin write-only wrapper around the v2 client."""

    def __init__(self, url: str, token: str, org: str, bucket: str) -> None:
        _require_influxdb()
        self.url = url
        self.token = token
        self.org = org
        self.bucket = bucket
        self.client = InfluxDBClient(url=url, token=token, org=org)
        self.write_api = self.client.write_api(write_options=SYNCHRONOUS)

    def close(self) -> None:
        try:
            self.write_api.close()
        finally:
            self.client.close()

    def ensure_bucket(self, retention_seconds: int = 0) -> None:
        """Create the bucket if missing. retention_seconds=0 means infinite."""
        buckets_api = self.client.buckets_api()
        existing = buckets_api.find_bucket_by_name(self.bucket)
        if existing is not None:
            return
        orgs_api = self.client.organizations_api()
        org_obj = next((o for o in orgs_api.find_organizations() if o.name == self.org), None)
        if org_obj is None:
            raise SystemExit(
                f"InfluxDB org not found: {self.org!r} "
                "(verify --influx-org and that the token has permission to list orgs)"
            )
        retention_rules = []
        if retention_seconds > 0:
            retention_rules = [{"type": "expire", "everySeconds": retention_seconds}]
        buckets_api.create_bucket(
            bucket_name=self.bucket,
            org_id=org_obj.id,
            retention_rules=retention_rules,
        )
        print(
            f"created InfluxDB bucket {self.bucket!r} "
            f"(retention: {'infinite' if retention_seconds == 0 else f'{retention_seconds}s'})",
            file=sys.stderr,
        )

    def write_samples(
        self,
        node: str,
        channels: list[TelemetryChannel],
        ticks: list[list[TelemetrySample]],
    ) -> int:
        """Write tick→channel measurements as ``telemetry`` points.

        Returns the number of points written.
        """
        name_by_lpp = {c.lpp_channel: c.name for c in channels}
        points: list[Any] = []
        for tick in ticks:
            for s in tick:
                values = {
                    "voltage_v":      s.voltage_v,
                    "noise_dbm":      s.noise_dbm,
                    "temperature_c":  s.temperature_c,
                    "pressure_hpa":   s.pressure_hpa,
                    "humidity_pct":   s.humidity_pct,
                    "current_a":      s.current_a,
                    "luminosity_lux": s.luminosity_lux,
                    "rain":           s.rain,
                }
                # Skip samples with no measurements (Influx rejects fieldless points).
                if all(v is None for v in values.values()):
                    continue
                p = (
                    Point(MEASUREMENT_SAMPLES)
                    .tag("node", node)
                    .tag("channel", str(s.lpp_channel))
                )
                name = name_by_lpp.get(s.lpp_channel, "")
                if name:
                    p = p.tag("channel_name", name)
                for k, v in values.items():
                    if v is not None:
                        p = p.field(k, float(v))
                p = p.time(s.timestamp, WritePrecision.S)
                points.append(p)
        if points:
            self.write_api.write(bucket=self.bucket, org=self.org, record=points)
        return len(points)


def _node_tag_from_path(path: str, explicit: str | None) -> str:
    """Resolve the full-pubkey node tag for InfluxDB.

    `--node` (explicit) wins. Otherwise the pubkey is read from the per-node
    state file written by telem_fetch.py.
    """
    if explicit:
        return explicit.strip().lower()
    state = _load_state(_state_path_for_file(path))
    pubkey = state.get("pubkey")
    if pubkey:
        return pubkey.strip().lower()
    raise SystemExit(
        f"can't determine full pubkey for {os.path.basename(path)!r}: "
        f"no 'pubkey' field in state file. Pass --node <full_hex_pubkey>."
    )


STATE_SUFFIX = ".state.json"


def _state_path_for_file(path: str) -> str:
    """State file lives next to the .telemetry file, keyed by 8-hex prefix."""
    base = os.path.basename(path)
    match = _FILENAME_RE.match(base)
    if not match:
        return ""
    return os.path.join(os.path.dirname(path), f"{match.group(1).lower()}{STATE_SUFFIX}")


def _load_state(path: str) -> dict:
    if not path:
        return {}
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


def _ingest_file(path: str, node: str, store: InfluxStore) -> int:
    """Parse one .telemetry file and write only the not-yet-imported part
    to InfluxDB. Returns the number of points written.

    State (next to the file) tracks the byte cursor and anchor info we left
    iter_samples at last time. If state matches the file (same log session,
    file at least as big as the stored offset), we seek to last_imported_offset
    and resume. Otherwise we import the whole file from the start.
    """
    try:
        log = TelemetryLog.from_file(path)
    except ProtocolError as exc:
        print(f"{path}: parse error: {exc}", file=sys.stderr)
        return 0

    state_path = _state_path_for_file(path)
    state = _load_state(state_path)
    file_size = len(log.data)

    # Importer-owned state. A mismatch against the file we're about to
    # ingest means our cursor is from a different file -> full re-import.
    stored_filename = state.get("last_imported_log_filename", "")
    stored_offset = int(state.get("last_imported_offset", 0))
    stored_sample = int(state.get("last_imported_sample", 0))
    stored_anchor_ts = int(state.get("last_imported_anchor_ts", 0))
    stored_anchor_index = int(state.get("last_imported_anchor_index", 0))

    # Resume only when the state still applies to this exact file. Mismatched
    # filename -> state belongs to a previous log session; full re-import.
    same_session = (
        stored_filename == os.path.basename(path)
        and stored_offset >= log.body_offset
        and stored_offset <= file_size
        and stored_sample > 0  # sentinel: 0 sample means no prior anchor known
    )

    if same_session and stored_offset == file_size:
        print(f"{path}: already up-to-date", file=sys.stderr)
        return 0

    if same_session:
        start_offset = stored_offset
        start_sample = stored_sample
        prior_anchor_ts = stored_anchor_ts
        prior_anchor_index = stored_anchor_index
        has_prior_anchor = True
    else:
        # Fresh import: start at body, sample 0, no prior anchor (iter_samples
        # reads sample 0's anchor inline because index % stride == 0).
        start_offset = log.body_offset
        start_sample = 0
        prior_anchor_ts = 0
        prior_anchor_index = 0
        has_prior_anchor = False

    # Trim to a sample-aligned tail so iter_samples never sees a half record.
    body = log.data[start_offset:]
    aligned = aligned_byte_count(
        len(body), start_sample, log.header.timestamp_stride, log.record_size,
    )
    if aligned == 0:
        print(f"{path}: no whole samples past offset {start_offset}", file=sys.stderr)
        return 0

    ticks = list(iter_samples(
        io.BytesIO(body[:aligned]),
        log.header,
        log.channels,
        start_sample_index=start_sample,
        prior_anchor_ts=prior_anchor_ts,
        prior_anchor_index=prior_anchor_index,
        has_prior_anchor=has_prior_anchor,
    ))
    if not ticks:
        print(f"{path}: no decodable samples", file=sys.stderr)
        return 0

    written = store.write_samples(node, log.channels, ticks)

    # Track the last anchor we observed so the next run can resume mid-block.
    last_anchor_ts = prior_anchor_ts
    last_anchor_index = prior_anchor_index
    last_sample_index = ticks[-1][0].sample_index
    for tick in ticks:
        if tick and tick[0].is_anchor:
            last_anchor_ts = tick[0].timestamp
            last_anchor_index = tick[0].sample_index

    new_state = dict(state)
    new_state.update({
        "last_imported_log_filename": os.path.basename(path),
        "last_imported_offset": start_offset + aligned,
        "last_imported_sample": last_sample_index + 1,
        "last_imported_anchor_ts": last_anchor_ts,
        "last_imported_anchor_index": last_anchor_index,
        "import_updated_at": datetime.now(timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
    })
    if state_path:
        _save_state(state_path, new_state)

    label = "imported" if not same_session else "appended"
    print(
        f"{path}: {label} {len(ticks)} tick(s) x {len(log.channels)} channel(s) -> "
        f"{written} point(s) (node={short_pubkey(node)})",
        file=sys.stderr,
    )

    # Session transition: stored_filename was our cursor before this import,
    # and it points at a different file than the one we just ingested. The
    # old file is now orphan. Delete it only when its size matches the cursor
    # we left behind: if it's larger, some bytes were never imported and the
    # file is kept for the user to inspect.
    if stored_filename and stored_filename != os.path.basename(path):
        _remove_imported_old_session(path, stored_filename, stored_offset)

    return written


def _remove_imported_old_session(
    current_path: str, old_filename: str, expected_size: int
) -> None:
    old_path = os.path.join(os.path.dirname(current_path), old_filename)
    if not os.path.exists(old_path):
        return
    try:
        old_size = os.path.getsize(old_path)
    except OSError as exc:
        print(f"warning: couldn't stat {old_path}: {exc}", file=sys.stderr)
        return
    if old_size != expected_size:
        print(
            f"keeping {old_path}: {old_size} bytes on disk, "
            f"{expected_size} bytes were imported",
            file=sys.stderr,
        )
        return
    try:
        os.remove(old_path)
        print(f"removed old session file {old_path}", file=sys.stderr)
    except OSError as exc:
        print(f"warning: couldn't remove {old_path}: {exc}", file=sys.stderr)


# ----------------------------------------------------------------------
# CLI
# ----------------------------------------------------------------------

def _build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Ingest raw .telemetry files into InfluxDB v2.",
    )
    parser.add_argument(
        "files", nargs="+",
        help="Path(s) to .telemetry file(s)",
    )
    parser.add_argument(
        "--node",
        help="InfluxDB 'node' tag value (full hex pubkey). When omitted, the "
             "tag is read from the per-node state file alongside the .telemetry "
             "file; pass this to override or for files without a state file.",
    )

    # InfluxDB connection
    parser.add_argument(
        "--influx-url",
        default=os.environ.get("INFLUX_URL", "http://localhost:8086"),
        help="InfluxDB v2 base URL. Default: $INFLUX_URL or http://localhost:8086",
    )
    parser.add_argument(
        "--influx-token",
        default=os.environ.get("INFLUX_TOKEN"),
        help="InfluxDB API token (or set $INFLUX_TOKEN)",
    )
    parser.add_argument(
        "--influx-org",
        default=os.environ.get("INFLUX_ORG"),
        help="InfluxDB organization name (or set $INFLUX_ORG)",
    )
    parser.add_argument(
        "--influx-bucket",
        default=os.environ.get("INFLUX_BUCKET", "meshcore"),
        help="InfluxDB bucket. Created on first use. Default: $INFLUX_BUCKET or 'meshcore'",
    )
    parser.add_argument(
        "--influx-retention-seconds", type=int, default=0,
        help="Retention to apply when creating the bucket. 0 = infinite (default).",
    )
    return parser


def main() -> int:
    parser = _build_parser()
    args = parser.parse_args()

    if not args.influx_token or not args.influx_org:
        missing = []
        if not args.influx_token:
            missing.append("--influx-token (or $INFLUX_TOKEN)")
        if not args.influx_org:
            missing.append("--influx-org (or $INFLUX_ORG)")
        print(f"error: missing {', '.join(missing)}", file=sys.stderr)
        return 2

    store = InfluxStore(
        url=args.influx_url,
        token=args.influx_token,
        org=args.influx_org,
        bucket=args.influx_bucket,
    )
    try:
        store.ensure_bucket(retention_seconds=args.influx_retention_seconds)
        total_points = 0
        for path in args.files:
            if not os.path.isfile(path):
                print(f"skipping {path}: not a regular file", file=sys.stderr)
                continue
            node = _node_tag_from_path(path, args.node)
            total_points += _ingest_file(path, node, store)
        print(f"wrote {total_points} point(s) total", file=sys.stderr)
    finally:
        store.close()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
