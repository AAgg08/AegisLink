"""Reader/writer helpers for AegisLink AGLF binary capture fixtures."""

from __future__ import annotations

import struct
from dataclasses import dataclass
from pathlib import Path

from .engine.constants import (
    FIXTURE_MAGIC,
    FIXTURE_PROTO_GDL90,
    FIXTURE_PROTO_MAVLINK,
    FIXTURE_VERSION,
)


@dataclass(frozen=True)
class CaptureRecord:
    timestamp_ms: int
    raw: bytes


@dataclass(frozen=True)
class CaptureFile:
    protocol: str
    flags: int
    records: list[CaptureRecord]


def write_capture(path: Path, protocol: str, records: list[CaptureRecord], flags: int = 1) -> None:
    """Write a sequence of raw frames in AGLF v1 binary envelope format."""
    proto_id = FIXTURE_PROTO_GDL90 if protocol == "gdl90" else FIXTURE_PROTO_MAVLINK
    header = struct.pack("<4sBBH", FIXTURE_MAGIC, FIXTURE_VERSION, proto_id, flags)
    chunks = [header]
    for rec in records:
        chunks.append(struct.pack("<IH", rec.timestamp_ms, len(rec.raw)))
        chunks.append(rec.raw)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(b"".join(chunks))


def read_capture(path: Path) -> CaptureFile:
    """Parse an AGLF v1 binary capture file into timestamped raw frames."""
    data = path.read_bytes()
    if len(data) < 8:
        raise ValueError(f"Capture file too short: {len(data)} bytes")
    magic, version, proto_id, flags = struct.unpack_from("<4sBBH", data, 0)
    if magic != FIXTURE_MAGIC or version != FIXTURE_VERSION:
        raise ValueError(f"Invalid AGLF header: magic={magic!r}, version={version}")
    if proto_id == FIXTURE_PROTO_GDL90:
        protocol = "gdl90"
    elif proto_id == FIXTURE_PROTO_MAVLINK:
        protocol = "mavlink"
    else:
        raise ValueError(f"Unknown protocol id {proto_id}")

    records: list[CaptureRecord] = []
    offset = 8
    while offset < len(data):
        if offset + 6 > len(data):
            raise ValueError(f"Truncated record header at byte {offset}")
        ts_ms, frame_len = struct.unpack_from("<IH", data, offset)
        offset += 6
        if offset + frame_len > len(data):
            raise ValueError(f"Truncated record body at byte {offset}")
        records.append(CaptureRecord(timestamp_ms=ts_ms, raw=data[offset : offset + frame_len]))
        offset += frame_len
    return CaptureFile(protocol=protocol, flags=flags, records=records)
