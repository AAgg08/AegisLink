"""GDL-90 CRC-16-CCITT, byte stuffing, MAVLink CRC-16/MCRF4XX, and FNV-1a-32."""

from __future__ import annotations

from .constants import GDL90_ESCAPE, GDL90_ESCAPE_XOR, GDL90_FLAG


def _build_gdl90_crc_table() -> tuple[int, ...]:
    table: list[int] = []
    for i in range(256):
        crc = (i << 8) & 0xFFFF
        for _ in range(8):
            if crc & 0x8000:
                crc = ((crc << 1) ^ 0x1021) & 0xFFFF
            else:
                crc = (crc << 1) & 0xFFFF
        table.append(crc)
    return tuple(table)


GDL90_CRC_TABLE: tuple[int, ...] = _build_gdl90_crc_table()


def gdl90_crc16(data: bytes | bytearray | memoryview) -> int:
    """Compute FAA GDL-90 ICD CRC-16-CCITT (0x1021 poly, init 0x0000)."""
    crc = 0
    table = GDL90_CRC_TABLE
    for byte in data:
        crc = (table[(crc >> 8) & 0xFF] ^ ((crc << 8) & 0xFFFF) ^ byte) & 0xFFFF
    return crc


def gdl90_stuff(payload_with_crc: bytes | bytearray) -> bytes:
    """Escape 0x7E/0x7D bytes and wrap with GDL-90 flag bytes."""
    out = bytearray([GDL90_FLAG])
    for byte in payload_with_crc:
        if byte == GDL90_FLAG or byte == GDL90_ESCAPE:
            out.append(GDL90_ESCAPE)
            out.append(byte ^ GDL90_ESCAPE_XOR)
        else:
            out.append(byte)
    out.append(GDL90_FLAG)
    return bytes(out)


def gdl90_unstuff(raw: bytes | bytearray) -> tuple[bytes | None, str | None, list[int]]:
    """Strip 0x7E framing flags and reverse 0x7D byte-stuffing."""
    if len(raw) < 4:
        return None, "GDL-90 frame shorter than 4 bytes", [0] if raw else []
    if raw[0] != GDL90_FLAG or raw[-1] != GDL90_FLAG:
        bad = []
        if raw[0] != GDL90_FLAG:
            bad.append(0)
        if raw[-1] != GDL90_FLAG:
            bad.append(len(raw) - 1)
        return None, "Missing 0x7E start/end framing flags", bad

    inner = raw[1:-1]
    out = bytearray()
    i = 0
    while i < len(inner):
        b = inner[i]
        if b == GDL90_FLAG:
            return None, "Unexpected 0x7E flag byte inside frame body", [i + 1]
        if b == GDL90_ESCAPE:
            if i + 1 >= len(inner):
                return None, "Dangling 0x7D escape byte at end of frame", [i + 1]
            escaped = inner[i + 1]
            if escaped not in (0x5E, 0x5D):
                return None, f"Invalid escape sequence 0x7D 0x{escaped:02X}", [i + 1, i + 2]
            out.append(escaped ^ GDL90_ESCAPE_XOR)
            i += 2
        else:
            out.append(b)
            i += 1
    if len(out) < 3:
        return None, "Unstuffed GDL-90 payload shorter than msg_id + 2-byte CRC", []
    return bytes(out), None, []


def mavlink_crc_accumulate(byte: int, crc: int) -> int:
    """Accumulate one byte into MAVLink CRC-16/MCRF4XX (X.25)."""
    tmp = (byte ^ (crc & 0xFF)) & 0xFF
    tmp = (tmp ^ ((tmp << 4) & 0xFF)) & 0xFF
    return ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF


def mavlink_crc16(data: bytes | bytearray | memoryview, crc_extra: int) -> int:
    """Compute MAVLink CRC-16/MCRF4XX over header (post-magic) + payload + CRC_EXTRA."""
    crc = 0xFFFF
    for byte in data:
        crc = mavlink_crc_accumulate(byte, crc)
    crc = mavlink_crc_accumulate(crc_extra & 0xFF, crc)
    return crc


def fnv1a_32(data: bytes | bytearray | memoryview) -> int:
    """Deterministic 32-bit FNV-1a hash shared across Python and TypeScript."""
    h = 0x811C9DC5
    for byte in data:
        h ^= byte
        h = (h * 0x01000193) & 0xFFFFFFFF
    return h


def to_hex(data: bytes | bytearray) -> str:
    """Format raw bytes as uppercase space-delimited hex string."""
    return " ".join(f"{b:02X}" for b in data)
