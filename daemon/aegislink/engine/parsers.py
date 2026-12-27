"""GDL-90 and MAVLink v1/v2 binary wire decoders and encoders.

Zero external dependencies; uses identical integer packing and scaling to
web/src/engine/parsers.ts for exact cross-language parity.
"""

from __future__ import annotations

import struct
from dataclasses import dataclass
from typing import Any

from .constants import (
    FPM_TO_MPS,
    FT_TO_M,
    GDL90_MSG_HEARTBEAT,
    GDL90_MSG_NAMES,
    GDL90_MSG_OWNSHIP,
    GDL90_MSG_OWNSHIP_GEO_ALT,
    GDL90_MSG_TRAFFIC,
    KT_TO_MPS,
    MAVLINK_CRC_EXTRA,
    MAVLINK_IFLAG_SIGNED,
    MAVLINK_MSG_ADSB_VEHICLE,
    MAVLINK_MSG_GLOBAL_POSITION_INT,
    MAVLINK_MSG_NAMES,
    MAVLINK_MSG_SCALED_PRESSURE,
    MAVLINK_PAYLOAD_LEN,
    MAVLINK_SIGNATURE_LEN,
    MAVLINK_V1_MAGIC,
    MAVLINK_V2_MAGIC,
)
from .crc import gdl90_crc16, gdl90_stuff, gdl90_unstuff, mavlink_crc16


@dataclass
class ParseResult:
    ok: bool
    protocol: str
    msg_id: int | None
    msg_name: str
    rule: str = ""
    reason: str = ""
    corrupted_byte_indices: list[int] | None = None
    unsigned_v2: bool = False
    payload_bytes: bytes = b""
    decoded: dict[str, Any] | None = None


def _decode_s24_be(b0: int, b1: int, b2: int) -> int:
    val = (b0 << 16) | (b1 << 8) | b2
    if val & 0x800000:
        val -= 0x1000000
    return val


def _encode_s24_be(val: int) -> tuple[int, int, int]:
    v = int(val) & 0xFFFFFF
    return ((v >> 16) & 0xFF, (v >> 8) & 0xFF, v & 0xFF)


def _decode_s12(val: int) -> int:
    if val & 0x800:
        return val - 0x1000
    return val


def _gdl90_latlon_from_deg(deg: float) -> int:
    return int(round(deg * (1 << 23) / 180.0))


def _gdl90_deg_from_raw(raw: int) -> float:
    return raw * (180.0 / (1 << 23))


def parse_gdl90_frame(raw: bytes | bytearray) -> ParseResult:
    """Decode and CRC-check one framed GDL-90 packet."""
    unstuffed, err, bad_idx = gdl90_unstuff(raw)
    if err is not None or unstuffed is None:
        return ParseResult(
            ok=False,
            protocol="gdl90",
            msg_id=None,
            msg_name="UNKNOWN",
            rule="BAD_FRAMING",
            reason=err or "Invalid GDL-90 framing",
            corrupted_byte_indices=bad_idx,
        )

    body = unstuffed[:-2]
    wire_crc = unstuffed[-2] | (unstuffed[-1] << 8)
    calc_crc = gdl90_crc16(body)
    msg_id = body[0]
    msg_name = GDL90_MSG_NAMES.get(msg_id, f"GDL90_0x{msg_id:02X}")

    if wire_crc != calc_crc:
        return ParseResult(
            ok=False,
            protocol="gdl90",
            msg_id=msg_id,
            msg_name=msg_name,
            rule="CRC16_MISMATCH",
            reason=f"GDL-90 CRC-16 mismatch: wire=0x{wire_crc:04X} calc=0x{calc_crc:04X}",
            corrupted_byte_indices=[len(raw) - 3, len(raw) - 2],
        )

    if msg_id == GDL90_MSG_HEARTBEAT:
        if len(body) != 7:
            return ParseResult(
                ok=False,
                protocol="gdl90",
                msg_id=msg_id,
                msg_name=msg_name,
                rule="MALFORMED_PAYLOAD",
                reason=f"Heartbeat expected 7 bytes, got {len(body)}",
            )
        status1 = body[1]
        status2 = body[2]
        ts_raw = ((status2 >> 7) << 16) | (body[4] << 8) | body[3]
        return ParseResult(
            ok=True,
            protocol="gdl90",
            msg_id=msg_id,
            msg_name=msg_name,
            payload_bytes=body,
            decoded={
                "gpsPosValid": bool(status1 & 0x80),
                "uatInitialized": bool(status1 & 0x01),
                "timeOfDayS": ts_raw,
            },
        )

    if msg_id in (GDL90_MSG_OWNSHIP, GDL90_MSG_TRAFFIC):
        if len(body) != 28:
            return ParseResult(
                ok=False,
                protocol="gdl90",
                msg_id=msg_id,
                msg_name=msg_name,
                rule="MALFORMED_PAYLOAD",
                reason=f"{msg_name} expected 28 bytes, got {len(body)}",
            )
        alert_status = (body[1] >> 4) & 0x0F
        addr_type = body[1] & 0x0F
        icao = (body[2] << 16) | (body[3] << 8) | body[4]
        lat = _gdl90_deg_from_raw(_decode_s24_be(body[5], body[6], body[7]))
        lon = _gdl90_deg_from_raw(_decode_s24_be(body[8], body[9], body[10]))
        alt_raw = (body[11] << 4) | (body[12] >> 4)
        pressure_alt_ft = None if alt_raw == 0xFFF else (alt_raw * 25 - 1000)
        misc = body[12] & 0x0F
        nic = (body[13] >> 4) & 0x0F
        nacp = body[13] & 0x0F
        h_vel_raw = (body[14] << 4) | (body[15] >> 4)
        h_vel_kt = None if h_vel_raw == 0xFFF else h_vel_raw
        v_vel_raw = ((body[15] & 0x0F) << 8) | body[16]
        v_vel_fpm = None if v_vel_raw == 0x800 else _decode_s12(v_vel_raw) * 64
        track_deg = body[17] * (360.0 / 256.0)
        emitter_cat = body[18]
        callsign = body[19:27].decode("ascii", errors="replace").strip()
        emergency = (body[27] >> 4) & 0x0F
        return ParseResult(
            ok=True,
            protocol="gdl90",
            msg_id=msg_id,
            msg_name=msg_name,
            payload_bytes=body,
            decoded={
                "alertStatus": alert_status,
                "addrType": addr_type,
                "icao": f"{icao:06X}",
                "icaoInt": icao,
                "lat": round(lat, 6),
                "lon": round(lon, 6),
                "pressureAltFt": pressure_alt_ft,
                "pressureAltM": round(pressure_alt_ft * FT_TO_M, 3)
                if pressure_alt_ft is not None
                else None,
                "misc": misc,
                "nic": nic,
                "nacp": nacp,
                "hVelKt": h_vel_kt,
                "hVelMps": round(h_vel_kt * KT_TO_MPS, 3) if h_vel_kt is not None else None,
                "vVelFpm": v_vel_fpm,
                "vVelMps": round(v_vel_fpm * FPM_TO_MPS, 3) if v_vel_fpm is not None else None,
                "trackDeg": round(track_deg, 2),
                "emitterCat": emitter_cat,
                "callsign": callsign,
                "emergency": emergency,
            },
        )

    if msg_id == GDL90_MSG_OWNSHIP_GEO_ALT:
        if len(body) != 5:
            return ParseResult(
                ok=False,
                protocol="gdl90",
                msg_id=msg_id,
                msg_name=msg_name,
                rule="MALFORMED_PAYLOAD",
                reason=f"OWNSHIP_GEO_ALT expected 5 bytes, got {len(body)}",
            )
        raw_alt = struct.unpack(">h", body[1:3])[0]
        geo_alt_ft = raw_alt * 5
        metrics = struct.unpack(">H", body[3:5])[0]
        vertical_warning = bool(metrics & 0x8000)
        vfom_m = metrics & 0x7FFF
        return ParseResult(
            ok=True,
            protocol="gdl90",
            msg_id=msg_id,
            msg_name=msg_name,
            payload_bytes=body,
            decoded={
                "geoAltFt": geo_alt_ft,
                "geoAltM": round(geo_alt_ft * FT_TO_M, 3),
                "verticalWarning": vertical_warning,
                "vfomM": vfom_m,
            },
        )

    return ParseResult(
        ok=True,
        protocol="gdl90",
        msg_id=msg_id,
        msg_name=msg_name,
        payload_bytes=body,
        decoded={"rawPayloadLen": len(body) - 1},
    )


def parse_mavlink_frame(raw: bytes | bytearray) -> ParseResult:
    """Decode and CRC-check one MAVLink v1 (0xFE) or v2 (0xFD) frame."""
    if not raw:
        return ParseResult(
            ok=False,
            protocol="mavlink",
            msg_id=None,
            msg_name="UNKNOWN",
            rule="BAD_FRAMING",
            reason="Empty MAVLink frame",
        )

    magic = raw[0]
    if magic == MAVLINK_V1_MAGIC:
        version = 1
        header_len = 6
        if len(raw) < header_len + 2:
            return ParseResult(
                ok=False,
                protocol="mavlink",
                msg_id=None,
                msg_name="UNKNOWN",
                rule="BAD_FRAMING",
                reason="Truncated MAVLink v1 header",
                corrupted_byte_indices=[0],
            )
        pay_len = raw[1]
        incompat_flags = 0
        seq = raw[2]
        sysid = raw[3]
        compid = raw[4]
        msgid = raw[5]
        expected_len = header_len + pay_len + 2
        unsigned_v2 = False
    elif magic == MAVLINK_V2_MAGIC:
        version = 2
        header_len = 10
        if len(raw) < header_len + 2:
            return ParseResult(
                ok=False,
                protocol="mavlink",
                msg_id=None,
                msg_name="UNKNOWN",
                rule="BAD_FRAMING",
                reason="Truncated MAVLink v2 header",
                corrupted_byte_indices=[0],
            )
        pay_len = raw[1]
        incompat_flags = raw[2]
        seq = raw[4]
        sysid = raw[5]
        compid = raw[6]
        msgid = raw[7] | (raw[8] << 8) | (raw[9] << 16)
        is_signed = bool(incompat_flags & MAVLINK_IFLAG_SIGNED)
        unsigned_v2 = not is_signed
        sig_len = MAVLINK_SIGNATURE_LEN if is_signed else 0
        expected_len = header_len + pay_len + 2 + sig_len
    else:
        return ParseResult(
            ok=False,
            protocol="mavlink",
            msg_id=None,
            msg_name="UNKNOWN",
            rule="BAD_FRAMING",
            reason=f"Invalid MAVLink magic byte 0x{magic:02X}",
            corrupted_byte_indices=[0],
        )

    msg_name = MAVLINK_MSG_NAMES.get(msgid, f"MAVLINK_{msgid}")

    if len(raw) != expected_len:
        if version == 2 and (incompat_flags & MAVLINK_IFLAG_SIGNED) and len(raw) == header_len + pay_len + 2:
            return ParseResult(
                ok=False,
                protocol="mavlink",
                msg_id=msgid,
                msg_name=msg_name,
                rule="TRUNCATED_SIGNATURE",
                reason="MAVLINK_IFLAG_SIGNED set but 13-byte signature missing",
                corrupted_byte_indices=[2],
            )
        return ParseResult(
            ok=False,
            protocol="mavlink",
            msg_id=msgid,
            msg_name=msg_name,
            rule="MALFORMED_PAYLOAD",
            reason=f"Expected {expected_len} bytes for MAVLink v{version} msg #{msgid}, got {len(raw)}",
        )

    crc_extra = MAVLINK_CRC_EXTRA.get(msgid)
    if crc_extra is None:
        return ParseResult(
            ok=False,
            protocol="mavlink",
            msg_id=msgid,
            msg_name=msg_name,
            rule="UNKNOWN_MESSAGE_ID",
            reason=f"No CRC_EXTRA registered for MAVLink message #{msgid}",
        )

    crc_offset = header_len + pay_len
    wire_crc = raw[crc_offset] | (raw[crc_offset + 1] << 8)
    calc_crc = mavlink_crc16(raw[1:crc_offset], crc_extra)
    if wire_crc != calc_crc:
        return ParseResult(
            ok=False,
            protocol="mavlink",
            msg_id=msgid,
            msg_name=msg_name,
            rule="CRC16_MISMATCH",
            reason=f"MAVLink CRC-16/MCRF4XX mismatch: wire=0x{wire_crc:04X} calc=0x{calc_crc:04X}",
            corrupted_byte_indices=[crc_offset, crc_offset + 1],
            unsigned_v2=unsigned_v2,
        )

    raw_payload = bytes(raw[header_len:crc_offset])
    full_len = MAVLINK_PAYLOAD_LEN[msgid]
    if version == 1 and len(raw_payload) != full_len:
        return ParseResult(
            ok=False,
            protocol="mavlink",
            msg_id=msgid,
            msg_name=msg_name,
            rule="MALFORMED_PAYLOAD",
            reason=f"MAVLink v1 msg #{msgid} expected {full_len} bytes, got {len(raw_payload)}",
        )
    if version == 2:
        if len(raw_payload) > full_len:
            return ParseResult(
                ok=False,
                protocol="mavlink",
                msg_id=msgid,
                msg_name=msg_name,
                rule="MALFORMED_PAYLOAD",
                reason=f"MAVLink v2 msg #{msgid} payload {len(raw_payload)} exceeds {full_len}",
            )
        # MAVLink v2 trims trailing zero bytes
        payload = raw_payload + b"\x00" * (full_len - len(raw_payload))
    else:
        payload = raw_payload

    common = {
        "mavVersion": version,
        "seq": seq,
        "sysId": sysid,
        "compId": compid,
        "signed": not unsigned_v2 if version == 2 else False,
    }

    if msgid == MAVLINK_MSG_SCALED_PRESSURE:
        time_boot_ms, press_abs, press_diff, temp_cdeg = struct.unpack("<Iffh", payload)
        return ParseResult(
            ok=True,
            protocol="mavlink",
            msg_id=msgid,
            msg_name=msg_name,
            unsigned_v2=unsigned_v2,
            payload_bytes=payload,
            decoded={
                **common,
                "timeBootMs": time_boot_ms,
                "pressAbsHpa": round(press_abs, 4),
                "pressDiffHpa": round(press_diff, 4),
                "temperatureC": round(temp_cdeg / 100.0, 2),
            },
        )

    if msgid == MAVLINK_MSG_GLOBAL_POSITION_INT:
        time_boot_ms, lat_e7, lon_e7, alt_mm, rel_alt_mm, vx, vy, vz, hdg = struct.unpack(
            "<IiiiihhhH", payload
        )
        return ParseResult(
            ok=True,
            protocol="mavlink",
            msg_id=msgid,
            msg_name=msg_name,
            unsigned_v2=unsigned_v2,
            payload_bytes=payload,
            decoded={
                **common,
                "timeBootMs": time_boot_ms,
                "lat": round(lat_e7 / 1e7, 7),
                "lon": round(lon_e7 / 1e7, 7),
                "altM": round(alt_mm / 1000.0, 3),
                "relativeAltM": round(rel_alt_mm / 1000.0, 3),
                "vxMps": round(vx / 100.0, 2),
                "vyMps": round(vy / 100.0, 2),
                "vzMps": round(vz / 100.0, 2),
                "headingDeg": None if hdg == 0xFFFF else round(hdg / 100.0, 2),
            },
        )

    if msgid == MAVLINK_MSG_ADSB_VEHICLE:
        (
            icao,
            lat_e7,
            lon_e7,
            alt_mm,
            hdg_cdeg,
            hor_vel_cms,
            ver_vel_cms,
            flags,
            squawk,
            alt_type,
            cs_bytes,
            emitter_type,
            tslc,
        ) = struct.unpack("<IiiiHHhHHB9sBB", payload)
        callsign = cs_bytes.split(b"\x00", 1)[0].decode("ascii", errors="replace").strip()
        return ParseResult(
            ok=True,
            protocol="mavlink",
            msg_id=msgid,
            msg_name=msg_name,
            unsigned_v2=unsigned_v2,
            payload_bytes=payload,
            decoded={
                **common,
                "icao": f"{icao & 0xFFFFFF:06X}",
                "icaoInt": icao,
                "lat": round(lat_e7 / 1e7, 7),
                "lon": round(lon_e7 / 1e7, 7),
                "altM": round(alt_mm / 1000.0, 3),
                "headingDeg": round(hdg_cdeg / 100.0, 2),
                "hVelMps": round(hor_vel_cms / 100.0, 2),
                "vVelMps": round(ver_vel_cms / 100.0, 2),
                "flags": flags,
                "squawk": squawk,
                "altitudeType": alt_type,
                "callsign": callsign,
                "emitterType": emitter_type,
                "tslc": tslc,
            },
        )

    return ParseResult(
        ok=False,
        protocol="mavlink",
        msg_id=msgid,
        msg_name=msg_name,
        rule="UNKNOWN_MESSAGE_ID",
        reason=f"Unsupported MAVLink message #{msgid}",
    )


# --- Encoders (used by fixture generator, attack injectors, and tests) ---


def encode_gdl90_heartbeat(time_of_day_s: int, gps_pos_valid: bool = True) -> bytes:
    tod = time_of_day_s & 0x1FFFF
    status1 = (0x80 if gps_pos_valid else 0x00) | 0x01
    status2 = ((tod >> 16) & 0x01) << 7
    body = bytes([GDL90_MSG_HEARTBEAT, status1, status2, tod & 0xFF, (tod >> 8) & 0xFF, 0, 0])
    crc = gdl90_crc16(body)
    return gdl90_stuff(body + bytes([crc & 0xFF, (crc >> 8) & 0xFF]))


def encode_gdl90_target(
    msg_id: int,
    icao: int,
    lat_deg: float,
    lon_deg: float,
    pressure_alt_ft: float,
    h_vel_kt: float,
    v_vel_fpm: float,
    track_deg: float,
    callsign: str,
    alert_status: int = 0,
    addr_type: int = 0,
    emitter_cat: int = 1,
    nic: int = 8,
    nacp: int = 9,
    misc: int = 0x09,
) -> bytes:
    lat_b0, lat_b1, lat_b2 = _encode_s24_be(_gdl90_latlon_from_deg(lat_deg))
    lon_b0, lon_b1, lon_b2 = _encode_s24_be(_gdl90_latlon_from_deg(lon_deg))
    alt_enc = max(0, min(0xFFE, int(round((pressure_alt_ft + 1000.0) / 25.0))))
    h_vel_enc = max(0, min(0xFFE, int(round(h_vel_kt))))
    v_vel_units = max(-2047, min(2047, int(round(v_vel_fpm / 64.0)))) & 0xFFF
    trk_enc = int(round((track_deg % 360.0) * 256.0 / 360.0)) & 0xFF
    cs = callsign.upper()[:8].ljust(8).encode("ascii")

    body = bytes(
        [
            msg_id & 0xFF,
            ((alert_status & 0x0F) << 4) | (addr_type & 0x0F),
            (icao >> 16) & 0xFF,
            (icao >> 8) & 0xFF,
            icao & 0xFF,
            lat_b0,
            lat_b1,
            lat_b2,
            lon_b0,
            lon_b1,
            lon_b2,
            (alt_enc >> 4) & 0xFF,
            ((alt_enc & 0x0F) << 4) | (misc & 0x0F),
            ((nic & 0x0F) << 4) | (nacp & 0x0F),
            (h_vel_enc >> 4) & 0xFF,
            ((h_vel_enc & 0x0F) << 4) | ((v_vel_units >> 8) & 0x0F),
            v_vel_units & 0xFF,
            trk_enc,
            emitter_cat & 0xFF,
            *cs,
            0x00,
        ]
    )
    crc = gdl90_crc16(body)
    return gdl90_stuff(body + bytes([crc & 0xFF, (crc >> 8) & 0xFF]))


def encode_gdl90_geo_alt(
    geo_alt_ft: float, vertical_warning: bool = False, vfom_m: int = 12
) -> bytes:
    alt_enc = max(-32768, min(32767, int(round(geo_alt_ft / 5.0))))
    metrics = (0x8000 if vertical_warning else 0) | (vfom_m & 0x7FFF)
    body = bytes([GDL90_MSG_OWNSHIP_GEO_ALT]) + struct.pack(">hH", alt_enc, metrics)
    crc = gdl90_crc16(body)
    return gdl90_stuff(body + bytes([crc & 0xFF, (crc >> 8) & 0xFF]))


def _encode_mavlink_raw(
    msgid: int,
    payload: bytes,
    seq: int,
    sysid: int,
    compid: int,
    version: int = 2,
    signed: bool = False,
    signature: bytes | None = None,
) -> bytes:
    if version == 1:
        header = bytes([MAVLINK_V1_MAGIC, len(payload), seq & 0xFF, sysid & 0xFF, compid & 0xFF, msgid & 0xFF])
        trimmed = payload
        sig = b""
    else:
        trimmed = payload.rstrip(b"\x00")
        if not trimmed:
            trimmed = b"\x00"
        incompat = MAVLINK_IFLAG_SIGNED if signed else 0
        header = bytes(
            [
                MAVLINK_V2_MAGIC,
                len(trimmed),
                incompat,
                0,
                seq & 0xFF,
                sysid & 0xFF,
                compid & 0xFF,
                msgid & 0xFF,
                (msgid >> 8) & 0xFF,
                (msgid >> 16) & 0xFF,
            ]
        )
        sig = (
            signature
            if signature is not None
            else (bytes([0x01]) + bytes(6) + bytes([0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF]))
        ) if signed else b""

    crc_body = header[1:] + trimmed
    crc = mavlink_crc16(crc_body, MAVLINK_CRC_EXTRA[msgid])
    return header + trimmed + bytes([crc & 0xFF, (crc >> 8) & 0xFF]) + sig


def encode_mavlink_scaled_pressure(
    time_boot_ms: int,
    press_abs_hpa: float,
    press_diff_hpa: float,
    temperature_c: float,
    seq: int,
    sysid: int = 1,
    compid: int = 1,
    version: int = 2,
    signed: bool = False,
) -> bytes:
    payload = struct.pack(
        "<Iffh",
        int(time_boot_ms),
        float(press_abs_hpa),
        float(press_diff_hpa),
        int(round(temperature_c * 100.0)),
    )
    return _encode_mavlink_raw(
        MAVLINK_MSG_SCALED_PRESSURE, payload, seq, sysid, compid, version=version, signed=signed
    )


def encode_mavlink_global_position_int(
    time_boot_ms: int,
    lat_deg: float,
    lon_deg: float,
    alt_m: float,
    rel_alt_m: float,
    vx_mps: float,
    vy_mps: float,
    vz_mps: float,
    heading_deg: float,
    seq: int,
    sysid: int = 1,
    compid: int = 1,
    version: int = 2,
    signed: bool = False,
) -> bytes:
    payload = struct.pack(
        "<IiiiihhhH",
        int(time_boot_ms),
        int(round(lat_deg * 1e7)),
        int(round(lon_deg * 1e7)),
        int(round(alt_m * 1000.0)),
        int(round(rel_alt_m * 1000.0)),
        int(round(vx_mps * 100.0)),
        int(round(vy_mps * 100.0)),
        int(round(vz_mps * 100.0)),
        int(round((heading_deg % 360.0) * 100.0)),
    )
    return _encode_mavlink_raw(
        MAVLINK_MSG_GLOBAL_POSITION_INT, payload, seq, sysid, compid, version=version, signed=signed
    )


def encode_mavlink_adsb_vehicle(
    icao: int,
    lat_deg: float,
    lon_deg: float,
    alt_m: float,
    heading_deg: float,
    h_vel_mps: float,
    v_vel_mps: float,
    callsign: str,
    seq: int,
    sysid: int = 1,
    compid: int = 1,
    flags: int = 0x001F,
    squawk: int = 0x1200,
    alt_type: int = 0,
    emitter_type: int = 14,
    tslc: int = 1,
    version: int = 2,
    signed: bool = False,
) -> bytes:
    cs = callsign.upper()[:9].encode("ascii").ljust(9, b"\x00")
    payload = struct.pack(
        "<IiiiHHhHHB9sBB",
        int(icao),
        int(round(lat_deg * 1e7)),
        int(round(lon_deg * 1e7)),
        int(round(alt_m * 1000.0)),
        int(round((heading_deg % 360.0) * 100.0)),
        int(round(h_vel_mps * 100.0)),
        int(round(v_vel_mps * 100.0)),
        int(flags),
        int(squawk),
        int(alt_type),
        cs,
        int(emitter_type),
        int(tslc),
    )
    return _encode_mavlink_raw(
        MAVLINK_MSG_ADSB_VEHICLE, payload, seq, sysid, compid, version=version, signed=signed
    )
