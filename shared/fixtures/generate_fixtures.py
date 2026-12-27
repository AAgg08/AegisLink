#!/usr/bin/env python3
"""Generate deterministic synthetic physics-authentic binary captures and parity vectors.

All generated data is SYNTHETIC and modeled after nominal flight physics for testing,
benchmarking, and offline demonstration. It does not contain real ATC/FAA/DoD intercepts.
"""

from __future__ import annotations

import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "daemon"))

from aegislink.engine.constants import FT_TO_M  # noqa: E402
from aegislink.engine.ecef import alt_m_to_isa_pressure_hpa  # noqa: E402
from aegislink.engine.parsers import (  # noqa: E402
    encode_gdl90_geo_alt,
    encode_gdl90_heartbeat,
    encode_gdl90_target,
    encode_mavlink_adsb_vehicle,
    encode_mavlink_global_position_int,
    encode_mavlink_scaled_pressure,
)
from aegislink.fixtures import CaptureRecord, write_capture  # noqa: E402

OUT_DIR = Path(__file__).resolve().parent


def _offset_latlon(lat_deg: float, lon_deg: float, north_m: float, east_m: float) -> tuple[float, float]:
    dlat = north_m / 111_320.0
    dlon = east_m / (111_320.0 * math.cos(math.radians(lat_deg)))
    return lat_deg + dlat, lon_deg + dlon


def generate_dfw_gdl90() -> list[CaptureRecord]:
    """90 s synthetic ILS approach to KDFW Runway 18R (1 Hz ownship/geo/hb/traffic)."""
    records: list[CaptureRecord] = []
    # Runway 18R threshold ~32.9110 N, -97.0403 W; approach starts 8.5 km north
    base_lat, base_lon = 32.9875, -97.0403
    base_tod = 14 * 3600 + 22 * 60  # 14:22:00 UTC

    north_m = 0.0
    east_m = -220.0  # slight localizer intercept from west
    alt_ft = 2850.0

    for t_s in range(90):
        ts_ms = t_s * 1000
        # Decelerate gently from 144 kt to 132 kt
        gs_kt = 144.0 - (12.0 * (t_s / 89.0))
        gs_mps = gs_kt * 0.514444
        # Smoothly converge east_m to 0 during first 20 s
        if t_s < 20:
            east_vel = 11.0 * (1.0 - t_s / 20.0)
            track_deg = 180.0 - math.degrees(math.atan2(east_vel, gs_mps))
            east_m += east_vel
        else:
            east_vel = 0.0
            track_deg = 180.0
        v_vel_fpm = -720.0 if alt_ft > 900.0 else -450.0
        lat, lon = _offset_latlon(base_lat, base_lon, north_m, east_m)

        # Heartbeat
        records.append(CaptureRecord(ts_ms, encode_gdl90_heartbeat(base_tod + t_s)))
        # Ownship Report (0x0A)
        records.append(
            CaptureRecord(
                ts_ms + 50,
                encode_gdl90_target(
                    msg_id=0x0A,
                    icao=0xA5F312,
                    lat_deg=lat,
                    lon_deg=lon,
                    pressure_alt_ft=alt_ft,
                    h_vel_kt=gs_kt,
                    v_vel_fpm=v_vel_fpm,
                    track_deg=track_deg,
                    callsign="N482TX",
                    emitter_cat=1,
                ),
            )
        )
        # Ownship Geo Altitude (0x0B) — steady +85 ft QNH/geoid offset
        records.append(
            CaptureRecord(
                ts_ms + 100,
                encode_gdl90_geo_alt(alt_ft + 85.0 + 3.0 * math.sin(t_s * 0.2), vfom_m=11),
            )
        )
        # Cooperative parallel traffic on 18L (~1,650 m east, steady approach)
        t_lat, t_lon = _offset_latlon(base_lat, base_lon, north_m + 950.0, 1650.0)
        records.append(
            CaptureRecord(
                ts_ms + 150,
                encode_gdl90_target(
                    msg_id=0x14,
                    icao=0xA4B118,
                    lat_deg=t_lat,
                    lon_deg=t_lon,
                    pressure_alt_ft=alt_ft + 350.0,
                    h_vel_kt=138.0,
                    v_vel_fpm=-680.0,
                    track_deg=180.0,
                    callsign="SWA412",
                    emitter_cat=3,
                ),
            )
        )
        # Secondary departure traffic crossing safely westbound north of field
        if t_s % 2 == 0:
            d_lat, d_lon = _offset_latlon(32.9450, -97.0200, 120.0 * math.sin(t_s * 0.01), -95.0 * t_s)
            records.append(
                CaptureRecord(
                    ts_ms + 200,
                    encode_gdl90_target(
                        msg_id=0x14,
                        icao=0xA19C04,
                        lat_deg=d_lat,
                        lon_deg=d_lon,
                        pressure_alt_ft=4600.0 + t_s * 12.0,
                        h_vel_kt=198.0,
                        v_vel_fpm=1150.0,
                        track_deg=270.0,
                        callsign="AAL1190",
                        emitter_cat=3,
                    ),
                )
            )

        north_m -= gs_mps
        alt_ft += v_vel_fpm / 60.0

    return records


def generate_vtol_mavlink() -> list[CaptureRecord]:
    """90 s synthetic autonomous VTOL survey racetrack patrol (2 Hz position + baro)."""
    records: list[CaptureRecord] = []
    center_lat, center_lon = 33.1450, -97.1300
    base_alt_m = 320.0
    field_elev_m = 198.0
    radius_m = 480.0
    omega = 28.0 / radius_m  # ~28 m/s cruise (~0.058 rad/s, 3.3 deg/s, 0.17g!)
    seq_baro = 0
    seq_pos = 0
    seq_adsb = 0

    for step in range(180):
        ts_ms = step * 500
        t_s = ts_ms / 1000.0
        angle = omega * t_s
        # Smooth circular orbit survey pattern (well within autonomous VTOL limits)
        east_m = radius_m * math.sin(angle)
        north_m = radius_m * math.cos(angle)
        lat, lon = _offset_latlon(center_lat, center_lon, north_m, east_m)

        ve = radius_m * omega * math.cos(angle)
        vn = -radius_m * omega * math.sin(angle)
        alt_m = base_alt_m + 6.0 * math.sin(t_s * 0.08)
        vz_ned = -6.0 * 0.08 * math.cos(t_s * 0.08)
        hdg_deg = (math.degrees(math.atan2(ve, vn)) + 360.0) % 360.0

        # Non-standard QNH pressure bias (+3.2 hPa offset calibrated cleanly by Stage 4)
        press_hpa = alt_m_to_isa_pressure_hpa(alt_m) + 3.2

        # #29 SCALED_PRESSURE
        records.append(
            CaptureRecord(
                ts_ms,
                encode_mavlink_scaled_pressure(
                    time_boot_ms=ts_ms,
                    press_abs_hpa=press_hpa,
                    press_diff_hpa=4.8,
                    temperature_c=21.4,
                    seq=seq_baro & 0xFF,
                ),
            )
        )
        seq_baro += 1

        # #33 GLOBAL_POSITION_INT
        records.append(
            CaptureRecord(
                ts_ms + 20,
                encode_mavlink_global_position_int(
                    time_boot_ms=ts_ms + 20,
                    lat_deg=lat,
                    lon_deg=lon,
                    alt_m=alt_m,
                    rel_alt_m=alt_m - field_elev_m,
                    vx_mps=vn,
                    vy_mps=ve,
                    vz_mps=vz_ned,
                    heading_deg=hdg_deg,
                    seq=seq_pos & 0xFF,
                ),
            )
        )
        seq_pos += 1

        # Periodic cooperative traffic (#246 ADSB_VEHICLE) at 1 Hz
        if step % 2 == 0:
            t_lat, t_lon = _offset_latlon(center_lat, center_lon, 1950.0, -1400.0 + t_s * 48.0)
            records.append(
                CaptureRecord(
                    ts_ms + 40,
                    encode_mavlink_adsb_vehicle(
                        icao=0xA2D419,
                        lat_deg=t_lat,
                        lon_deg=t_lon,
                        alt_m=640.0,
                        heading_deg=90.0,
                        h_vel_mps=48.0,
                        v_vel_mps=0.0,
                        callsign="N172DF",
                        seq=seq_adsb & 0xFF,
                    ),
                )
            )
            seq_adsb += 1

    return records


def build_parity_vectors(
    gdl_records: list[CaptureRecord], mav_records: list[CaptureRecord]
) -> dict:
    """Build 140+ mixed benign + adversarial frame vectors for TS/Python parity."""
    gdl_stream: list[dict] = []
    # Take first 48 clean GDL-90 frames (~12 s of DFW approach)
    for rec in gdl_records[:48]:
        gdl_stream.append(
            {
                "label": "dfw_clean",
                "timestampMs": rec.timestamp_ms,
                "protocolHint": "gdl90",
                "hex": rec.raw.hex(),
            }
        )

    # Inject adversarial GDL-90 frames at end of sequence
    base_ts = gdl_records[48].timestamp_ms
    # 1) GPS step-jump spoof (+4.2 km east in 1 s)
    spoof_lat, spoof_lon = _offset_latlon(32.9800, -97.0403, 0.0, 4200.0)
    gdl_stream.append(
        {
            "label": "gdl90_gps_step_jump",
            "timestampMs": base_ts,
            "protocolHint": "gdl90",
            "hex": encode_gdl90_target(
                0x0A, 0xA5F312, spoof_lat, spoof_lon, 2710.0, 142.0, -720.0, 180.0, "N482TX"
            ).hex(),
        }
    )
    # 2) Phantom collision intruder (400 m ahead closing at 520 kt)
    ph_lat, ph_lon = _offset_latlon(32.9800, -97.0403, -400.0, 0.0)
    gdl_stream.append(
        {
            "label": "gdl90_phantom_intruder",
            "timestampMs": base_ts + 100,
            "protocolHint": "gdl90",
            "hex": encode_gdl90_target(
                0x14, 0xDEAD01, ph_lat, ph_lon, 2710.0, 520.0, 0.0, 0.0, "GHOST99"
            ).hex(),
        }
    )
    # 3) Baro-GPS altitude meaconing (+2,800 ft ramp vs flat baro)
    gdl_stream.append(
        {
            "label": "gdl90_baro_meaconing",
            "timestampMs": base_ts + 200,
            "protocolHint": "gdl90",
            "hex": encode_gdl90_geo_alt(2710.0 + 2800.0, vfom_m=14).hex(),
        }
    )
    # 4) Exact replay of ownship frame from t = 0
    gdl_stream.append(
        {
            "label": "gdl90_exact_replay",
            "timestampMs": base_ts + 300,
            "protocolHint": "gdl90",
            "hex": gdl_records[1].raw.hex(),
        }
    )
    # 5) Stale timestamp replay
    gdl_stream.append(
        {
            "label": "gdl90_stale_heartbeat",
            "timestampMs": base_ts + 350,
            "protocolHint": "gdl90",
            "hex": gdl_records[0].raw.hex(),
        }
    )
    # 6) CRC16 mismatch (flipped payload byte)
    tampered = bytearray(gdl_records[49].raw)
    tampered[6] ^= 0xFF
    gdl_stream.append(
        {
            "label": "gdl90_crc_tamper",
            "timestampMs": base_ts + 400,
            "protocolHint": "gdl90",
            "hex": bytes(tampered).hex(),
        }
    )
    # 7) Bad framing (missing flag)
    gdl_stream.append(
        {
            "label": "gdl90_bad_framing",
            "timestampMs": base_ts + 450,
            "protocolHint": "gdl90",
            "hex": "000102030405",
        }
    )
    # 8) Invalid escape sequence
    gdl_stream.append(
        {
            "label": "gdl90_bad_escape",
            "timestampMs": base_ts + 500,
            "protocolHint": "gdl90",
            "hex": "7e0a7d2200007e",
        }
    )

    mav_stream: list[dict] = []
    # Take first 60 clean MAVLink v2 VTOL frames (24 s of patrol)
    for rec in mav_records[:60]:
        mav_stream.append(
            {
                "label": "vtol_clean",
                "timestampMs": rec.timestamp_ms,
                "protocolHint": "mavlink",
                "hex": rec.raw.hex(),
            }
        )

    m_ts = mav_records[60].timestamp_ms
    # Add adversarial MAVLink frames
    # 1) GPS step-jump spoof (+4.2 km north)
    ms_lat, ms_lon = _offset_latlon(33.1490, -97.1290, 4200.0, 0.0)
    mav_stream.append(
        {
            "label": "mav_gps_step_jump",
            "timestampMs": m_ts,
            "protocolHint": "mavlink",
            "hex": encode_mavlink_global_position_int(
                m_ts, ms_lat, ms_lon, 323.0, 125.0, 20.0, 18.0, 0.0, 45.0, seq=120
            ).hex(),
        }
    )
    # 2) Phantom collision intruder (#246 ADSB_VEHICLE, 195 m/s)
    mav_stream.append(
        {
            "label": "mav_phantom_intruder",
            "timestampMs": m_ts + 50,
            "protocolHint": "mavlink",
            "hex": encode_mavlink_adsb_vehicle(
                0xBAD999, 33.1495, -97.1290, 323.0, 225.0, 195.0, 0.0, "PHNTM1", seq=120
            ).hex(),
        }
    )
    # 3) Baro-GPS altitude meaconing (+853 m vertical jump with flat baro & tiny horiz delta)
    mav_stream.append(
        {
            "label": "mav_baro_meaconing",
            "timestampMs": m_ts + 100,
            "protocolHint": "mavlink",
            "hex": encode_mavlink_global_position_int(
                m_ts + 100, 33.1490, -97.1290, 323.0 + 853.0, 978.0, 20.0, 18.0, 0.0, 45.0, seq=121
            ).hex(),
        }
    )
    # 4) Replay seq regression (seq=2 on #33 after seq ~23)
    mav_stream.append(
        {
            "label": "mav_seq_replay",
            "timestampMs": m_ts + 150,
            "protocolHint": "mavlink",
            "hex": encode_mavlink_global_position_int(
                m_ts + 150, 33.1490, -97.1290, 323.0, 125.0, 20.0, 18.0, 0.0, 45.0, seq=2
            ).hex(),
        }
    )
    # 5) CRC tamper
    m_tamp = bytearray(mav_records[61].raw)
    m_tamp[11] ^= 0x5A
    mav_stream.append(
        {
            "label": "mav_crc_tamper",
            "timestampMs": m_ts + 200,
            "protocolHint": "mavlink",
            "hex": bytes(m_tamp).hex(),
        }
    )
    # 6) Truncated signature (signed flag set, 13-byte signature removed)
    signed_frame = bytearray(
        encode_mavlink_global_position_int(
            m_ts + 250, 33.1490, -97.1290, 323.0, 125.0, 20.0, 18.0, 0.0, 45.0, seq=122, signed=True
        )
    )
    mav_stream.append(
        {
            "label": "mav_truncated_sig",
            "timestampMs": m_ts + 250,
            "protocolHint": "mavlink",
            "hex": bytes(signed_frame[:-13]).hex(),
        }
    )
    # 7) Valid MAVLink v2 signed frame (distinct sysId=4 for clean PASS)
    valid_signed_baro = encode_mavlink_scaled_pressure(
        m_ts + 300, 978.4, 4.1, 20.0, seq=0, sysid=4, compid=1, version=2, signed=True
    )
    mav_stream.append(
        {
            "label": "mav_valid_signed",
            "timestampMs": m_ts + 300,
            "protocolHint": "mavlink",
            "hex": valid_signed_baro.hex(),
        }
    )
    # 8) Valid MAVLink v1 frame (different sysId=2 so fresh seq window)
    mav_stream.append(
        {
            "label": "mav_v1_valid",
            "timestampMs": m_ts + 350,
            "protocolHint": "mavlink",
            "hex": encode_mavlink_scaled_pressure(
                m_ts + 350, 978.4, 4.1, 20.0, seq=0, sysid=2, compid=1, version=1
            ).hex(),
        }
    )
    # 9) Bad magic byte
    mav_stream.append(
        {
            "label": "mav_bad_magic",
            "timestampMs": m_ts + 400,
            "protocolHint": "mavlink",
            "hex": "fa0e0001011d000000000000",
        }
    )

    # Extra strict-signing stream (10 frames: 5 unsigned, 5 signed)
    strict_stream: list[dict] = []
    for i in range(5):
        ts = i * 500
        strict_stream.append(
            {
                "label": f"strict_unsigned_{i}",
                "timestampMs": ts,
                "protocolHint": "mavlink",
                "hex": encode_mavlink_scaled_pressure(
                    ts, 978.0, 4.5, 20.5, seq=i, version=2, signed=False
                ).hex(),
            }
        )
        strict_stream.append(
            {
                "label": f"strict_signed_{i}",
                "timestampMs": ts + 100,
                "protocolHint": "mavlink",
                "hex": encode_mavlink_scaled_pressure(
                    ts + 100, 978.0, 4.5, 20.5, seq=i + 10, sysid=3, version=2, signed=True
                ).hex(),
            }
        )

    # Extra GDL-90 clean trailing frames to exceed 130 total vectors
    for rec in gdl_records[50:62]:
        gdl_stream.append(
            {
                "label": "dfw_clean_tail",
                "timestampMs": rec.timestamp_ms,
                "protocolHint": "gdl90",
                "hex": rec.raw.hex(),
            }
        )

    # Unknown protocol raw frame
    gdl_stream.append(
        {
            "label": "unknown_magic",
            "timestampMs": gdl_records[62].timestamp_ms,
            "protocolHint": None,
            "hex": "deadbeefcafebabe",
        }
    )

    return {
        "syntheticDisclosure": (
            "Synthetic physics-authentic test vectors generated by shared/fixtures/generate_fixtures.py. "
            "No live FAA, ATC, or defense operational captures are included."
        ),
        "totalVectors": len(gdl_stream) + len(mav_stream) + len(strict_stream),
        "streams": [
            {"name": "gdl90_mixed", "strictV2Signing": False, "frames": gdl_stream},
            {"name": "mavlink_mixed", "strictV2Signing": False, "frames": mav_stream},
            {"name": "mavlink_strict_signing", "strictV2Signing": True, "frames": strict_stream},
        ],
    }


def main() -> int:
    gdl_records = generate_dfw_gdl90()
    mav_records = generate_vtol_mavlink()

    gdl_path = OUT_DIR / "dfw_approach_gdl90.bin"
    mav_path = OUT_DIR / "vtol_patrol_mavlink.bin"
    write_capture(gdl_path, "gdl90", gdl_records)
    write_capture(mav_path, "mavlink", mav_records)

    parity = build_parity_vectors(gdl_records, mav_records)
    parity_path = OUT_DIR / "parity_vectors.json"
    parity_path.write_text(json.dumps(parity, indent=2) + "\n")

    meta = {
        "synthetic": True,
        "disclosure": (
            "All captures in this directory are deterministic synthetic physics-authentic "
            "replay logs generated locally for verification, benchmarking, and demo playback."
        ),
        "captures": [
            {
                "file": gdl_path.name,
                "protocol": "gdl90",
                "title": "DFW Terminal Approach (KDFW RWY 18R)",
                "durationS": 90,
                "frameCount": len(gdl_records),
                "bytes": gdl_path.stat().st_size,
            },
            {
                "file": mav_path.name,
                "protocol": "mavlink",
                "title": "Autonomous VTOL Survey Patrol",
                "durationS": 90,
                "frameCount": len(mav_records),
                "bytes": mav_path.stat().st_size,
            },
        ],
        "parityVectors": parity["totalVectors"],
    }
    (OUT_DIR / "parity_meta.json").write_text(json.dumps(meta, indent=2) + "\n")

    print(
        f"Generated {gdl_path.name} ({len(gdl_records)} frames, {gdl_path.stat().st_size} B), "
        f"{mav_path.name} ({len(mav_records)} frames, {mav_path.stat().st_size} B), "
        f"parity_vectors.json ({parity['totalVectors']} vectors)."
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
