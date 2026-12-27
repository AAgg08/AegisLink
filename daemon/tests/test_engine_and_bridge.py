"""Pytest suite for Python AegisLink engine, fuzzing, and UDP loopback integration."""

from __future__ import annotations

import asyncio
import json
import random
import socket
from pathlib import Path

import pytest

from aegislink.bridge import TelemetryBridge
from aegislink.engine.crc import gdl90_crc16, gdl90_stuff, mavlink_crc16
from aegislink.engine.ecef import alt_m_to_isa_pressure_hpa, ecef_distance, geodetic_to_ecef, isa_pressure_to_alt_m
from aegislink.engine.firewall import TelemetryFirewall
from aegislink.engine.parsers import (
    encode_gdl90_geo_alt,
    encode_gdl90_heartbeat,
    encode_gdl90_target,
    encode_mavlink_adsb_vehicle,
    encode_mavlink_global_position_int,
    encode_mavlink_scaled_pressure,
    parse_gdl90_frame,
    parse_mavlink_frame,
)
from aegislink.fixtures import read_capture

FIXTURES = Path(__file__).resolve().parents[2] / "shared" / "fixtures"


def test_gdl90_crc_and_stuffing_roundtrip() -> None:
    raw_body = bytes([0x00, 0x81, 0x41, 0xDB, 0xD0, 0x08, 0x02])
    crc = gdl90_crc16(raw_body)
    frame = gdl90_stuff(raw_body + bytes([crc & 0xFF, (crc >> 8) & 0xFF]))
    # Ensure flag byte 0x7E never appears inside frame body
    assert 0x7E not in frame[1:-1]
    parsed = parse_gdl90_frame(frame)
    assert parsed.ok
    assert parsed.msg_id == 0x00


def test_ecef_and_isa_roundtrip() -> None:
    a = geodetic_to_ecef(32.9875, -97.0403, 868.68)
    b = geodetic_to_ecef(32.9875, -96.9953, 868.68)
    dist = ecef_distance(a, b)
    assert 4150.0 < dist < 4250.0
    for alt in (0.0, 200.0, 850.0, 3000.0):
        assert abs(isa_pressure_to_alt_m(alt_m_to_isa_pressure_hpa(alt)) - alt) < 0.01


def test_dfw_gdl90_capture_zero_false_positives() -> None:
    cap = read_capture(FIXTURES / "dfw_approach_gdl90.bin")
    fw = TelemetryFirewall()
    for rec in cap.records:
        v = fw.inspect(rec.raw, rec.timestamp_ms, protocol_hint=cap.protocol)
        assert v.verdict == "PASS", f"False positive on frame {v.frame_index}: {v.rule} {v.reason}"
    assert fw.total_inspected == len(cap.records)
    assert fw.total_quarantined == 0
    assert fw.total_dropped == 0


def test_vtol_mavlink_capture_zero_false_positives() -> None:
    cap = read_capture(FIXTURES / "vtol_patrol_mavlink.bin")
    fw = TelemetryFirewall()
    for rec in cap.records:
        v = fw.inspect(rec.raw, rec.timestamp_ms, protocol_hint=cap.protocol)
        assert v.verdict == "PASS", f"False positive on frame {v.frame_index}: {v.rule} {v.reason}"
    assert fw.total_inspected == len(cap.records)
    assert fw.total_quarantined == 0
    assert fw.total_dropped == 0


def test_four_adversarial_attack_classes_gdl90() -> None:
    fw = TelemetryFirewall()
    # Warm up 6 clean frames
    lat = 32.9800
    lon = -97.0403
    for i in range(6):
        ts = i * 1000
        assert fw.inspect(encode_gdl90_heartbeat(51720 + i), ts).verdict == "PASS"
        assert (
            fw.inspect(
                encode_gdl90_target(0x0A, 0xA5F312, lat - i * 0.00065, lon, 2700.0 - i * 12.0, 140.0, -720.0, 180.0, "N482TX"),
                ts + 50,
            ).verdict
            == "PASS"
        )
        assert fw.inspect(encode_gdl90_geo_alt(2785.0 - i * 12.0), ts + 100).verdict == "PASS"

    # 1. GPS step-jump spoof
    v_jump = fw.inspect(
        encode_gdl90_target(0x0A, 0xA5F312, lat - 0.0039, lon + 0.045, 2628.0, 140.0, -720.0, 180.0, "N482TX"),
        6050,
    )
    assert v_jump.verdict == "QUARANTINE"
    assert v_jump.rule == "NIS_KINEMATIC_VIOLATION"

    # 2. Phantom collision intruder
    v_phantom = fw.inspect(
        encode_gdl90_target(0x14, 0xDEAD01, lat - 0.007, lon, 2628.0, 520.0, 0.0, 0.0, "GHOST99"),
        6100,
    )
    assert v_phantom.verdict == "QUARANTINE"
    assert v_phantom.rule == "TRACK_ENVELOPE_EXCEEDED"

    # 3. Baro-GPS altitude meaconing
    v_alt = fw.inspect(encode_gdl90_geo_alt(2785.0 + 2800.0), 6150)
    assert v_alt.verdict == "QUARANTINE"
    assert v_alt.rule == "CROSS_SENSOR_ALT_DIVERGENCE"

    # 4a. Replay
    replay_frame = encode_gdl90_target(0x0A, 0xA5F312, lat, lon, 2700.0, 140.0, -720.0, 180.0, "N482TX")
    v_rep = fw.inspect(replay_frame, 6200)
    assert v_rep.verdict == "QUARANTINE"
    assert v_rep.rule == "SEQ_REPLAY_DETECTED"

    # 4b. CRC tamper
    bad = bytearray(replay_frame)
    bad[5] ^= 0xAA
    v_crc = fw.inspect(bytes(bad), 6250)
    assert v_crc.verdict == "DROP"
    assert v_crc.rule == "CRC16_MISMATCH"


def test_mavlink_v1_v2_and_strict_signing() -> None:
    fw = TelemetryFirewall(strict_v2_signing=True)
    unsigned_v2 = encode_mavlink_scaled_pressure(1000, 978.0, 4.0, 20.0, seq=0, version=2, signed=False)
    signed_v2 = encode_mavlink_scaled_pressure(1500, 978.0, 4.0, 20.0, seq=1, version=2, signed=True)
    v1 = encode_mavlink_scaled_pressure(2000, 978.0, 4.0, 20.0, seq=2, version=1)

    assert fw.inspect(unsigned_v2, 1000).rule == "UNSIGNED_MAVLINK_V2"
    assert fw.inspect(signed_v2, 1500).verdict == "PASS"
    assert fw.inspect(v1, 2000).verdict == "PASS"

    # Ensure seq replay is caught
    dup_signed = encode_mavlink_scaled_pressure(2500, 978.0, 4.0, 20.0, seq=1, version=2, signed=True)
    assert fw.inspect(dup_signed, 2500).rule == "SEQ_REPLAY_DETECTED"


def test_fuzz_malformed_streams_never_crash() -> None:
    rng = random.Random(42)
    fw = TelemetryFirewall()
    for i in range(500):
        length = rng.randint(0, 96)
        raw = bytearray(rng.randbytes(length))
        if raw and i % 3 == 0:
            raw[0] = 0x7E
        elif raw and i % 3 == 1:
            raw[0] = 0xFD
        v = fw.inspect(bytes(raw), i * 10)
        assert v.verdict in ("PASS", "QUARANTINE", "DROP")


def test_parity_vectors_all_expected_rules_present() -> None:
    payload = json.loads((FIXTURES / "parity_vectors.json").read_text())
    seen_rules: set[str] = set()
    for stream in payload["streams"]:
        fw = TelemetryFirewall(strict_v2_signing=stream["strictV2Signing"])
        for frame in stream["frames"]:
            v = fw.inspect(bytes.fromhex(frame["hex"]), frame["timestampMs"], frame["protocolHint"])
            seen_rules.add(v.rule)
            if frame["label"] == "mav_valid_signed":
                assert v.verdict == "PASS"
    assert {
        "OK",
        "BAD_FRAMING",
        "CRC16_MISMATCH",
        "TRUNCATED_SIGNATURE",
        "UNSIGNED_MAVLINK_V2",
        "SEQ_REPLAY_DETECTED",
        "NIS_KINEMATIC_VIOLATION",
        "TRACK_ENVELOPE_EXCEEDED",
        "CROSS_SENSOR_ALT_DIVERGENCE",
    }.issubset(seen_rules)


@pytest.mark.asyncio
async def test_udp_loopback_bridge_gdl90_and_mavlink() -> None:
    # Bind ephemeral/free ports to avoid clashing with anything on host
    def _free_udp_port() -> int:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.bind(("127.0.0.1", 0))
        p = s.getsockname()[1]
        s.close()
        return p

    def _free_tcp_port() -> int:
        s = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        s.bind(("127.0.0.1", 0))
        p = s.getsockname()[1]
        s.close()
        return p

    gdl_port = _free_udp_port()
    mav_port = _free_udp_port()
    ws_port = _free_tcp_port()

    bridge = TelemetryBridge(
        host="127.0.0.1",
        gdl90_port=gdl_port,
        mavlink_port=mav_port,
        ws_port=ws_port,
    )
    await bridge.start()
    try:
        sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            sock.sendto(encode_gdl90_heartbeat(51720), ("127.0.0.1", gdl_port))
            sock.sendto(
                encode_mavlink_adsb_vehicle(0xA2D419, 33.15, -97.13, 600.0, 90.0, 45.0, 0.0, "N172DF", seq=0),
                ("127.0.0.1", mav_port),
            )
            sock.sendto(b"\x7E\x0A\xFF\x00\x7E", ("127.0.0.1", gdl_port))
        finally:
            sock.close()
        await asyncio.sleep(0.15)
        assert bridge.firewall.total_inspected == 3
        assert bridge.firewall.total_passed == 2
        assert bridge.firewall.total_dropped == 1
        assert len(bridge.recent_verdicts) == 3
    finally:
        await bridge.stop()


def test_parse_helpers_smoke() -> None:
    g_raw = encode_gdl90_target(0x0A, 0x123456, 32.95, -97.04, 1500.0, 120.0, -512.0, 180.0, "TEST01")
    p = parse_gdl90_frame(g_raw)
    assert p.ok and p.decoded is not None and p.decoded["callsign"] == "TEST01"
    m_raw = encode_mavlink_global_position_int(1000, 33.14, -97.13, 320.0, 120.0, 20.0, 0.0, -1.0, 0.0, seq=7)
    mp = parse_mavlink_frame(m_raw)
    assert mp.ok and mp.decoded is not None and mp.decoded["seq"] == 7
    assert mavlink_crc16(b"\x00", 115) != 0
