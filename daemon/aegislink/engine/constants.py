"""Shared protocol, cryptographic CRC, WGS-84, and kinematic envelope constants.

Mirrored verbatim in web/src/engine/constants.ts for bit-exact parity.
"""

from __future__ import annotations

from dataclasses import dataclass

# --- GDL-90 framing constants (FAA ICD 560-1058-00 Rev A) ---
GDL90_FLAG = 0x7E
GDL90_ESCAPE = 0x7D
GDL90_ESCAPE_XOR = 0x20

GDL90_MSG_HEARTBEAT = 0x00
GDL90_MSG_OWNSHIP = 0x0A
GDL90_MSG_OWNSHIP_GEO_ALT = 0x0B
GDL90_MSG_TRAFFIC = 0x14

GDL90_MSG_NAMES: dict[int, str] = {
    GDL90_MSG_HEARTBEAT: "HEARTBEAT",
    GDL90_MSG_OWNSHIP: "OWNSHIP_REPORT",
    GDL90_MSG_OWNSHIP_GEO_ALT: "OWNSHIP_GEO_ALT",
    GDL90_MSG_TRAFFIC: "TRAFFIC_REPORT",
}

# --- MAVLink framing constants ---
MAVLINK_V1_MAGIC = 0xFE
MAVLINK_V2_MAGIC = 0xFD
MAVLINK_IFLAG_SIGNED = 0x01
MAVLINK_SIGNATURE_LEN = 13

MAVLINK_MSG_SCALED_PRESSURE = 29
MAVLINK_MSG_GLOBAL_POSITION_INT = 33
MAVLINK_MSG_ADSB_VEHICLE = 246

MAVLINK_MSG_NAMES: dict[int, str] = {
    MAVLINK_MSG_SCALED_PRESSURE: "SCALED_PRESSURE",
    MAVLINK_MSG_GLOBAL_POSITION_INT: "GLOBAL_POSITION_INT",
    MAVLINK_MSG_ADSB_VEHICLE: "ADSB_VEHICLE",
}

# Official MAVLink common.xml CRC_EXTRA bytes (verified programmatically)
MAVLINK_CRC_EXTRA: dict[int, int] = {
    MAVLINK_MSG_SCALED_PRESSURE: 115,
    MAVLINK_MSG_GLOBAL_POSITION_INT: 104,
    MAVLINK_MSG_ADSB_VEHICLE: 184,
}

MAVLINK_PAYLOAD_LEN: dict[int, int] = {
    MAVLINK_MSG_SCALED_PRESSURE: 14,
    MAVLINK_MSG_GLOBAL_POSITION_INT: 28,
    MAVLINK_MSG_ADSB_VEHICLE: 38,
}

# --- Replay & sequence window constants ---
MAVLINK_SEQ_MAX_BACKWARD_WINDOW = 55  # delta > 200 mod 256 flagged as replay
GDL90_DEDUP_RING_SIZE = 128
GDL90_DEDUP_WINDOW_MS = 60_000

# --- WGS-84 ellipsoid constants ---
WGS84_A = 6378137.0
WGS84_F = 1.0 / 298.257223563
WGS84_E2 = WGS84_F * (2.0 - WGS84_F)
GRAVITY_MPS2 = 9.80665

# --- Unit conversion constants ---
FT_TO_M = 0.3048
KT_TO_MPS = 0.514444
FPM_TO_MPS = 0.00508
DEG_TO_RAD = 3.141592653589793 / 180.0
RAD_TO_DEG = 180.0 / 3.141592653589793

# --- Stage 4 cross-sensor altitude consistency constants ---
BARO_BIAS_SAMPLES = 5
BARO_BIAS_EMA_ALPHA = 0.01
BARO_BIAS_ADAPT_MAX_DIV_M = 40.0
MAX_ALT_DIVERGENCE_M = 150.0  # ~492 ft
MAX_ALT_RATE_DIVERGENCE_MPS = 35.0  # ~6,890 fpm
ALT_MEACONING_MAX_HORIZ_ERR_M = 500.0

# --- Standard atmosphere (ISA) ---
ISA_SEA_LEVEL_PRESS_HPA = 1013.25
ISA_EXPONENT = 0.190294957

# --- Capture file envelope ---
FIXTURE_MAGIC = b"AGLF"
FIXTURE_VERSION = 1
FIXTURE_PROTO_GDL90 = 1
FIXTURE_PROTO_MAVLINK = 2


@dataclass(frozen=True)
class AirframeProfile:
    """Airframe kinematic and Kalman filter envelope parameters."""

    name: str
    sigma_a: float
    r_pos: float
    nis_gate: float
    max_speed_mps: float
    max_lateral_g: float
    max_climb_mps: float
    max_turn_rate_dps: float
    traffic_max_speed_mps: float
    traffic_max_climb_mps: float
    traffic_max_closing_mps: float
    traffic_max_turn_rate_dps: float
    init_pos_var: float = 400.0
    init_vel_var: float = 10000.0


MANNED_AIRCRAFT_PROFILE = AirframeProfile(
    name="manned_aircraft",
    sigma_a=4.0,
    r_pos=18.0,
    nis_gate=21.108,  # chi-square df=3, p=0.0001
    max_speed_mps=160.0,  # ~311 kt
    max_lateral_g=2.5,
    max_climb_mps=20.0,  # ~3,937 fpm
    max_turn_rate_dps=12.0,
    traffic_max_speed_mps=190.0,  # ~369 kt terminal airspace ceiling
    traffic_max_climb_mps=25.0,
    traffic_max_closing_mps=220.0,
    traffic_max_turn_rate_dps=15.0,
)

AUTONOMOUS_VTOL_PROFILE = AirframeProfile(
    name="autonomous_vtol",
    sigma_a=6.5,
    r_pos=8.0,
    nis_gate=21.108,  # chi-square df=3, p=0.0001
    max_speed_mps=65.0,  # ~126 kt
    max_lateral_g=3.5,
    max_climb_mps=15.0,  # ~2,953 fpm
    max_turn_rate_dps=45.0,
    traffic_max_speed_mps=90.0,  # ~175 kt low-altitude corridor
    traffic_max_climb_mps=20.0,
    traffic_max_closing_mps=110.0,
    traffic_max_turn_rate_dps=45.0,
)

PROFILES: dict[str, AirframeProfile] = {
    "gdl90": MANNED_AIRCRAFT_PROFILE,
    "mavlink": AUTONOMOUS_VTOL_PROFILE,
}
