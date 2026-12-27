"""WGS-84 geodetic <-> ECEF coordinate math and ISA barometric altitude."""

from __future__ import annotations

import math

from .constants import (
    DEG_TO_RAD,
    ISA_EXPONENT,
    ISA_SEA_LEVEL_PRESS_HPA,
    RAD_TO_DEG,
    WGS84_A,
    WGS84_E2,
)


def geodetic_to_ecef(lat_deg: float, lon_deg: float, alt_m: float) -> tuple[float, float, float]:
    """Convert WGS-84 (lat deg, lon deg, alt m) to ECEF (X, Y, Z) meters."""
    lat = lat_deg * DEG_TO_RAD
    lon = lon_deg * DEG_TO_RAD
    sin_lat = math.sin(lat)
    cos_lat = math.cos(lat)
    sin_lon = math.sin(lon)
    cos_lon = math.cos(lon)

    n = WGS84_A / math.sqrt(1.0 - WGS84_E2 * sin_lat * sin_lat)
    x = (n + alt_m) * cos_lat * cos_lon
    y = (n + alt_m) * cos_lat * sin_lon
    z = (n * (1.0 - WGS84_E2) + alt_m) * sin_lat
    return (x, y, z)


def ecef_distance(
    a: tuple[float, float, float], b: tuple[float, float, float]
) -> float:
    """Euclidean distance between two ECEF points in meters."""
    dx = a[0] - b[0]
    dy = a[1] - b[1]
    dz = a[2] - b[2]
    return math.sqrt(dx * dx + dy * dy + dz * dz)


def horiz_distance_m(lat1_deg: float, lon1_deg: float, lat2_deg: float, lon2_deg: float) -> float:
    """Haversine great-circle horizontal distance in meters."""
    dlat = (lat2_deg - lat1_deg) * DEG_TO_RAD
    dlon = (lon2_deg - lon1_deg) * DEG_TO_RAD
    lat1 = lat1_deg * DEG_TO_RAD
    lat2 = lat2_deg * DEG_TO_RAD
    s_dlat = math.sin(dlat * 0.5)
    s_dlon = math.sin(dlon * 0.5)
    a = s_dlat * s_dlat + math.cos(lat1) * math.cos(lat2) * s_dlon * s_dlon
    c = 2.0 * math.atan2(math.sqrt(a), math.sqrt(max(0.0, 1.0 - a)))
    return WGS84_A * c


def bearing_deg(lat1_deg: float, lon1_deg: float, lat2_deg: float, lon2_deg: float) -> float:
    """Initial bearing from point 1 to point 2 in degrees [0, 360)."""
    lat1 = lat1_deg * DEG_TO_RAD
    lat2 = lat2_deg * DEG_TO_RAD
    dlon = (lon2_deg - lon1_deg) * DEG_TO_RAD
    y = math.sin(dlon) * math.cos(lat2)
    x = math.cos(lat1) * math.sin(lat2) - math.sin(lat1) * math.cos(lat2) * math.cos(dlon)
    return (math.atan2(y, x) * RAD_TO_DEG + 360.0) % 360.0


def angular_diff_deg(a_deg: float, b_deg: float) -> float:
    """Shortest signed angular delta (b - a) in [-180, 180]."""
    d = (b_deg - a_deg + 180.0) % 360.0 - 180.0
    return d


def isa_pressure_to_alt_m(press_hpa: float) -> float:
    """Convert absolute atmospheric pressure (hPa) to ISA pressure altitude (m)."""
    if press_hpa <= 0.0:
        return 0.0
    return 44330.0 * (1.0 - math.pow(press_hpa / ISA_SEA_LEVEL_PRESS_HPA, ISA_EXPONENT))


def alt_m_to_isa_pressure_hpa(alt_m: float) -> float:
    """Convert ISA pressure altitude (m) to absolute pressure (hPa)."""
    ratio = max(0.05, 1.0 - alt_m / 44330.0)
    return ISA_SEA_LEVEL_PRESS_HPA * math.pow(ratio, 1.0 / ISA_EXPONENT)
