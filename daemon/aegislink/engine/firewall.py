"""4-stage deterministic telemetry firewall pipeline.

Exact behavioral parity mirror of web/src/engine/firewall.ts.
"""

from __future__ import annotations

import math
import time
from collections import deque
from typing import Any

from .constants import (
    ALT_MEACONING_MAX_HORIZ_ERR_M,
    BARO_BIAS_ADAPT_MAX_DIV_M,
    BARO_BIAS_EMA_ALPHA,
    BARO_BIAS_SAMPLES,
    GDL90_DEDUP_RING_SIZE,
    GDL90_DEDUP_WINDOW_MS,
    GDL90_FLAG,
    GDL90_MSG_HEARTBEAT,
    GDL90_MSG_OWNSHIP,
    GDL90_MSG_OWNSHIP_GEO_ALT,
    GDL90_MSG_TRAFFIC,
    MAVLINK_MSG_ADSB_VEHICLE,
    MAVLINK_MSG_GLOBAL_POSITION_INT,
    MAVLINK_MSG_SCALED_PRESSURE,
    MAVLINK_SEQ_MAX_BACKWARD_WINDOW,
    MAVLINK_V1_MAGIC,
    MAVLINK_V2_MAGIC,
    MAX_ALT_DIVERGENCE_M,
    MAX_ALT_RATE_DIVERGENCE_MPS,
    PROFILES,
    AirframeProfile,
)
from .crc import fnv1a_32, to_hex
from .ecef import bearing_deg, isa_pressure_to_alt_m, angular_diff_deg
from .kalman import EcefKalmanTracker
from .parsers import parse_gdl90_frame, parse_mavlink_frame
from .types import ProtocolKind, Verdict


class TelemetryFirewall:
    """Stateful 4-stage deterministic firewall for GDL-90 and MAVLink frames."""

    def __init__(
        self,
        profile_name: str | None = None,
        strict_v2_signing: bool = False,
    ) -> None:
        self.profile_override = profile_name
        self.strict_v2_signing = strict_v2_signing
        self._frame_index = 0

        # Trackers keyed by protocol so dual-protocol live bridge keeps separate state
        self._ownship_trackers: dict[str, EcefKalmanTracker] = {}
        self._traffic_trackers: dict[tuple[str, str], EcefKalmanTracker] = {}

        # Stage 2 replay tracking
        self._mav_last_seq: dict[tuple[int, int, int], int] = {}
        self._gdl90_last_heartbeat_tod: int | None = None
        self._gdl90_last_ts_ms: int | None = None
        self._gdl90_last_geo_ts_ms: int | None = None
        self._gdl90_dedup: deque[tuple[int, int]] = deque(maxlen=GDL90_DEDUP_RING_SIZE)

        # Stage 4 baro/GNSS altitude consistency per protocol
        self._baro_state: dict[str, dict[str, Any]] = {}

        # Aggregate telemetry counters
        self.total_inspected = 0
        self.total_passed = 0
        self.total_quarantined = 0
        self.total_dropped = 0

    def reset(self) -> None:
        self._frame_index = 0
        self._ownship_trackers.clear()
        self._traffic_trackers.clear()
        self._mav_last_seq.clear()
        self._gdl90_last_heartbeat_tod = None
        self._gdl90_last_ts_ms = None
        self._gdl90_last_geo_ts_ms = None
        self._gdl90_dedup.clear()
        self._baro_state.clear()
        self.total_inspected = 0
        self.total_passed = 0
        self.total_quarantined = 0
        self.total_dropped = 0

    def set_strict_v2_signing(self, enabled: bool) -> None:
        self.strict_v2_signing = bool(enabled)

    def _get_profile(self, protocol: str) -> AirframeProfile:
        key = self.profile_override or protocol
        if key == "manned_aircraft" or key == "gdl90":
            return PROFILES["gdl90"]
        return PROFILES["mavlink"]

    def _get_ownship_tracker(self, protocol: str) -> EcefKalmanTracker:
        tracker = self._ownship_trackers.get(protocol)
        if tracker is None:
            tracker = EcefKalmanTracker(self._get_profile(protocol))
            self._ownship_trackers[protocol] = tracker
        return tracker

    def _get_traffic_tracker(self, protocol: str, icao: str) -> EcefKalmanTracker:
        key = (protocol, icao)
        tracker = self._traffic_trackers.get(key)
        if tracker is None:
            tracker = EcefKalmanTracker(self._get_profile(protocol))
            self._traffic_trackers[key] = tracker
        return tracker

    def _get_baro_state(self, protocol: str) -> dict[str, Any]:
        st = self._baro_state.get(protocol)
        if st is None:
            st = {
                "last_baro_alt_m": None,
                "last_baro_ts_ms": None,
                "last_gnss_alt_m": None,
                "last_gnss_ts_ms": None,
                "bias_samples": [],
                "bias_m": None,
            }
            self._baro_state[protocol] = st
        return st

    def _evaluate_alt_divergence(
        self,
        protocol: str,
        gnss_alt_m: float,
        baro_alt_m: float,
        ts_ms: int,
        sensor_source: str,
    ) -> tuple[float | None, float | None, bool, str]:
        st = self._get_baro_state(protocol)
        raw_diff = gnss_alt_m - baro_alt_m
        bias_m = st["bias_m"]

        if bias_m is None:
            return None, None, False, ""

        divergence_m = abs(raw_diff - bias_m)
        rate_div_mps = 0.0
        prev_gnss = st["last_gnss_alt_m"]
        prev_gnss_ts = st["last_gnss_ts_ms"]
        prev_baro = st["last_baro_alt_m"]
        prev_baro_ts = st["last_baro_ts_ms"]

        if sensor_source == "gnss" and prev_gnss is not None and prev_gnss_ts is not None:
            dt = max(0.05, (ts_ms - prev_gnss_ts) / 1000.0)
            gnss_rate = (gnss_alt_m - prev_gnss) / dt
            baro_rate = 0.0
            if prev_baro is not None and prev_baro_ts is not None and ts_ms > prev_baro_ts:
                baro_rate = (baro_alt_m - prev_baro) / max(0.05, (ts_ms - prev_baro_ts) / 1000.0)
            rate_div_mps = abs(gnss_rate - baro_rate)

        if divergence_m > MAX_ALT_DIVERGENCE_M:
            return (
                divergence_m,
                rate_div_mps,
                True,
                (
                    f"GNSS/baro divergence {divergence_m:.1f}m ({divergence_m * 3.28084:.0f}ft) "
                    f"exceeds {MAX_ALT_DIVERGENCE_M:.1f}m limit (bias={bias_m:.1f}m)"
                ),
            )
        if rate_div_mps > MAX_ALT_RATE_DIVERGENCE_MPS:
            return (
                divergence_m,
                rate_div_mps,
                True,
                (
                    f"GNSS/baro climb-rate mismatch {rate_div_mps:.1f}m/s "
                    f"exceeds {MAX_ALT_RATE_DIVERGENCE_MPS:.1f}m/s limit"
                ),
            )
        return divergence_m, rate_div_mps, False, ""

    def _update_baro_bias(self, protocol: str, gnss_alt_m: float, baro_alt_m: float) -> None:
        st = self._get_baro_state(protocol)
        raw_diff = gnss_alt_m - baro_alt_m
        if st["bias_m"] is None:
            samples: list[float] = st["bias_samples"]
            samples.append(raw_diff)
            if len(samples) >= BARO_BIAS_SAMPLES:
                st["bias_m"] = sum(samples) / len(samples)
        else:
            if abs(raw_diff - st["bias_m"]) < BARO_BIAS_ADAPT_MAX_DIV_M:
                st["bias_m"] = (
                    (1.0 - BARO_BIAS_EMA_ALPHA) * st["bias_m"]
                    + BARO_BIAS_EMA_ALPHA * raw_diff
                )

    def _check_traffic_closing_speed(
        self,
        protocol: str,
        t_lat: float,
        t_lon: float,
        t_hdg: float,
        t_speed_mps: float,
    ) -> float:
        own = self._get_ownship_tracker(protocol).state
        if own is None:
            return 0.0
        # Vector from traffic to ownship
        brg_to_own = bearing_deg(t_lat, t_lon, own.last_lat, own.last_lon)
        t_cos = math.cos(math.radians(angular_diff_deg(t_hdg, brg_to_own)))
        t_closing = t_speed_mps * t_cos
        own_closing = 0.0
        if own.last_heading_deg is not None:
            brg_to_t = bearing_deg(own.last_lat, own.last_lon, t_lat, t_lon)
            own_closing = own.last_horiz_speed_mps * math.cos(
                math.radians(angular_diff_deg(own.last_heading_deg, brg_to_t))
            )
        return max(0.0, t_closing + own_closing)

    def _finalize(
        self,
        start_ns: int,
        verdict: Verdict,
    ) -> Verdict:
        verdict.latency_ms = (time.perf_counter_ns() - start_ns) / 1_000_000.0
        self.total_inspected += 1
        if verdict.verdict == "PASS":
            self.total_passed += 1
        elif verdict.verdict == "QUARANTINE":
            self.total_quarantined += 1
        else:
            self.total_dropped += 1
        return verdict

    def inspect(
        self,
        raw: bytes | bytearray,
        timestamp_ms: int,
        protocol_hint: ProtocolKind | None = None,
    ) -> Verdict:
        """Inspect one raw wire frame through all 4 deterministic stages."""
        start_ns = time.perf_counter_ns()
        frame_idx = self._frame_index
        self._frame_index += 1
        raw_bytes = bytes(raw)
        hex_str = to_hex(raw_bytes)

        # Protocol detection
        if protocol_hint in ("gdl90", "mavlink"):
            proto: ProtocolKind = protocol_hint
        elif raw_bytes and raw_bytes[0] == GDL90_FLAG:
            proto = "gdl90"
        elif raw_bytes and raw_bytes[0] in (MAVLINK_V1_MAGIC, MAVLINK_V2_MAGIC):
            proto = "mavlink"
        else:
            return self._finalize(
                start_ns,
                Verdict(
                    frame_index=frame_idx,
                    timestamp_ms=timestamp_ms,
                    protocol="unknown",
                    msg_id=None,
                    msg_name="UNKNOWN",
                    verdict="DROP",
                    stage=1,
                    rule="BAD_FRAMING",
                    reason=(
                        f"Unrecognized protocol magic byte 0x{raw_bytes[0]:02X}"
                        if raw_bytes
                        else "Empty frame payload"
                    ),
                    raw_hex=hex_str,
                    corrupted_byte_indices=[0] if raw_bytes else [],
                ),
            )

        if proto == "gdl90":
            return self._inspect_gdl90(start_ns, frame_idx, raw_bytes, hex_str, timestamp_ms)
        return self._inspect_mavlink(start_ns, frame_idx, raw_bytes, hex_str, timestamp_ms)

    def _inspect_gdl90(
        self,
        start_ns: int,
        frame_idx: int,
        raw_bytes: bytes,
        hex_str: str,
        timestamp_ms: int,
    ) -> Verdict:
        parsed = parse_gdl90_frame(raw_bytes)
        if not parsed.ok or parsed.decoded is None:
            return self._finalize(
                start_ns,
                Verdict(
                    frame_index=frame_idx,
                    timestamp_ms=timestamp_ms,
                    protocol="gdl90",
                    msg_id=parsed.msg_id,
                    msg_name=parsed.msg_name,
                    verdict="DROP",
                    stage=1,
                    rule=parsed.rule,
                    reason=parsed.reason,
                    raw_hex=hex_str,
                    corrupted_byte_indices=parsed.corrupted_byte_indices or [],
                ),
            )

        decoded = parsed.decoded
        msg_id = parsed.msg_id
        profile = self._get_profile("gdl90")

        # --- Stage 2: GDL-90 replay & cadence checks ---
        if msg_id == GDL90_MSG_HEARTBEAT:
            tod = int(decoded["timeOfDayS"])
            if self._gdl90_last_heartbeat_tod is not None:
                prev = self._gdl90_last_heartbeat_tod
                rollover = prev > 86000 and tod < 400
                if not rollover and tod <= prev:
                    return self._finalize(
                        start_ns,
                        Verdict(
                            frame_index=frame_idx,
                            timestamp_ms=timestamp_ms,
                            protocol="gdl90",
                            msg_id=msg_id,
                            msg_name=parsed.msg_name,
                            verdict="QUARANTINE",
                            stage=2,
                            rule="SEQ_REPLAY_DETECTED",
                            reason=f"Heartbeat time-of-day regressed/repeated ({tod}s <= {prev}s)",
                            raw_hex=hex_str,
                            decoded=decoded,
                        ),
                    )
            self._gdl90_last_heartbeat_tod = tod
            self._gdl90_last_ts_ms = (
                max(self._gdl90_last_ts_ms, timestamp_ms)
                if self._gdl90_last_ts_ms is not None
                else timestamp_ms
            )
            return self._finalize(
                start_ns,
                Verdict(
                    frame_index=frame_idx,
                    timestamp_ms=timestamp_ms,
                    protocol="gdl90",
                    msg_id=msg_id,
                    msg_name=parsed.msg_name,
                    verdict="PASS",
                    stage=4,
                    rule="OK",
                    reason="Heartbeat cadence valid",
                    raw_hex=hex_str,
                    decoded=decoded,
                ),
            )

        if msg_id in (GDL90_MSG_OWNSHIP, GDL90_MSG_TRAFFIC):
            if self._gdl90_last_ts_ms is not None and timestamp_ms < self._gdl90_last_ts_ms:
                return self._finalize(
                    start_ns,
                    Verdict(
                        frame_index=frame_idx,
                        timestamp_ms=timestamp_ms,
                        protocol="gdl90",
                        msg_id=msg_id,
                        msg_name=parsed.msg_name,
                        verdict="QUARANTINE",
                        stage=2,
                        rule="SEQ_REPLAY_DETECTED",
                        reason=(
                            f"Stale frame timestamp {timestamp_ms}ms < "
                            f"last accepted {self._gdl90_last_ts_ms}ms"
                        ),
                        raw_hex=hex_str,
                        decoded=decoded,
                    ),
                )
            p_hash = fnv1a_32(parsed.payload_bytes)
            for seen_hash, seen_ts in self._gdl90_dedup:
                if seen_hash == p_hash and abs(timestamp_ms - seen_ts) <= GDL90_DEDUP_WINDOW_MS:
                    return self._finalize(
                        start_ns,
                        Verdict(
                            frame_index=frame_idx,
                            timestamp_ms=timestamp_ms,
                            protocol="gdl90",
                            msg_id=msg_id,
                            msg_name=parsed.msg_name,
                            verdict="QUARANTINE",
                            stage=2,
                            rule="SEQ_REPLAY_DETECTED",
                            reason=(
                                f"Exact payload replay detected (fnv1a=0x{p_hash:08X}, "
                                f"orig_ts={seen_ts}ms)"
                            ),
                            raw_hex=hex_str,
                            decoded=decoded,
                        ),
                    )

            # --- Stage 3: Ownship / Traffic kinematics ---
            if msg_id == GDL90_MSG_OWNSHIP:
                baro_st = self._get_baro_state("gdl90")
                alt_m = (
                    float(decoded["pressureAltM"])
                    if decoded["pressureAltM"] is not None
                    else float(baro_st["last_baro_alt_m"] or 0.0)
                )
                rep_spd = float(decoded["hVelMps"]) if decoded["hVelMps"] is not None else None
                rep_climb = float(decoded["vVelMps"]) if decoded["vVelMps"] is not None else None
                tracker = self._get_ownship_tracker("gdl90")
                ev = tracker.evaluate(
                    lat_deg=float(decoded["lat"]),
                    lon_deg=float(decoded["lon"]),
                    alt_m=alt_m,
                    ts_ms=timestamp_ms,
                    heading_deg=float(decoded["trackDeg"]),
                    reported_speed_mps=rep_spd,
                    reported_climb_mps=rep_climb,
                )

                bad_reason = ""
                if not ev.initialized and ev.nis > ev.nis_gate:
                    bad_reason = (
                        f"NIS={ev.nis:.2f} exceeds gate {ev.nis_gate:.3f} "
                        f"(jump={ev.jump_m:.1f}m in {ev.dt_s:.2f}s)"
                    )
                elif not ev.initialized and ev.implied_speed_mps > profile.max_speed_mps:
                    bad_reason = (
                        f"Implied speed {ev.implied_speed_mps:.1f}m/s exceeds "
                        f"{profile.max_speed_mps:.1f}m/s envelope"
                    )
                elif rep_spd is not None and rep_spd > profile.max_speed_mps:
                    bad_reason = (
                        f"Reported speed {rep_spd:.1f}m/s exceeds "
                        f"{profile.max_speed_mps:.1f}m/s envelope"
                    )
                elif not ev.initialized and abs(ev.implied_climb_mps) > profile.max_climb_mps:
                    bad_reason = (
                        f"Climb rate {ev.implied_climb_mps:.1f}m/s exceeds "
                        f"±{profile.max_climb_mps:.1f}m/s envelope"
                    )
                elif not ev.initialized and ev.implied_lateral_g > profile.max_lateral_g:
                    bad_reason = (
                        f"Lateral accel {ev.implied_lateral_g:.2f}g exceeds "
                        f"{profile.max_lateral_g:.2f}g envelope"
                    )
                elif not ev.initialized and ev.implied_turn_rate_dps > profile.max_turn_rate_dps:
                    bad_reason = (
                        f"Turn rate {ev.implied_turn_rate_dps:.1f}deg/s exceeds "
                        f"{profile.max_turn_rate_dps:.1f}deg/s envelope"
                    )

                if bad_reason:
                    return self._finalize(
                        start_ns,
                        Verdict(
                            frame_index=frame_idx,
                            timestamp_ms=timestamp_ms,
                            protocol="gdl90",
                            msg_id=msg_id,
                            msg_name=parsed.msg_name,
                            verdict="QUARANTINE",
                            stage=3,
                            rule="NIS_KINEMATIC_VIOLATION",
                            reason=bad_reason,
                            nis=ev.nis,
                            nis_gate=ev.nis_gate,
                            raw_hex=hex_str,
                            decoded=decoded,
                        ),
                    )

                # Commit accepted ownship state
                tracker.commit(ev)
                baro_st["last_baro_alt_m"] = alt_m
                baro_st["last_baro_ts_ms"] = timestamp_ms
                self._gdl90_dedup.append((p_hash, timestamp_ms))
                self._gdl90_last_ts_ms = timestamp_ms
                return self._finalize(
                    start_ns,
                    Verdict(
                        frame_index=frame_idx,
                        timestamp_ms=timestamp_ms,
                        protocol="gdl90",
                        msg_id=msg_id,
                        msg_name=parsed.msg_name,
                        verdict="PASS",
                        stage=4,
                        rule="OK",
                        reason="Verified across stages 1-4",
                        nis=ev.nis,
                        nis_gate=ev.nis_gate,
                        raw_hex=hex_str,
                        decoded=decoded,
                    ),
                )

            # Traffic report 0x14
            rep_spd = float(decoded["hVelMps"] or 0.0)
            rep_climb = float(decoded["vVelMps"] or 0.0)
            t_alt = float(decoded["pressureAltM"] or 0.0)
            closing_mps = self._check_traffic_closing_speed(
                "gdl90",
                float(decoded["lat"]),
                float(decoded["lon"]),
                float(decoded["trackDeg"]),
                rep_spd,
            )
            t_tracker = self._get_traffic_tracker("gdl90", str(decoded["icao"]))
            ev = t_tracker.evaluate(
                lat_deg=float(decoded["lat"]),
                lon_deg=float(decoded["lon"]),
                alt_m=t_alt,
                ts_ms=timestamp_ms,
                heading_deg=float(decoded["trackDeg"]),
                reported_speed_mps=rep_spd,
                reported_climb_mps=rep_climb,
            )
            bad_reason = ""
            if rep_spd > profile.traffic_max_speed_mps:
                bad_reason = (
                    f"Traffic {decoded['callsign'] or decoded['icao']} speed {rep_spd:.1f}m/s "
                    f"exceeds {profile.traffic_max_speed_mps:.1f}m/s corridor ceiling"
                )
            elif abs(rep_climb) > profile.traffic_max_climb_mps:
                bad_reason = (
                    f"Traffic {decoded['callsign'] or decoded['icao']} climb {rep_climb:.1f}m/s "
                    f"exceeds ±{profile.traffic_max_climb_mps:.1f}m/s ceiling"
                )
            elif closing_mps > profile.traffic_max_closing_mps:
                bad_reason = (
                    f"Traffic closing speed {closing_mps:.1f}m/s exceeds "
                    f"{profile.traffic_max_closing_mps:.1f}m/s limit"
                )
            elif not ev.initialized and ev.nis > ev.nis_gate:
                bad_reason = (
                    f"Traffic NIS={ev.nis:.2f} exceeds gate {ev.nis_gate:.3f} "
                    f"(jump={ev.jump_m:.1f}m)"
                )
            elif not ev.initialized and ev.implied_speed_mps > profile.traffic_max_speed_mps:
                bad_reason = (
                    f"Traffic implied speed {ev.implied_speed_mps:.1f}m/s exceeds "
                    f"{profile.traffic_max_speed_mps:.1f}m/s"
                )
            elif not ev.initialized and ev.implied_turn_rate_dps > profile.traffic_max_turn_rate_dps:
                bad_reason = (
                    f"Traffic turn rate {ev.implied_turn_rate_dps:.1f}deg/s exceeds "
                    f"{profile.traffic_max_turn_rate_dps:.1f}deg/s"
                )

            if bad_reason:
                return self._finalize(
                    start_ns,
                    Verdict(
                        frame_index=frame_idx,
                        timestamp_ms=timestamp_ms,
                        protocol="gdl90",
                        msg_id=msg_id,
                        msg_name=parsed.msg_name,
                        verdict="QUARANTINE",
                        stage=3,
                        rule="TRACK_ENVELOPE_EXCEEDED",
                        reason=bad_reason,
                        nis=ev.nis,
                        nis_gate=ev.nis_gate,
                        raw_hex=hex_str,
                        decoded=decoded,
                    ),
                )

            t_tracker.commit(ev)
            self._gdl90_dedup.append((p_hash, timestamp_ms))
            self._gdl90_last_ts_ms = timestamp_ms
            return self._finalize(
                start_ns,
                Verdict(
                    frame_index=frame_idx,
                    timestamp_ms=timestamp_ms,
                    protocol="gdl90",
                    msg_id=msg_id,
                    msg_name=parsed.msg_name,
                    verdict="PASS",
                    stage=4,
                    rule="OK",
                    reason="Traffic track envelope verified",
                    nis=ev.nis,
                    nis_gate=ev.nis_gate,
                    raw_hex=hex_str,
                    decoded=decoded,
                ),
            )

        if msg_id == GDL90_MSG_OWNSHIP_GEO_ALT:
            if self._gdl90_last_geo_ts_ms is not None and timestamp_ms < self._gdl90_last_geo_ts_ms:
                return self._finalize(
                    start_ns,
                    Verdict(
                        frame_index=frame_idx,
                        timestamp_ms=timestamp_ms,
                        protocol="gdl90",
                        msg_id=msg_id,
                        msg_name=parsed.msg_name,
                        verdict="QUARANTINE",
                        stage=2,
                        rule="SEQ_REPLAY_DETECTED",
                        reason=(
                            f"Stale geo-alt timestamp {timestamp_ms}ms < "
                            f"{self._gdl90_last_geo_ts_ms}ms"
                        ),
                        raw_hex=hex_str,
                        decoded=decoded,
                    ),
                )
            baro_st = self._get_baro_state("gdl90")
            geo_alt_m = float(decoded["geoAltM"])
            alt_div_m: float | None = None
            if baro_st["last_baro_alt_m"] is not None:
                alt_div_m, _rate, failed, div_reason = self._evaluate_alt_divergence(
                    "gdl90",
                    geo_alt_m,
                    float(baro_st["last_baro_alt_m"]),
                    timestamp_ms,
                    sensor_source="gnss",
                )
                if failed:
                    return self._finalize(
                        start_ns,
                        Verdict(
                            frame_index=frame_idx,
                            timestamp_ms=timestamp_ms,
                            protocol="gdl90",
                            msg_id=msg_id,
                            msg_name=parsed.msg_name,
                            verdict="QUARANTINE",
                            stage=4,
                            rule="CROSS_SENSOR_ALT_DIVERGENCE",
                            reason=div_reason,
                            alt_divergence_m=alt_div_m,
                            raw_hex=hex_str,
                            decoded=decoded,
                        ),
                    )
                self._update_baro_bias("gdl90", geo_alt_m, float(baro_st["last_baro_alt_m"]))
            baro_st["last_gnss_alt_m"] = geo_alt_m
            baro_st["last_gnss_ts_ms"] = timestamp_ms
            self._gdl90_last_geo_ts_ms = timestamp_ms
            return self._finalize(
                start_ns,
                Verdict(
                    frame_index=frame_idx,
                    timestamp_ms=timestamp_ms,
                    protocol="gdl90",
                    msg_id=msg_id,
                    msg_name=parsed.msg_name,
                    verdict="PASS",
                    stage=4,
                    rule="OK",
                    reason="GNSS/baro altitude consistent",
                    alt_divergence_m=alt_div_m,
                    raw_hex=hex_str,
                    decoded=decoded,
                ),
            )

        return self._finalize(
            start_ns,
            Verdict(
                frame_index=frame_idx,
                timestamp_ms=timestamp_ms,
                protocol="gdl90",
                msg_id=msg_id,
                msg_name=parsed.msg_name,
                verdict="PASS",
                stage=4,
                rule="OK",
                reason="Pass-through GDL-90 message",
                raw_hex=hex_str,
                decoded=decoded,
            ),
        )

    def _inspect_mavlink(
        self,
        start_ns: int,
        frame_idx: int,
        raw_bytes: bytes,
        hex_str: str,
        timestamp_ms: int,
    ) -> Verdict:
        parsed = parse_mavlink_frame(raw_bytes)
        if not parsed.ok or parsed.decoded is None:
            return self._finalize(
                start_ns,
                Verdict(
                    frame_index=frame_idx,
                    timestamp_ms=timestamp_ms,
                    protocol="mavlink",
                    msg_id=parsed.msg_id,
                    msg_name=parsed.msg_name,
                    verdict="DROP",
                    stage=1,
                    rule=parsed.rule,
                    reason=parsed.reason,
                    unsigned_v2=parsed.unsigned_v2,
                    raw_hex=hex_str,
                    corrupted_byte_indices=parsed.corrupted_byte_indices or [],
                ),
            )

        decoded = parsed.decoded
        msg_id = int(parsed.msg_id)
        profile = self._get_profile("mavlink")

        # Strict MAVLink v2 cryptographic signing policy
        if self.strict_v2_signing and decoded["mavVersion"] == 2 and not decoded["signed"]:
            return self._finalize(
                start_ns,
                Verdict(
                    frame_index=frame_idx,
                    timestamp_ms=timestamp_ms,
                    protocol="mavlink",
                    msg_id=msg_id,
                    msg_name=parsed.msg_name,
                    verdict="QUARANTINE",
                    stage=1,
                    rule="UNSIGNED_MAVLINK_V2",
                    reason="Strict v2 signing enabled: MAVLINK_IFLAG_SIGNED bit not set",
                    unsigned_v2=True,
                    raw_hex=hex_str,
                    corrupted_byte_indices=[2],
                    decoded=decoded,
                ),
            )

        # --- Stage 2: Monotonic seq mod 256 per (sysId, compId, msgId) ---
        seq = int(decoded["seq"])
        seq_key = (int(decoded["sysId"]), int(decoded["compId"]), msg_id)
        if seq_key in self._mav_last_seq:
            last_seq = self._mav_last_seq[seq_key]
            delta = (seq - last_seq) & 0xFF
            if delta == 0 or delta > (255 - MAVLINK_SEQ_MAX_BACKWARD_WINDOW):
                return self._finalize(
                    start_ns,
                    Verdict(
                        frame_index=frame_idx,
                        timestamp_ms=timestamp_ms,
                        protocol="mavlink",
                        msg_id=msg_id,
                        msg_name=parsed.msg_name,
                        verdict="QUARANTINE",
                        stage=2,
                        rule="SEQ_REPLAY_DETECTED",
                        reason=(
                            f"Seq {seq} regressed/duplicated vs last {last_seq} "
                            f"(delta={delta} mod 256) on {seq_key}"
                        ),
                        unsigned_v2=parsed.unsigned_v2,
                        raw_hex=hex_str,
                        corrupted_byte_indices=[4 if decoded["mavVersion"] == 2 else 2],
                        decoded=decoded,
                    ),
                )

        # --- Message-specific Stage 3 & Stage 4 ---
        if msg_id == MAVLINK_MSG_SCALED_PRESSURE:
            baro_alt_m = isa_pressure_to_alt_m(float(decoded["pressAbsHpa"]))
            baro_st = self._get_baro_state("mavlink")
            baro_st["last_baro_alt_m"] = baro_alt_m
            baro_st["last_baro_ts_ms"] = timestamp_ms
            decoded["baroAltM"] = round(baro_alt_m, 3)
            self._mav_last_seq[seq_key] = seq
            return self._finalize(
                start_ns,
                Verdict(
                    frame_index=frame_idx,
                    timestamp_ms=timestamp_ms,
                    protocol="mavlink",
                    msg_id=msg_id,
                    msg_name=parsed.msg_name,
                    verdict="PASS",
                    stage=4,
                    rule="OK",
                    reason="Barometric pressure sample accepted",
                    unsigned_v2=parsed.unsigned_v2,
                    raw_hex=hex_str,
                    decoded=decoded,
                ),
            )

        if msg_id == MAVLINK_MSG_GLOBAL_POSITION_INT:
            lat = float(decoded["lat"])
            lon = float(decoded["lon"])
            alt_m = float(decoded["altM"])
            rep_spd = math.hypot(float(decoded["vxMps"]), float(decoded["vyMps"]))
            rep_climb = -float(decoded["vzMps"])  # NED z-down -> climb-up
            hdg = float(decoded["headingDeg"]) if decoded["headingDeg"] is not None else None

            tracker = self._get_ownship_tracker("mavlink")
            ev = tracker.evaluate(
                lat_deg=lat,
                lon_deg=lon,
                alt_m=alt_m,
                ts_ms=timestamp_ms,
                heading_deg=hdg,
                reported_speed_mps=rep_spd,
                reported_climb_mps=rep_climb,
            )

            # Check Stage 4 first when horizontal track is sane so elevation meaconing
            # is attributed to CROSS_SENSOR_ALT_DIVERGENCE rather than masked by 3D NIS.
            baro_st = self._get_baro_state("mavlink")
            alt_div_m: float | None = None
            if baro_st["last_baro_alt_m"] is not None:
                alt_div_m, _rate, div_failed, div_reason = self._evaluate_alt_divergence(
                    "mavlink",
                    alt_m,
                    float(baro_st["last_baro_alt_m"]),
                    timestamp_ms,
                    sensor_source="gnss",
                )
                if div_failed and (ev.initialized or ev.horiz_jump_m < ALT_MEACONING_MAX_HORIZ_ERR_M):
                    return self._finalize(
                        start_ns,
                        Verdict(
                            frame_index=frame_idx,
                            timestamp_ms=timestamp_ms,
                            protocol="mavlink",
                            msg_id=msg_id,
                            msg_name=parsed.msg_name,
                            verdict="QUARANTINE",
                            stage=4,
                            rule="CROSS_SENSOR_ALT_DIVERGENCE",
                            reason=div_reason,
                            nis=ev.nis,
                            nis_gate=ev.nis_gate,
                            alt_divergence_m=alt_div_m,
                            unsigned_v2=parsed.unsigned_v2,
                            raw_hex=hex_str,
                            decoded=decoded,
                        ),
                    )

            bad_reason = ""
            if not ev.initialized and ev.nis > ev.nis_gate:
                bad_reason = (
                    f"NIS={ev.nis:.2f} exceeds gate {ev.nis_gate:.3f} "
                    f"(jump={ev.jump_m:.1f}m in {ev.dt_s:.2f}s)"
                )
            elif not ev.initialized and ev.implied_speed_mps > profile.max_speed_mps:
                bad_reason = (
                    f"Implied speed {ev.implied_speed_mps:.1f}m/s exceeds "
                    f"{profile.max_speed_mps:.1f}m/s VTOL limit"
                )
            elif rep_spd > profile.max_speed_mps:
                bad_reason = (
                    f"Reported speed {rep_spd:.1f}m/s exceeds "
                    f"{profile.max_speed_mps:.1f}m/s VTOL limit"
                )
            elif not ev.initialized and abs(ev.implied_climb_mps) > profile.max_climb_mps:
                bad_reason = (
                    f"Climb rate {ev.implied_climb_mps:.1f}m/s exceeds "
                    f"±{profile.max_climb_mps:.1f}m/s VTOL limit"
                )
            elif not ev.initialized and ev.implied_lateral_g > profile.max_lateral_g:
                bad_reason = (
                    f"Lateral accel {ev.implied_lateral_g:.2f}g exceeds "
                    f"{profile.max_lateral_g:.2f}g VTOL limit"
                )
            elif not ev.initialized and ev.implied_turn_rate_dps > profile.max_turn_rate_dps:
                bad_reason = (
                    f"Turn rate {ev.implied_turn_rate_dps:.1f}deg/s exceeds "
                    f"{profile.max_turn_rate_dps:.1f}deg/s VTOL limit"
                )

            if bad_reason:
                return self._finalize(
                    start_ns,
                    Verdict(
                        frame_index=frame_idx,
                        timestamp_ms=timestamp_ms,
                        protocol="mavlink",
                        msg_id=msg_id,
                        msg_name=parsed.msg_name,
                        verdict="QUARANTINE",
                        stage=3,
                        rule="NIS_KINEMATIC_VIOLATION",
                        reason=bad_reason,
                        nis=ev.nis,
                        nis_gate=ev.nis_gate,
                        alt_divergence_m=alt_div_m,
                        unsigned_v2=parsed.unsigned_v2,
                        raw_hex=hex_str,
                        decoded=decoded,
                    ),
                )

            # Commit accepted state
            tracker.commit(ev)
            self._mav_last_seq[seq_key] = seq
            if baro_st["last_baro_alt_m"] is not None:
                self._update_baro_bias("mavlink", alt_m, float(baro_st["last_baro_alt_m"]))
            baro_st["last_gnss_alt_m"] = alt_m
            baro_st["last_gnss_ts_ms"] = timestamp_ms
            return self._finalize(
                start_ns,
                Verdict(
                    frame_index=frame_idx,
                    timestamp_ms=timestamp_ms,
                    protocol="mavlink",
                    msg_id=msg_id,
                    msg_name=parsed.msg_name,
                    verdict="PASS",
                    stage=4,
                    rule="OK",
                    reason="Verified across stages 1-4",
                    nis=ev.nis,
                    nis_gate=ev.nis_gate,
                    alt_divergence_m=alt_div_m,
                    unsigned_v2=parsed.unsigned_v2,
                    raw_hex=hex_str,
                    decoded=decoded,
                ),
            )

        if msg_id == MAVLINK_MSG_ADSB_VEHICLE:
            rep_spd = float(decoded["hVelMps"])
            rep_climb = float(decoded["vVelMps"])
            closing_mps = self._check_traffic_closing_speed(
                "mavlink",
                float(decoded["lat"]),
                float(decoded["lon"]),
                float(decoded["headingDeg"]),
                rep_spd,
            )
            t_tracker = self._get_traffic_tracker("mavlink", str(decoded["icao"]))
            ev = t_tracker.evaluate(
                lat_deg=float(decoded["lat"]),
                lon_deg=float(decoded["lon"]),
                alt_m=float(decoded["altM"]),
                ts_ms=timestamp_ms,
                heading_deg=float(decoded["headingDeg"]),
                reported_speed_mps=rep_spd,
                reported_climb_mps=rep_climb,
            )
            bad_reason = ""
            if rep_spd > profile.traffic_max_speed_mps:
                bad_reason = (
                    f"Traffic {decoded['callsign'] or decoded['icao']} speed {rep_spd:.1f}m/s "
                    f"exceeds {profile.traffic_max_speed_mps:.1f}m/s ceiling"
                )
            elif abs(rep_climb) > profile.traffic_max_climb_mps:
                bad_reason = (
                    f"Traffic {decoded['callsign'] or decoded['icao']} climb {rep_climb:.1f}m/s "
                    f"exceeds ±{profile.traffic_max_climb_mps:.1f}m/s ceiling"
                )
            elif closing_mps > profile.traffic_max_closing_mps:
                bad_reason = (
                    f"Traffic closing speed {closing_mps:.1f}m/s exceeds "
                    f"{profile.traffic_max_closing_mps:.1f}m/s limit"
                )
            elif not ev.initialized and ev.nis > ev.nis_gate:
                bad_reason = (
                    f"Traffic NIS={ev.nis:.2f} exceeds gate {ev.nis_gate:.3f} "
                    f"(jump={ev.jump_m:.1f}m)"
                )
            elif not ev.initialized and ev.implied_speed_mps > profile.traffic_max_speed_mps:
                bad_reason = (
                    f"Traffic implied speed {ev.implied_speed_mps:.1f}m/s exceeds "
                    f"{profile.traffic_max_speed_mps:.1f}m/s"
                )
            elif not ev.initialized and ev.implied_turn_rate_dps > profile.traffic_max_turn_rate_dps:
                bad_reason = (
                    f"Traffic turn rate {ev.implied_turn_rate_dps:.1f}deg/s exceeds "
                    f"{profile.traffic_max_turn_rate_dps:.1f}deg/s"
                )

            if bad_reason:
                return self._finalize(
                    start_ns,
                    Verdict(
                        frame_index=frame_idx,
                        timestamp_ms=timestamp_ms,
                        protocol="mavlink",
                        msg_id=msg_id,
                        msg_name=parsed.msg_name,
                        verdict="QUARANTINE",
                        stage=3,
                        rule="TRACK_ENVELOPE_EXCEEDED",
                        reason=bad_reason,
                        nis=ev.nis,
                        nis_gate=ev.nis_gate,
                        unsigned_v2=parsed.unsigned_v2,
                        raw_hex=hex_str,
                        decoded=decoded,
                    ),
                )

            t_tracker.commit(ev)
            self._mav_last_seq[seq_key] = seq
            return self._finalize(
                start_ns,
                Verdict(
                    frame_index=frame_idx,
                    timestamp_ms=timestamp_ms,
                    protocol="mavlink",
                    msg_id=msg_id,
                    msg_name=parsed.msg_name,
                    verdict="PASS",
                    stage=4,
                    rule="OK",
                    reason="Traffic track envelope verified",
                    nis=ev.nis,
                    nis_gate=ev.nis_gate,
                    unsigned_v2=parsed.unsigned_v2,
                    raw_hex=hex_str,
                    decoded=decoded,
                ),
            )

        return self._finalize(
            start_ns,
            Verdict(
                frame_index=frame_idx,
                timestamp_ms=timestamp_ms,
                protocol="mavlink",
                msg_id=msg_id,
                msg_name=parsed.msg_name,
                verdict="DROP",
                stage=1,
                rule="UNKNOWN_MESSAGE_ID",
                reason=f"Unsupported MAVLink message #{msg_id}",
                unsigned_v2=parsed.unsigned_v2,
                raw_hex=hex_str,
                decoded=decoded,
            ),
        )
