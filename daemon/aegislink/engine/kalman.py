"""6-state ECEF constant-velocity Kalman filter with analytic 3x3 NIS gate."""

from __future__ import annotations

import math
from dataclasses import dataclass

from .constants import AirframeProfile
from .ecef import angular_diff_deg, geodetic_to_ecef, horiz_distance_m


@dataclass
class KalmanSnapshot:
    """Immutable snapshot of a 3-axis decoupled CV Kalman filter state."""

    x: list[float]  # [X, Y, Z, Vx, Vy, Vz]
    # Per-axis 2x2 covariance blocks: [p_pos, p_cross, p_vel] for X, Y, Z
    p: list[tuple[float, float, float]]
    last_ts_ms: int
    last_lat: float
    last_lon: float
    last_alt_m: float
    last_heading_deg: float | None
    last_horiz_speed_mps: float


@dataclass
class KalmanEvaluation:
    """Non-mutating evaluation result prior to committing accepted state."""

    nis: float
    nis_gate: float
    dt_s: float
    jump_m: float
    horiz_jump_m: float
    implied_speed_mps: float
    implied_climb_mps: float
    implied_turn_rate_dps: float
    implied_lateral_g: float
    next_snapshot: KalmanSnapshot
    initialized: bool


def _invert_3x3_diag_or_full(
    s00: float, s11: float, s22: float
) -> tuple[float, float, float]:
    """Invert 3x3 diagonal innovation covariance S = H P H^T + R."""
    return (1.0 / s00, 1.0 / s11, 1.0 / s22)


class EcefKalmanTracker:
    """Constant-velocity ECEF Kalman filter supporting non-mutating evaluate/commit."""

    def __init__(self, profile: AirframeProfile) -> None:
        self.profile = profile
        self.state: KalmanSnapshot | None = None

    def reset(self) -> None:
        self.state = None

    def evaluate(
        self,
        lat_deg: float,
        lon_deg: float,
        alt_m: float,
        ts_ms: int,
        heading_deg: float | None = None,
        reported_speed_mps: float | None = None,
        reported_climb_mps: float | None = None,
    ) -> KalmanEvaluation:
        """Predict and score a measurement without mutating filter state."""
        z = geodetic_to_ecef(lat_deg, lon_deg, alt_m)

        if self.state is None:
            init_p = [
                (self.profile.init_pos_var, 0.0, self.profile.init_vel_var),
                (self.profile.init_pos_var, 0.0, self.profile.init_vel_var),
                (self.profile.init_pos_var, 0.0, self.profile.init_vel_var),
            ]
            snap = KalmanSnapshot(
                x=[z[0], z[1], z[2], 0.0, 0.0, 0.0],
                p=init_p,
                last_ts_ms=ts_ms,
                last_lat=lat_deg,
                last_lon=lon_deg,
                last_alt_m=alt_m,
                last_heading_deg=heading_deg,
                last_horiz_speed_mps=reported_speed_mps or 0.0,
            )
            return KalmanEvaluation(
                nis=0.0,
                nis_gate=self.profile.nis_gate,
                dt_s=0.0,
                jump_m=0.0,
                horiz_jump_m=0.0,
                implied_speed_mps=reported_speed_mps or 0.0,
                implied_climb_mps=reported_climb_mps or 0.0,
                implied_turn_rate_dps=0.0,
                implied_lateral_g=0.0,
                next_snapshot=snap,
                initialized=True,
            )

        raw_dt = (ts_ms - self.state.last_ts_ms) / 1000.0
        dt = max(0.05, min(10.0, raw_dt))
        q = self.profile.sigma_a * self.profile.sigma_a
        r_var = self.profile.r_pos * self.profile.r_pos

        dt2 = dt * dt
        dt3 = dt2 * dt
        dt4 = dt2 * dt2
        q_pp = q * dt4 * 0.25
        q_pv = q * dt3 * 0.5
        q_vv = q * dt2

        pred_x = [0.0] * 6
        pred_p: list[tuple[float, float, float]] = []
        innov = [0.0, 0.0, 0.0]
        s_diag = [0.0, 0.0, 0.0]

        for axis in range(3):
            pos = self.state.x[axis]
            vel = self.state.x[axis + 3]
            p_pp, p_pv, p_vv = self.state.p[axis]

            # State prediction: x' = F x
            px = pos + vel * dt
            pv = vel
            pred_x[axis] = px
            pred_x[axis + 3] = pv

            # Covariance prediction: P' = F P F^T + Q
            np_pp = p_pp + 2.0 * dt * p_pv + dt2 * p_vv + q_pp
            np_pv = p_pv + dt * p_vv + q_pv
            np_vv = p_vv + q_vv
            pred_p.append((np_pp, np_pv, np_vv))

            # Innovation v = z - H x' and S = H P' H^T + R
            innov[axis] = z[axis] - px
            s_diag[axis] = np_pp + r_var

        inv_s0, inv_s1, inv_s2 = _invert_3x3_diag_or_full(
            s_diag[0], s_diag[1], s_diag[2]
        )
        nis = (
            innov[0] * innov[0] * inv_s0
            + innov[1] * innov[1] * inv_s1
            + innov[2] * innov[2] * inv_s2
        )

        # Measurement update: K = P' H^T S^-1, x = x' + K v, P = (I - K H) P'
        upd_x = [0.0] * 6
        upd_p: list[tuple[float, float, float]] = []
        for axis in range(3):
            np_pp, np_pv, np_vv = pred_p[axis]
            inv_s = 1.0 / s_diag[axis]
            k_pos = np_pp * inv_s
            k_vel = np_pv * inv_s

            upd_x[axis] = pred_x[axis] + k_pos * innov[axis]
            upd_x[axis + 3] = pred_x[axis + 3] + k_vel * innov[axis]

            up_pp = (1.0 - k_pos) * np_pp
            up_pv = (1.0 - k_pos) * np_pv
            up_vv = max(1e-6, np_vv - k_vel * np_pv)
            upd_p.append((max(1e-6, up_pp), up_pv, up_vv))

        dx_raw = z[0] - self.state.x[0]
        dy_raw = z[1] - self.state.x[1]
        dz_raw = z[2] - self.state.x[2]
        jump_m = math.sqrt(dx_raw * dx_raw + dy_raw * dy_raw + dz_raw * dz_raw)
        horiz_jump = horiz_distance_m(
            self.state.last_lat, self.state.last_lon, lat_deg, lon_deg
        )
        eff_dt = max(0.05, raw_dt) if raw_dt > 0 else 0.05
        implied_speed = horiz_jump / eff_dt
        implied_climb = (alt_m - self.state.last_alt_m) / eff_dt

        turn_rate = 0.0
        lateral_g = 0.0
        if heading_deg is not None and self.state.last_heading_deg is not None:
            d_hdg = abs(angular_diff_deg(self.state.last_heading_deg, heading_deg))
            turn_rate = d_hdg / eff_dt
            spd = reported_speed_mps if reported_speed_mps is not None else implied_speed
            lateral_g = (spd * math.radians(turn_rate)) / 9.80665

        snap = KalmanSnapshot(
            x=upd_x,
            p=upd_p,
            last_ts_ms=ts_ms,
            last_lat=lat_deg,
            last_lon=lon_deg,
            last_alt_m=alt_m,
            last_heading_deg=heading_deg,
            last_horiz_speed_mps=reported_speed_mps
            if reported_speed_mps is not None
            else implied_speed,
        )
        return KalmanEvaluation(
            nis=nis,
            nis_gate=self.profile.nis_gate,
            dt_s=eff_dt,
            jump_m=jump_m,
            horiz_jump_m=horiz_jump,
            implied_speed_mps=implied_speed,
            implied_climb_mps=implied_climb,
            implied_turn_rate_dps=turn_rate,
            implied_lateral_g=lateral_g,
            next_snapshot=snap,
            initialized=False,
        )

    def commit(self, evaluation: KalmanEvaluation) -> None:
        """Persist post-update snapshot after frame passes all firewall stages."""
        self.state = evaluation.next_snapshot
