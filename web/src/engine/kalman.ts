import type { AirframeProfile } from "./constants.ts";
import { DEG_TO_RAD, GRAVITY_MPS2 } from "./constants.ts";
import { angularDiffDeg, geodeticToEcef, horizDistanceM } from "./ecef.ts";

export interface KalmanSnapshot {
  x: number[];
  p: [number, number, number][];
  lastTsMs: number;
  lastLat: number;
  lastLon: number;
  lastAltM: number;
  lastHeadingDeg: number | null;
  lastHorizSpeedMps: number;
}

export interface KalmanEvaluation {
  nis: number;
  nisGate: number;
  dtS: number;
  jumpM: number;
  horizJumpM: number;
  impliedSpeedMps: number;
  impliedClimbMps: number;
  impliedTurnRateDps: number;
  impliedLateralG: number;
  nextSnapshot: KalmanSnapshot;
  initialized: boolean;
}

export class EcefKalmanTracker {
  public readonly profile: AirframeProfile;
  public state: KalmanSnapshot | null = null;

  constructor(profile: AirframeProfile) {
    this.profile = profile;
  }

  public reset(): void {
    this.state = null;
  }

  public evaluate(
    latDeg: number,
    lonDeg: number,
    altM: number,
    tsMs: number,
    headingDeg: number | null = null,
    reportedSpeedMps: number | null = null,
    reportedClimbMps: number | null = null
  ): KalmanEvaluation {
    const z = geodeticToEcef(latDeg, lonDeg, altM);

    if (this.state === null) {
      const snap: KalmanSnapshot = {
        x: [z[0], z[1], z[2], 0.0, 0.0, 0.0],
        p: [
          [this.profile.initPosVar, 0.0, this.profile.initVelVar],
          [this.profile.initPosVar, 0.0, this.profile.initVelVar],
          [this.profile.initPosVar, 0.0, this.profile.initVelVar],
        ],
        lastTsMs: tsMs,
        lastLat: latDeg,
        lastLon: lonDeg,
        lastAltM: altM,
        lastHeadingDeg: headingDeg,
        lastHorizSpeedMps: reportedSpeedMps ?? 0.0,
      };
      return {
        nis: 0.0,
        nisGate: this.profile.nisGate,
        dtS: 0.0,
        jumpM: 0.0,
        horizJumpM: 0.0,
        impliedSpeedMps: reportedSpeedMps ?? 0.0,
        impliedClimbMps: reportedClimbMps ?? 0.0,
        impliedTurnRateDps: 0.0,
        impliedLateralG: 0.0,
        nextSnapshot: snap,
        initialized: true,
      };
    }

    const rawDt = (tsMs - this.state.lastTsMs) / 1000.0;
    const dt = Math.max(0.05, Math.min(10.0, rawDt));
    const q = this.profile.sigmaA * this.profile.sigmaA;
    const rVar = this.profile.rPos * this.profile.rPos;

    const dt2 = dt * dt;
    const dt3 = dt2 * dt;
    const dt4 = dt2 * dt2;
    const qPp = q * dt4 * 0.25;
    const qPv = q * dt3 * 0.5;
    const qVv = q * dt2;

    const predX = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
    const predP: [number, number, number][] = [];
    const innov = [0.0, 0.0, 0.0];
    const sDiag = [0.0, 0.0, 0.0];

    for (let axis = 0; axis < 3; axis++) {
      const pos = this.state.x[axis];
      const vel = this.state.x[axis + 3];
      const [pPp, pPv, pVv] = this.state.p[axis];

      const px = pos + vel * dt;
      predX[axis] = px;
      predX[axis + 3] = vel;

      const npPp = pPp + 2.0 * dt * pPv + dt2 * pVv + qPp;
      const npPv = pPv + dt * pVv + qPv;
      const npVv = pVv + qVv;
      predP.push([npPp, npPv, npVv]);

      innov[axis] = z[axis] - px;
      sDiag[axis] = npPp + rVar;
    }

    const nis =
      (innov[0] * innov[0]) / sDiag[0] +
      (innov[1] * innov[1]) / sDiag[1] +
      (innov[2] * innov[2]) / sDiag[2];

    const updX = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0];
    const updP: [number, number, number][] = [];
    for (let axis = 0; axis < 3; axis++) {
      const [npPp, npPv, npVv] = predP[axis];
      const invS = 1.0 / sDiag[axis];
      const kPos = npPp * invS;
      const kVel = npPv * invS;

      updX[axis] = predX[axis] + kPos * innov[axis];
      updX[axis + 3] = predX[axis + 3] + kVel * innov[axis];

      updP.push([
        Math.max(1e-6, (1.0 - kPos) * npPp),
        (1.0 - kPos) * npPv,
        Math.max(1e-6, npVv - kVel * npPv),
      ]);
    }

    const dxRaw = z[0] - this.state.x[0];
    const dyRaw = z[1] - this.state.x[1];
    const dzRaw = z[2] - this.state.x[2];
    const jumpM = Math.sqrt(dxRaw * dxRaw + dyRaw * dyRaw + dzRaw * dzRaw);
    const horizJumpM = horizDistanceM(
      this.state.lastLat,
      this.state.lastLon,
      latDeg,
      lonDeg
    );
    const effDt = rawDt > 0 ? Math.max(0.05, rawDt) : 0.05;
    const impliedSpeedMps = horizJumpM / effDt;
    const impliedClimbMps = (altM - this.state.lastAltM) / effDt;

    let turnRate = 0.0;
    let lateralG = 0.0;
    if (headingDeg !== null && this.state.lastHeadingDeg !== null) {
      const dHdg = Math.abs(angularDiffDeg(this.state.lastHeadingDeg, headingDeg));
      turnRate = dHdg / effDt;
      const spd = reportedSpeedMps !== null ? reportedSpeedMps : impliedSpeedMps;
      lateralG = (spd * turnRate * DEG_TO_RAD) / GRAVITY_MPS2;
    }

    const snap: KalmanSnapshot = {
      x: updX,
      p: updP,
      lastTsMs: tsMs,
      lastLat: latDeg,
      lastLon: lonDeg,
      lastAltM: altM,
      lastHeadingDeg: headingDeg,
      lastHorizSpeedMps: reportedSpeedMps !== null ? reportedSpeedMps : impliedSpeedMps,
    };

    return {
      nis,
      nisGate: this.profile.nisGate,
      dtS: effDt,
      jumpM,
      horizJumpM,
      impliedSpeedMps,
      impliedClimbMps,
      impliedTurnRateDps: turnRate,
      impliedLateralG: lateralG,
      nextSnapshot: snap,
      initialized: false,
    };
  }

  public commit(evaluation: KalmanEvaluation): void {
    this.state = evaluation.nextSnapshot;
  }
}
