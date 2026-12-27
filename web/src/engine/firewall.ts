import {
  ALT_MEACONING_MAX_HORIZ_ERR_M,
  BARO_BIAS_ADAPT_MAX_DIV_M,
  BARO_BIAS_EMA_ALPHA,
  BARO_BIAS_SAMPLES,
  DEG_TO_RAD,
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
  type AirframeProfile,
} from "./constants.ts";
import { fnv1a32, toHex } from "./crc.ts";
import { angularDiffDeg, bearingDeg, isaPressureToAltM } from "./ecef.ts";
import { EcefKalmanTracker } from "./kalman.ts";
import { parseGdl90Frame, parseMavlinkFrame } from "./parsers.ts";
import type { ProtocolKind, Verdict } from "./types.ts";

interface BaroState {
  lastBaroAltM: number | null;
  lastBaroTsMs: number | null;
  lastGnssAltM: number | null;
  lastGnssTsMs: number | null;
  biasSamples: number[];
  biasM: number | null;
}

function nowMs(): number {
  return typeof performance !== "undefined" ? performance.now() : Date.now();
}

export class TelemetryFirewall {
  public profileOverride: string | null;
  public strictV2Signing: boolean;

  private frameIndex = 0;
  private ownshipTrackers = new Map<string, EcefKalmanTracker>();
  private trafficTrackers = new Map<string, EcefKalmanTracker>();

  private mavLastSeq = new Map<string, number>();
  private gdl90LastHeartbeatTod: number | null = null;
  private gdl90LastTsMs: number | null = null;
  private gdl90LastGeoTsMs: number | null = null;
  private gdl90Dedup: Array<[number, number]> = [];

  private baroState = new Map<string, BaroState>();

  public totalInspected = 0;
  public totalPassed = 0;
  public totalQuarantined = 0;
  public totalDropped = 0;

  constructor(profileName: string | null = null, strictV2Signing = false) {
    this.profileOverride = profileName;
    this.strictV2Signing = strictV2Signing;
  }

  public reset(): void {
    this.frameIndex = 0;
    this.ownshipTrackers.clear();
    this.trafficTrackers.clear();
    this.mavLastSeq.clear();
    this.gdl90LastHeartbeatTod = null;
    this.gdl90LastTsMs = null;
    this.gdl90LastGeoTsMs = null;
    this.gdl90Dedup = [];
    this.baroState.clear();
    this.totalInspected = 0;
    this.totalPassed = 0;
    this.totalQuarantined = 0;
    this.totalDropped = 0;
  }

  public setStrictV2Signing(enabled: boolean): void {
    this.strictV2Signing = enabled;
  }

  private getProfile(protocol: string): AirframeProfile {
    const key = this.profileOverride ?? protocol;
    if (key === "manned_aircraft" || key === "gdl90") {
      return PROFILES.gdl90;
    }
    return PROFILES.mavlink;
  }

  private getOwnshipTracker(protocol: string): EcefKalmanTracker {
    let t = this.ownshipTrackers.get(protocol);
    if (!t) {
      t = new EcefKalmanTracker(this.getProfile(protocol));
      this.ownshipTrackers.set(protocol, t);
    }
    return t;
  }

  private getTrafficTracker(protocol: string, icao: string): EcefKalmanTracker {
    const key = `${protocol}:${icao}`;
    let t = this.trafficTrackers.get(key);
    if (!t) {
      t = new EcefKalmanTracker(this.getProfile(protocol));
      this.trafficTrackers.set(key, t);
    }
    return t;
  }

  private getBaroState(protocol: string): BaroState {
    let st = this.baroState.get(protocol);
    if (!st) {
      st = {
        lastBaroAltM: null,
        lastBaroTsMs: null,
        lastGnssAltM: null,
        lastGnssTsMs: null,
        biasSamples: [],
        biasM: null,
      };
      this.baroState.set(protocol, st);
    }
    return st;
  }

  private evaluateAltDivergence(
    protocol: string,
    gnssAltM: number,
    baroAltM: number,
    tsMs: number,
    sensorSource: "gnss" | "baro"
  ): { divergenceM: number | null; failed: boolean; reason: string } {
    const st = this.getBaroState(protocol);
    if (st.biasM === null) {
      return { divergenceM: null, failed: false, reason: "" };
    }
    const rawDiff = gnssAltM - baroAltM;
    const divergenceM = Math.abs(rawDiff - st.biasM);
    let rateDivMps = 0.0;

    if (sensorSource === "gnss" && st.lastGnssAltM !== null && st.lastGnssTsMs !== null) {
      const dt = Math.max(0.05, (tsMs - st.lastGnssTsMs) / 1000.0);
      const gnssRate = (gnssAltM - st.lastGnssAltM) / dt;
      let baroRate = 0.0;
      if (st.lastBaroAltM !== null && st.lastBaroTsMs !== null && tsMs > st.lastBaroTsMs) {
        baroRate = (baroAltM - st.lastBaroAltM) / Math.max(0.05, (tsMs - st.lastBaroTsMs) / 1000.0);
      }
      rateDivMps = Math.abs(gnssRate - baroRate);
    }

    if (divergenceM > MAX_ALT_DIVERGENCE_M) {
      return {
        divergenceM,
        failed: true,
        reason: `GNSS/baro divergence ${divergenceM.toFixed(1)}m (${(divergenceM * 3.28084).toFixed(0)}ft) exceeds ${MAX_ALT_DIVERGENCE_M.toFixed(1)}m limit (bias=${st.biasM.toFixed(1)}m)`,
      };
    }
    if (rateDivMps > MAX_ALT_RATE_DIVERGENCE_MPS) {
      return {
        divergenceM,
        failed: true,
        reason: `GNSS/baro climb-rate mismatch ${rateDivMps.toFixed(1)}m/s exceeds ${MAX_ALT_RATE_DIVERGENCE_MPS.toFixed(1)}m/s limit`,
      };
    }
    return { divergenceM, failed: false, reason: "" };
  }

  private updateBaroBias(protocol: string, gnssAltM: number, baroAltM: number): void {
    const st = this.getBaroState(protocol);
    const rawDiff = gnssAltM - baroAltM;
    if (st.biasM === null) {
      st.biasSamples.push(rawDiff);
      if (st.biasSamples.length >= BARO_BIAS_SAMPLES) {
        const sum = st.biasSamples.reduce((a, b) => a + b, 0);
        st.biasM = sum / st.biasSamples.length;
      }
    } else if (Math.abs(rawDiff - st.biasM) < BARO_BIAS_ADAPT_MAX_DIV_M) {
      st.biasM = (1.0 - BARO_BIAS_EMA_ALPHA) * st.biasM + BARO_BIAS_EMA_ALPHA * rawDiff;
    }
  }

  private checkTrafficClosingSpeed(
    protocol: string,
    tLat: number,
    tLon: number,
    tHdg: number,
    tSpeedMps: number
  ): number {
    const own = this.getOwnshipTracker(protocol).state;
    if (!own) return 0.0;
    const brgToOwn = bearingDeg(tLat, tLon, own.lastLat, own.lastLon);
    const tClosing = tSpeedMps * Math.cos(angularDiffDeg(tHdg, brgToOwn) * DEG_TO_RAD);
    let ownClosing = 0.0;
    if (own.lastHeadingDeg !== null) {
      const brgToT = bearingDeg(own.lastLat, own.lastLon, tLat, tLon);
      ownClosing =
        own.lastHorizSpeedMps * Math.cos(angularDiffDeg(own.lastHeadingDeg, brgToT) * DEG_TO_RAD);
    }
    return Math.max(0.0, tClosing + ownClosing);
  }

  private pushDedup(hash: number, tsMs: number): void {
    this.gdl90Dedup.push([hash, tsMs]);
    if (this.gdl90Dedup.length > GDL90_DEDUP_RING_SIZE) {
      this.gdl90Dedup.shift();
    }
  }

  private finalize(startMs: number, verdict: Verdict): Verdict {
    verdict.latencyMs = Math.max(0, nowMs() - startMs);
    this.totalInspected += 1;
    if (verdict.verdict === "PASS") this.totalPassed += 1;
    else if (verdict.verdict === "QUARANTINE") this.totalQuarantined += 1;
    else this.totalDropped += 1;
    return verdict;
  }

  public inspect(
    raw: Uint8Array,
    timestampMs: number,
    protocolHint: ProtocolKind | null = null
  ): Verdict {
    const startMs = nowMs();
    const frameIdx = this.frameIndex++;
    const hexStr = toHex(raw);

    let proto: ProtocolKind;
    if (protocolHint === "gdl90" || protocolHint === "mavlink") {
      proto = protocolHint;
    } else if (raw.length > 0 && raw[0] === GDL90_FLAG) {
      proto = "gdl90";
    } else if (raw.length > 0 && (raw[0] === MAVLINK_V1_MAGIC || raw[0] === MAVLINK_V2_MAGIC)) {
      proto = "mavlink";
    } else {
      return this.finalize(startMs, {
        frameIndex: frameIdx,
        timestampMs,
        protocol: "unknown",
        msgId: null,
        msgName: "UNKNOWN",
        verdict: "DROP",
        stage: 1,
        rule: "BAD_FRAMING",
        reason:
          raw.length > 0
            ? `Unrecognized protocol magic byte 0x${raw[0].toString(16).toUpperCase().padStart(2, "0")}`
            : "Empty frame payload",
        nis: null,
        nisGate: null,
        altDivergenceM: null,
        latencyMs: 0,
        unsignedV2: false,
        rawHex: hexStr,
        corruptedByteIndices: raw.length > 0 ? [0] : [],
        decoded: {},
      });
    }

    if (proto === "gdl90") {
      return this.inspectGdl90(startMs, frameIdx, raw, hexStr, timestampMs);
    }
    return this.inspectMavlink(startMs, frameIdx, raw, hexStr, timestampMs);
  }

  private inspectGdl90(
    startMs: number,
    frameIdx: number,
    raw: Uint8Array,
    hexStr: string,
    timestampMs: number
  ): Verdict {
    const parsed = parseGdl90Frame(raw);
    if (!parsed.ok || parsed.decoded === null) {
      return this.finalize(startMs, {
        frameIndex: frameIdx,
        timestampMs,
        protocol: "gdl90",
        msgId: parsed.msgId,
        msgName: parsed.msgName,
        verdict: "DROP",
        stage: 1,
        rule: parsed.rule,
        reason: parsed.reason,
        nis: null,
        nisGate: null,
        altDivergenceM: null,
        latencyMs: 0,
        unsignedV2: false,
        rawHex: hexStr,
        corruptedByteIndices: parsed.corruptedByteIndices,
        decoded: {},
      });
    }

    const decoded = parsed.decoded;
    const msgId = parsed.msgId!;
    const profile = this.getProfile("gdl90");

    if (msgId === GDL90_MSG_HEARTBEAT) {
      const tod = decoded.timeOfDayS as number;
      if (this.gdl90LastHeartbeatTod !== null) {
        const prev = this.gdl90LastHeartbeatTod;
        const rollover = prev > 86000 && tod < 400;
        if (!rollover && tod <= prev) {
          return this.finalize(startMs, {
            frameIndex: frameIdx,
            timestampMs,
            protocol: "gdl90",
            msgId,
            msgName: parsed.msgName,
            verdict: "QUARANTINE",
            stage: 2,
            rule: "SEQ_REPLAY_DETECTED",
            reason: `Heartbeat time-of-day regressed/repeated (${tod}s <= ${prev}s)`,
            nis: null,
            nisGate: null,
            altDivergenceM: null,
            latencyMs: 0,
            unsignedV2: false,
            rawHex: hexStr,
            corruptedByteIndices: [],
            decoded,
          });
        }
      }
      this.gdl90LastHeartbeatTod = tod;
      this.gdl90LastTsMs =
        this.gdl90LastTsMs !== null ? Math.max(this.gdl90LastTsMs, timestampMs) : timestampMs;
      return this.finalize(startMs, {
        frameIndex: frameIdx,
        timestampMs,
        protocol: "gdl90",
        msgId,
        msgName: parsed.msgName,
        verdict: "PASS",
        stage: 4,
        rule: "OK",
        reason: "Heartbeat cadence valid",
        nis: null,
        nisGate: null,
        altDivergenceM: null,
        latencyMs: 0,
        unsignedV2: false,
        rawHex: hexStr,
        corruptedByteIndices: [],
        decoded,
      });
    }

    if (msgId === GDL90_MSG_OWNSHIP || msgId === GDL90_MSG_TRAFFIC) {
      if (this.gdl90LastTsMs !== null && timestampMs < this.gdl90LastTsMs) {
        return this.finalize(startMs, {
          frameIndex: frameIdx,
          timestampMs,
          protocol: "gdl90",
          msgId,
          msgName: parsed.msgName,
          verdict: "QUARANTINE",
          stage: 2,
          rule: "SEQ_REPLAY_DETECTED",
          reason: `Stale frame timestamp ${timestampMs}ms < last accepted ${this.gdl90LastTsMs}ms`,
          nis: null,
          nisGate: null,
          altDivergenceM: null,
          latencyMs: 0,
          unsignedV2: false,
          rawHex: hexStr,
          corruptedByteIndices: [],
          decoded,
        });
      }

      const pHash = fnv1a32(parsed.payloadBytes);
      for (const [seenHash, seenTs] of this.gdl90Dedup) {
        if (seenHash === pHash && Math.abs(timestampMs - seenTs) <= GDL90_DEDUP_WINDOW_MS) {
          return this.finalize(startMs, {
            frameIndex: frameIdx,
            timestampMs,
            protocol: "gdl90",
            msgId,
            msgName: parsed.msgName,
            verdict: "QUARANTINE",
            stage: 2,
            rule: "SEQ_REPLAY_DETECTED",
            reason: `Exact payload replay detected (fnv1a=0x${pHash.toString(16).toUpperCase().padStart(8, "0")}, orig_ts=${seenTs}ms)`,
            nis: null,
            nisGate: null,
            altDivergenceM: null,
            latencyMs: 0,
            unsignedV2: false,
            rawHex: hexStr,
            corruptedByteIndices: [],
            decoded,
          });
        }
      }

      if (msgId === GDL90_MSG_OWNSHIP) {
        const baroSt = this.getBaroState("gdl90");
        const altM =
          decoded.pressureAltM !== null
            ? (decoded.pressureAltM as number)
            : (baroSt.lastBaroAltM ?? 0.0);
        const repSpd = decoded.hVelMps !== null ? (decoded.hVelMps as number) : null;
        const repClimb = decoded.vVelMps !== null ? (decoded.vVelMps as number) : null;
        const tracker = this.getOwnshipTracker("gdl90");
        const ev = tracker.evaluate(
          decoded.lat as number,
          decoded.lon as number,
          altM,
          timestampMs,
          decoded.trackDeg as number,
          repSpd,
          repClimb
        );

        let badReason = "";
        if (!ev.initialized && ev.nis > ev.nisGate) {
          badReason = `NIS=${ev.nis.toFixed(2)} exceeds gate ${ev.nisGate.toFixed(3)} (jump=${ev.jumpM.toFixed(1)}m in ${ev.dtS.toFixed(2)}s)`;
        } else if (!ev.initialized && ev.impliedSpeedMps > profile.maxSpeedMps) {
          badReason = `Implied speed ${ev.impliedSpeedMps.toFixed(1)}m/s exceeds ${profile.maxSpeedMps.toFixed(1)}m/s envelope`;
        } else if (repSpd !== null && repSpd > profile.maxSpeedMps) {
          badReason = `Reported speed ${repSpd.toFixed(1)}m/s exceeds ${profile.maxSpeedMps.toFixed(1)}m/s envelope`;
        } else if (!ev.initialized && Math.abs(ev.impliedClimbMps) > profile.maxClimbMps) {
          badReason = `Climb rate ${ev.impliedClimbMps.toFixed(1)}m/s exceeds ±${profile.maxClimbMps.toFixed(1)}m/s envelope`;
        } else if (!ev.initialized && ev.impliedLateralG > profile.maxLateralG) {
          badReason = `Lateral accel ${ev.impliedLateralG.toFixed(2)}g exceeds ${profile.maxLateralG.toFixed(2)}g envelope`;
        } else if (!ev.initialized && ev.impliedTurnRateDps > profile.maxTurnRateDps) {
          badReason = `Turn rate ${ev.impliedTurnRateDps.toFixed(1)}deg/s exceeds ${profile.maxTurnRateDps.toFixed(1)}deg/s envelope`;
        }

        if (badReason) {
          return this.finalize(startMs, {
            frameIndex: frameIdx,
            timestampMs,
            protocol: "gdl90",
            msgId,
            msgName: parsed.msgName,
            verdict: "QUARANTINE",
            stage: 3,
            rule: "NIS_KINEMATIC_VIOLATION",
            reason: badReason,
            nis: ev.nis,
            nisGate: ev.nisGate,
            altDivergenceM: null,
            latencyMs: 0,
            unsignedV2: false,
            rawHex: hexStr,
            corruptedByteIndices: [],
            decoded,
          });
        }

        tracker.commit(ev);
        baroSt.lastBaroAltM = altM;
        baroSt.lastBaroTsMs = timestampMs;
        this.pushDedup(pHash, timestampMs);
        this.gdl90LastTsMs = timestampMs;
        return this.finalize(startMs, {
          frameIndex: frameIdx,
          timestampMs,
          protocol: "gdl90",
          msgId,
          msgName: parsed.msgName,
          verdict: "PASS",
          stage: 4,
          rule: "OK",
          reason: "Verified across stages 1-4",
          nis: ev.nis,
          nisGate: ev.nisGate,
          altDivergenceM: null,
          latencyMs: 0,
          unsignedV2: false,
          rawHex: hexStr,
          corruptedByteIndices: [],
          decoded,
        });
      }

      // Traffic 0x14
      const repSpd = (decoded.hVelMps as number | null) ?? 0.0;
      const repClimb = (decoded.vVelMps as number | null) ?? 0.0;
      const tAlt = (decoded.pressureAltM as number | null) ?? 0.0;
      const closingMps = this.checkTrafficClosingSpeed(
        "gdl90",
        decoded.lat as number,
        decoded.lon as number,
        decoded.trackDeg as number,
        repSpd
      );
      const tTracker = this.getTrafficTracker("gdl90", String(decoded.icao));
      const ev = tTracker.evaluate(
        decoded.lat as number,
        decoded.lon as number,
        tAlt,
        timestampMs,
        decoded.trackDeg as number,
        repSpd,
        repClimb
      );
      const label = String(decoded.callsign || decoded.icao);
      let badReason = "";
      if (repSpd > profile.trafficMaxSpeedMps) {
        badReason = `Traffic ${label} speed ${repSpd.toFixed(1)}m/s exceeds ${profile.trafficMaxSpeedMps.toFixed(1)}m/s corridor ceiling`;
      } else if (Math.abs(repClimb) > profile.trafficMaxClimbMps) {
        badReason = `Traffic ${label} climb ${repClimb.toFixed(1)}m/s exceeds ±${profile.trafficMaxClimbMps.toFixed(1)}m/s ceiling`;
      } else if (closingMps > profile.trafficMaxClosingMps) {
        badReason = `Traffic closing speed ${closingMps.toFixed(1)}m/s exceeds ${profile.trafficMaxClosingMps.toFixed(1)}m/s limit`;
      } else if (!ev.initialized && ev.nis > ev.nisGate) {
        badReason = `Traffic NIS=${ev.nis.toFixed(2)} exceeds gate ${ev.nisGate.toFixed(3)} (jump=${ev.jumpM.toFixed(1)}m)`;
      } else if (!ev.initialized && ev.impliedSpeedMps > profile.trafficMaxSpeedMps) {
        badReason = `Traffic implied speed ${ev.impliedSpeedMps.toFixed(1)}m/s exceeds ${profile.trafficMaxSpeedMps.toFixed(1)}m/s`;
      } else if (!ev.initialized && ev.impliedTurnRateDps > profile.trafficMaxTurnRateDps) {
        badReason = `Traffic turn rate ${ev.impliedTurnRateDps.toFixed(1)}deg/s exceeds ${profile.trafficMaxTurnRateDps.toFixed(1)}deg/s`;
      }

      if (badReason) {
        return this.finalize(startMs, {
          frameIndex: frameIdx,
          timestampMs,
          protocol: "gdl90",
          msgId,
          msgName: parsed.msgName,
          verdict: "QUARANTINE",
          stage: 3,
          rule: "TRACK_ENVELOPE_EXCEEDED",
          reason: badReason,
          nis: ev.nis,
          nisGate: ev.nisGate,
          altDivergenceM: null,
          latencyMs: 0,
          unsignedV2: false,
          rawHex: hexStr,
          corruptedByteIndices: [],
          decoded,
        });
      }

      tTracker.commit(ev);
      this.pushDedup(pHash, timestampMs);
      this.gdl90LastTsMs = timestampMs;
      return this.finalize(startMs, {
        frameIndex: frameIdx,
        timestampMs,
        protocol: "gdl90",
        msgId,
        msgName: parsed.msgName,
        verdict: "PASS",
        stage: 4,
        rule: "OK",
        reason: "Traffic track envelope verified",
        nis: ev.nis,
        nisGate: ev.nisGate,
        altDivergenceM: null,
        latencyMs: 0,
        unsignedV2: false,
        rawHex: hexStr,
        corruptedByteIndices: [],
        decoded,
      });
    }

    if (msgId === GDL90_MSG_OWNSHIP_GEO_ALT) {
      if (this.gdl90LastGeoTsMs !== null && timestampMs < this.gdl90LastGeoTsMs) {
        return this.finalize(startMs, {
          frameIndex: frameIdx,
          timestampMs,
          protocol: "gdl90",
          msgId,
          msgName: parsed.msgName,
          verdict: "QUARANTINE",
          stage: 2,
          rule: "SEQ_REPLAY_DETECTED",
          reason: `Stale geo-alt timestamp ${timestampMs}ms < ${this.gdl90LastGeoTsMs}ms`,
          nis: null,
          nisGate: null,
          altDivergenceM: null,
          latencyMs: 0,
          unsignedV2: false,
          rawHex: hexStr,
          corruptedByteIndices: [],
          decoded,
        });
      }
      const baroSt = this.getBaroState("gdl90");
      const geoAltM = decoded.geoAltM as number;
      let altDivM: number | null = null;
      if (baroSt.lastBaroAltM !== null) {
        const res = this.evaluateAltDivergence(
          "gdl90",
          geoAltM,
          baroSt.lastBaroAltM,
          timestampMs,
          "gnss"
        );
        altDivM = res.divergenceM;
        if (res.failed) {
          return this.finalize(startMs, {
            frameIndex: frameIdx,
            timestampMs,
            protocol: "gdl90",
            msgId,
            msgName: parsed.msgName,
            verdict: "QUARANTINE",
            stage: 4,
            rule: "CROSS_SENSOR_ALT_DIVERGENCE",
            reason: res.reason,
            nis: null,
            nisGate: null,
            altDivergenceM: altDivM,
            latencyMs: 0,
            unsignedV2: false,
            rawHex: hexStr,
            corruptedByteIndices: [],
            decoded,
          });
        }
        this.updateBaroBias("gdl90", geoAltM, baroSt.lastBaroAltM);
      }
      baroSt.lastGnssAltM = geoAltM;
      baroSt.lastGnssTsMs = timestampMs;
      this.gdl90LastGeoTsMs = timestampMs;
      return this.finalize(startMs, {
        frameIndex: frameIdx,
        timestampMs,
        protocol: "gdl90",
        msgId,
        msgName: parsed.msgName,
        verdict: "PASS",
        stage: 4,
        rule: "OK",
        reason: "GNSS/baro altitude consistent",
        nis: null,
        nisGate: null,
        altDivergenceM: altDivM,
        latencyMs: 0,
        unsignedV2: false,
        rawHex: hexStr,
        corruptedByteIndices: [],
        decoded,
      });
    }

    return this.finalize(startMs, {
      frameIndex: frameIdx,
      timestampMs,
      protocol: "gdl90",
      msgId,
      msgName: parsed.msgName,
      verdict: "PASS",
      stage: 4,
      rule: "OK",
      reason: "Pass-through GDL-90 message",
      nis: null,
      nisGate: null,
      altDivergenceM: null,
      latencyMs: 0,
      unsignedV2: false,
      rawHex: hexStr,
      corruptedByteIndices: [],
      decoded,
    });
  }

  private inspectMavlink(
    startMs: number,
    frameIdx: number,
    raw: Uint8Array,
    hexStr: string,
    timestampMs: number
  ): Verdict {
    const parsed = parseMavlinkFrame(raw);
    if (!parsed.ok || parsed.decoded === null) {
      return this.finalize(startMs, {
        frameIndex: frameIdx,
        timestampMs,
        protocol: "mavlink",
        msgId: parsed.msgId,
        msgName: parsed.msgName,
        verdict: "DROP",
        stage: 1,
        rule: parsed.rule,
        reason: parsed.reason,
        nis: null,
        nisGate: null,
        altDivergenceM: null,
        latencyMs: 0,
        unsignedV2: parsed.unsignedV2,
        rawHex: hexStr,
        corruptedByteIndices: parsed.corruptedByteIndices,
        decoded: {},
      });
    }

    const decoded = parsed.decoded;
    const msgId = parsed.msgId!;
    const profile = this.getProfile("mavlink");

    if (this.strictV2Signing && decoded.mavVersion === 2 && !decoded.signed) {
      return this.finalize(startMs, {
        frameIndex: frameIdx,
        timestampMs,
        protocol: "mavlink",
        msgId,
        msgName: parsed.msgName,
        verdict: "QUARANTINE",
        stage: 1,
        rule: "UNSIGNED_MAVLINK_V2",
        reason: "Strict v2 signing enabled: MAVLINK_IFLAG_SIGNED bit not set",
        nis: null,
        nisGate: null,
        altDivergenceM: null,
        latencyMs: 0,
        unsignedV2: true,
        rawHex: hexStr,
        corruptedByteIndices: [2],
        decoded,
      });
    }

    const seq = decoded.seq as number;
    const seqKey = `${decoded.sysId}:${decoded.compId}:${msgId}`;
    const lastSeq = this.mavLastSeq.get(seqKey);
    if (lastSeq !== undefined) {
      const delta = (seq - lastSeq) & 0xff;
      if (delta === 0 || delta > 255 - MAVLINK_SEQ_MAX_BACKWARD_WINDOW) {
        return this.finalize(startMs, {
          frameIndex: frameIdx,
          timestampMs,
          protocol: "mavlink",
          msgId,
          msgName: parsed.msgName,
          verdict: "QUARANTINE",
          stage: 2,
          rule: "SEQ_REPLAY_DETECTED",
          reason: `Seq ${seq} regressed/duplicated vs last ${lastSeq} (delta=${delta} mod 256) on (${decoded.sysId}, ${decoded.compId}, ${msgId})`,
          nis: null,
          nisGate: null,
          altDivergenceM: null,
          latencyMs: 0,
          unsignedV2: parsed.unsignedV2,
          rawHex: hexStr,
          corruptedByteIndices: [decoded.mavVersion === 2 ? 4 : 2],
          decoded,
        });
      }
    }

    if (msgId === MAVLINK_MSG_SCALED_PRESSURE) {
      const baroAltM = isaPressureToAltM(decoded.pressAbsHpa as number);
      const baroSt = this.getBaroState("mavlink");
      baroSt.lastBaroAltM = baroAltM;
      baroSt.lastBaroTsMs = timestampMs;
      decoded.baroAltM = Math.round(baroAltM * 1000) / 1000;
      this.mavLastSeq.set(seqKey, seq);
      return this.finalize(startMs, {
        frameIndex: frameIdx,
        timestampMs,
        protocol: "mavlink",
        msgId,
        msgName: parsed.msgName,
        verdict: "PASS",
        stage: 4,
        rule: "OK",
        reason: "Barometric pressure sample accepted",
        nis: null,
        nisGate: null,
        altDivergenceM: null,
        latencyMs: 0,
        unsignedV2: parsed.unsignedV2,
        rawHex: hexStr,
        corruptedByteIndices: [],
        decoded,
      });
    }

    if (msgId === MAVLINK_MSG_GLOBAL_POSITION_INT) {
      const lat = decoded.lat as number;
      const lon = decoded.lon as number;
      const altM = decoded.altM as number;
      const repSpd = Math.hypot(decoded.vxMps as number, decoded.vyMps as number);
      const repClimb = -(decoded.vzMps as number);
      const hdg = decoded.headingDeg !== null ? (decoded.headingDeg as number) : null;

      const tracker = this.getOwnshipTracker("mavlink");
      const ev = tracker.evaluate(lat, lon, altM, timestampMs, hdg, repSpd, repClimb);

      const baroSt = this.getBaroState("mavlink");
      let altDivM: number | null = null;
      if (baroSt.lastBaroAltM !== null) {
        const res = this.evaluateAltDivergence(
          "mavlink",
          altM,
          baroSt.lastBaroAltM,
          timestampMs,
          "gnss"
        );
        altDivM = res.divergenceM;
        if (res.failed && (ev.initialized || ev.horizJumpM < ALT_MEACONING_MAX_HORIZ_ERR_M)) {
          return this.finalize(startMs, {
            frameIndex: frameIdx,
            timestampMs,
            protocol: "mavlink",
            msgId,
            msgName: parsed.msgName,
            verdict: "QUARANTINE",
            stage: 4,
            rule: "CROSS_SENSOR_ALT_DIVERGENCE",
            reason: res.reason,
            nis: ev.nis,
            nisGate: ev.nisGate,
            altDivergenceM: altDivM,
            latencyMs: 0,
            unsignedV2: parsed.unsignedV2,
            rawHex: hexStr,
            corruptedByteIndices: [],
            decoded,
          });
        }
      }

      let badReason = "";
      if (!ev.initialized && ev.nis > ev.nisGate) {
        badReason = `NIS=${ev.nis.toFixed(2)} exceeds gate ${ev.nisGate.toFixed(3)} (jump=${ev.jumpM.toFixed(1)}m in ${ev.dtS.toFixed(2)}s)`;
      } else if (!ev.initialized && ev.impliedSpeedMps > profile.maxSpeedMps) {
        badReason = `Implied speed ${ev.impliedSpeedMps.toFixed(1)}m/s exceeds ${profile.maxSpeedMps.toFixed(1)}m/s VTOL limit`;
      } else if (repSpd > profile.maxSpeedMps) {
        badReason = `Reported speed ${repSpd.toFixed(1)}m/s exceeds ${profile.maxSpeedMps.toFixed(1)}m/s VTOL limit`;
      } else if (!ev.initialized && Math.abs(ev.impliedClimbMps) > profile.maxClimbMps) {
        badReason = `Climb rate ${ev.impliedClimbMps.toFixed(1)}m/s exceeds ±${profile.maxClimbMps.toFixed(1)}m/s VTOL limit`;
      } else if (!ev.initialized && ev.impliedLateralG > profile.maxLateralG) {
        badReason = `Lateral accel ${ev.impliedLateralG.toFixed(2)}g exceeds ${profile.maxLateralG.toFixed(2)}g VTOL limit`;
      } else if (!ev.initialized && ev.impliedTurnRateDps > profile.maxTurnRateDps) {
        badReason = `Turn rate ${ev.impliedTurnRateDps.toFixed(1)}deg/s exceeds ${profile.maxTurnRateDps.toFixed(1)}deg/s VTOL limit`;
      }

      if (badReason) {
        return this.finalize(startMs, {
          frameIndex: frameIdx,
          timestampMs,
          protocol: "mavlink",
          msgId,
          msgName: parsed.msgName,
          verdict: "QUARANTINE",
          stage: 3,
          rule: "NIS_KINEMATIC_VIOLATION",
          reason: badReason,
          nis: ev.nis,
          nisGate: ev.nisGate,
          altDivergenceM: altDivM,
          latencyMs: 0,
          unsignedV2: parsed.unsignedV2,
          rawHex: hexStr,
          corruptedByteIndices: [],
          decoded,
        });
      }

      tracker.commit(ev);
      this.mavLastSeq.set(seqKey, seq);
      if (baroSt.lastBaroAltM !== null) {
        this.updateBaroBias("mavlink", altM, baroSt.lastBaroAltM);
      }
      baroSt.lastGnssAltM = altM;
      baroSt.lastGnssTsMs = timestampMs;
      return this.finalize(startMs, {
        frameIndex: frameIdx,
        timestampMs,
        protocol: "mavlink",
        msgId,
        msgName: parsed.msgName,
        verdict: "PASS",
        stage: 4,
        rule: "OK",
        reason: "Verified across stages 1-4",
        nis: ev.nis,
        nisGate: ev.nisGate,
        altDivergenceM: altDivM,
        latencyMs: 0,
        unsignedV2: parsed.unsignedV2,
        rawHex: hexStr,
        corruptedByteIndices: [],
        decoded,
      });
    }

    if (msgId === MAVLINK_MSG_ADSB_VEHICLE) {
      const repSpd = decoded.hVelMps as number;
      const repClimb = decoded.vVelMps as number;
      const closingMps = this.checkTrafficClosingSpeed(
        "mavlink",
        decoded.lat as number,
        decoded.lon as number,
        decoded.headingDeg as number,
        repSpd
      );
      const tTracker = this.getTrafficTracker("mavlink", String(decoded.icao));
      const ev = tTracker.evaluate(
        decoded.lat as number,
        decoded.lon as number,
        decoded.altM as number,
        timestampMs,
        decoded.headingDeg as number,
        repSpd,
        repClimb
      );
      const label = String(decoded.callsign || decoded.icao);
      let badReason = "";
      if (repSpd > profile.trafficMaxSpeedMps) {
        badReason = `Traffic ${label} speed ${repSpd.toFixed(1)}m/s exceeds ${profile.trafficMaxSpeedMps.toFixed(1)}m/s ceiling`;
      } else if (Math.abs(repClimb) > profile.trafficMaxClimbMps) {
        badReason = `Traffic ${label} climb ${repClimb.toFixed(1)}m/s exceeds ±${profile.trafficMaxClimbMps.toFixed(1)}m/s ceiling`;
      } else if (closingMps > profile.trafficMaxClosingMps) {
        badReason = `Traffic closing speed ${closingMps.toFixed(1)}m/s exceeds ${profile.trafficMaxClosingMps.toFixed(1)}m/s limit`;
      } else if (!ev.initialized && ev.nis > ev.nisGate) {
        badReason = `Traffic NIS=${ev.nis.toFixed(2)} exceeds gate ${ev.nisGate.toFixed(3)} (jump=${ev.jumpM.toFixed(1)}m)`;
      } else if (!ev.initialized && ev.impliedSpeedMps > profile.trafficMaxSpeedMps) {
        badReason = `Traffic implied speed ${ev.impliedSpeedMps.toFixed(1)}m/s exceeds ${profile.trafficMaxSpeedMps.toFixed(1)}m/s`;
      } else if (!ev.initialized && ev.impliedTurnRateDps > profile.trafficMaxTurnRateDps) {
        badReason = `Traffic turn rate ${ev.impliedTurnRateDps.toFixed(1)}deg/s exceeds ${profile.trafficMaxTurnRateDps.toFixed(1)}deg/s`;
      }

      if (badReason) {
        return this.finalize(startMs, {
          frameIndex: frameIdx,
          timestampMs,
          protocol: "mavlink",
          msgId,
          msgName: parsed.msgName,
          verdict: "QUARANTINE",
          stage: 3,
          rule: "TRACK_ENVELOPE_EXCEEDED",
          reason: badReason,
          nis: ev.nis,
          nisGate: ev.nisGate,
          altDivergenceM: null,
          latencyMs: 0,
          unsignedV2: parsed.unsignedV2,
          rawHex: hexStr,
          corruptedByteIndices: [],
          decoded,
        });
      }

      tTracker.commit(ev);
      this.mavLastSeq.set(seqKey, seq);
      return this.finalize(startMs, {
        frameIndex: frameIdx,
        timestampMs,
        protocol: "mavlink",
        msgId,
        msgName: parsed.msgName,
        verdict: "PASS",
        stage: 4,
        rule: "OK",
        reason: "Traffic track envelope verified",
        nis: ev.nis,
        nisGate: ev.nisGate,
        altDivergenceM: null,
        latencyMs: 0,
        unsignedV2: parsed.unsignedV2,
        rawHex: hexStr,
        corruptedByteIndices: [],
        decoded,
      });
    }

    return this.finalize(startMs, {
      frameIndex: frameIdx,
      timestampMs,
      protocol: "mavlink",
      msgId,
      msgName: parsed.msgName,
      verdict: "DROP",
      stage: 1,
      rule: "UNKNOWN_MESSAGE_ID",
      reason: `Unsupported MAVLink message #${msgId}`,
      nis: null,
      nisGate: null,
      altDivergenceM: null,
      latencyMs: 0,
      unsignedV2: parsed.unsignedV2,
      rawHex: hexStr,
      corruptedByteIndices: [],
      decoded,
    });
  }
}
