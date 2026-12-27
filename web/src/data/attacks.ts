import {
  FT_TO_M,
  GDL90_MSG_OWNSHIP,
  GDL90_MSG_TRAFFIC,
  encodeGdl90GeoAlt,
  encodeGdl90Heartbeat,
  encodeGdl90Target,
  encodeMavlinkAdsbVehicle,
  encodeMavlinkGlobalPositionInt,
  fromHex,
  parseGdl90Frame,
  parseMavlinkFrame,
  type ProtocolKind,
} from "../engine/index.ts";

export type AttackId =
  | "gps_step_jump"
  | "phantom_intruder"
  | "baro_meaconing"
  | "replay_tamper";

export interface InjectedAttackFrame {
  attackId: AttackId;
  label: string;
  timestampMs: number;
  protocol: "gdl90" | "mavlink";
  raw: Uint8Array;
  mutatedByteIndices: number[];
  baselineDecoded: Record<string, unknown> | null;
  note: string;
}

export interface OwnshipRef {
  lat: number;
  lon: number;
  altM: number;
  pressureAltFt: number;
  headingDeg: number;
  speedMps: number;
  tsMs: number;
  seq: number;
}

function offsetLatLon(
  latDeg: number,
  lonDeg: number,
  northM: number,
  eastM: number
): [number, number] {
  const dLat = northM / 111320.0;
  const dLon = eastM / (111320.0 * Math.cos((latDeg * Math.PI) / 180.0));
  return [latDeg + dLat, lonDeg + dLon];
}

function diffByteIndices(a: Uint8Array, b: Uint8Array): number[] {
  const out: number[] = [];
  const maxLen = Math.max(a.length, b.length);
  for (let i = 0; i < maxLen; i++) {
    if (i >= a.length || i >= b.length || a[i] !== b[i]) {
      out.push(i);
    }
  }
  return out;
}

export interface AttackContext {
  protocol: "gdl90" | "mavlink";
  ownship: OwnshipRef;
  replaySourceRaw: Uint8Array | null;
  replaySourceTsMs: number;
  tamperSourceRaw: Uint8Array | null;
  rampStep: number;
  useTamperFlip: boolean;
  seqCounter: number;
}

export function buildAttackFrame(
  attackId: AttackId,
  ctx: AttackContext
): InjectedAttackFrame {
  const { protocol, ownship, rampStep } = ctx;
  const tsMs = ownship.tsMs + 50;

  if (attackId === "gps_step_jump") {
    const [sLat, sLon] = offsetLatLon(ownship.lat, ownship.lon, 900, 4102); // ~4.2 km displacement
    if (protocol === "gdl90") {
      const clean = encodeGdl90Target({
        msgId: GDL90_MSG_OWNSHIP,
        icao: 0xa5f312,
        latDeg: ownship.lat,
        lonDeg: ownship.lon,
        pressureAltFt: ownship.pressureAltFt,
        hVelKt: ownship.speedMps / 0.514444,
        vVelFpm: -720,
        trackDeg: ownship.headingDeg,
        callsign: "N482TX",
      });
      const raw = encodeGdl90Target({
        msgId: GDL90_MSG_OWNSHIP,
        icao: 0xa5f312,
        latDeg: sLat,
        lonDeg: sLon,
        pressureAltFt: ownship.pressureAltFt,
        hVelKt: ownship.speedMps / 0.514444,
        vVelFpm: -720,
        trackDeg: ownship.headingDeg,
        callsign: "N482TX",
      });
      return {
        attackId,
        label: "GPS Step-Jump Spoof",
        timestampMs: tsMs,
        protocol,
        raw,
        mutatedByteIndices: diffByteIndices(clean, raw),
        baselineDecoded: parseGdl90Frame(clean).decoded,
        note: "+4.2 km lateral displacement injected in 1 s window",
      };
    } else {
      const clean = encodeMavlinkGlobalPositionInt({
        timeBootMs: tsMs,
        latDeg: ownship.lat,
        lonDeg: ownship.lon,
        altM: ownship.altM,
        relAltM: ownship.altM - 198,
        vxMps: ownship.speedMps * Math.cos((ownship.headingDeg * Math.PI) / 180),
        vyMps: ownship.speedMps * Math.sin((ownship.headingDeg * Math.PI) / 180),
        vzMps: 0,
        headingDeg: ownship.headingDeg,
        seq: ctx.seqCounter & 0xff,
      });
      const raw = encodeMavlinkGlobalPositionInt({
        timeBootMs: tsMs,
        latDeg: sLat,
        lonDeg: sLon,
        altM: ownship.altM,
        relAltM: ownship.altM - 198,
        vxMps: ownship.speedMps * Math.cos((ownship.headingDeg * Math.PI) / 180),
        vyMps: ownship.speedMps * Math.sin((ownship.headingDeg * Math.PI) / 180),
        vzMps: 0,
        headingDeg: ownship.headingDeg,
        seq: ctx.seqCounter & 0xff,
      });
      return {
        attackId,
        label: "GPS Step-Jump Spoof",
        timestampMs: tsMs,
        protocol,
        raw,
        mutatedByteIndices: diffByteIndices(clean, raw),
        baselineDecoded: parseMavlinkFrame(clean).decoded,
        note: "+4.2 km displacement injected in MAVLink GLOBAL_POSITION_INT (#33)",
      };
    }
  }

  if (attackId === "phantom_intruder") {
    const hdgRad = (ownship.headingDeg * Math.PI) / 180;
    const aheadNorth = 400 * Math.cos(hdgRad);
    const aheadEast = 400 * Math.sin(hdgRad);
    const [pLat, pLon] = offsetLatLon(ownship.lat, ownship.lon, aheadNorth, aheadEast);
    const reciprocal = (ownship.headingDeg + 180) % 360;
    if (protocol === "gdl90") {
      const raw = encodeGdl90Target({
        msgId: GDL90_MSG_TRAFFIC,
        icao: 0xdead01,
        latDeg: pLat,
        lonDeg: pLon,
        pressureAltFt: ownship.pressureAltFt,
        hVelKt: 520,
        vVelFpm: 0,
        trackDeg: reciprocal,
        callsign: "GHOST99",
        alertStatus: 1,
      });
      const indices = Array.from({ length: 14 }, (_, i) => i + 5);
      return {
        attackId,
        label: "Phantom Collision Intruder",
        timestampMs: tsMs,
        protocol,
        raw,
        mutatedByteIndices: indices,
        baselineDecoded: null,
        note: "Forged 0x14 GHOST99 target 400 m ahead closing at 520 kt",
      };
    } else {
      const raw = encodeMavlinkAdsbVehicle({
        icao: 0xbad999,
        latDeg: pLat,
        lonDeg: pLon,
        altM: ownship.altM,
        headingDeg: reciprocal,
        hVelMps: 195,
        vVelMps: 0,
        callsign: "PHNTM1",
        seq: ctx.seqCounter & 0xff,
      });
      const indices = Array.from({ length: 16 }, (_, i) => i + 10);
      return {
        attackId,
        label: "Phantom Collision Intruder",
        timestampMs: tsMs,
        protocol,
        raw,
        mutatedByteIndices: indices,
        baselineDecoded: null,
        note: "Forged #246 PHNTM1 target 400 m ahead closing at 195 m/s",
      };
    }
  }

  if (attackId === "baro_meaconing") {
    // +2,800 ft GNSS ramp over 4 s vs flat barometric altitude
    const rampFt = 700 + Math.min(3, rampStep) * 700; // 700, 1400, 2100, 2800 ft
    if (protocol === "gdl90") {
      const clean = encodeGdl90GeoAlt(ownship.pressureAltFt + 85, false, 11);
      const raw = encodeGdl90GeoAlt(ownship.pressureAltFt + 85 + rampFt, false, 14);
      return {
        attackId,
        label: "Baro-GPS Altitude Meaconing",
        timestampMs: tsMs,
        protocol,
        raw,
        mutatedByteIndices: diffByteIndices(clean, raw),
        baselineDecoded: parseGdl90Frame(clean).decoded,
        note: `+${rampFt} ft GNSS geo-altitude ramp vs flat barometric altitude`,
      };
    } else {
      const rampM = rampFt * FT_TO_M;
      const clean = encodeMavlinkGlobalPositionInt({
        timeBootMs: tsMs,
        latDeg: ownship.lat,
        lonDeg: ownship.lon,
        altM: ownship.altM,
        relAltM: ownship.altM - 198,
        vxMps: ownship.speedMps * Math.cos((ownship.headingDeg * Math.PI) / 180),
        vyMps: ownship.speedMps * Math.sin((ownship.headingDeg * Math.PI) / 180),
        vzMps: 0,
        headingDeg: ownship.headingDeg,
        seq: ctx.seqCounter & 0xff,
      });
      const raw = encodeMavlinkGlobalPositionInt({
        timeBootMs: tsMs,
        latDeg: ownship.lat,
        lonDeg: ownship.lon,
        altM: ownship.altM + rampM,
        relAltM: ownship.altM - 198 + rampM,
        vxMps: ownship.speedMps * Math.cos((ownship.headingDeg * Math.PI) / 180),
        vyMps: ownship.speedMps * Math.sin((ownship.headingDeg * Math.PI) / 180),
        vzMps: 0,
        headingDeg: ownship.headingDeg,
        seq: ctx.seqCounter & 0xff,
      });
      return {
        attackId,
        label: "Baro-GPS Altitude Meaconing",
        timestampMs: tsMs,
        protocol,
        raw,
        mutatedByteIndices: diffByteIndices(clean, raw),
        baselineDecoded: parseMavlinkFrame(clean).decoded,
        note: `+${rampFt} ft (+${rampM.toFixed(0)} m) GNSS ramp vs flat #29 baro pressure`,
      };
    }
  }

  // replay_tamper
  if (ctx.useTamperFlip && ctx.tamperSourceRaw && ctx.tamperSourceRaw.length > 10) {
    const clean = ctx.tamperSourceRaw.slice();
    const tampered = clean.slice();
    const flipA = protocol === "gdl90" ? 6 : 11;
    const flipB = protocol === "gdl90" ? 7 : 12;
    tampered[flipA] ^= 0xff;
    tampered[flipB] ^= 0x5a;
    return {
      attackId,
      label: "CRC / Byte Tamper",
      timestampMs: tsMs,
      protocol,
      raw: tampered,
      mutatedByteIndices: [flipA, flipB, tampered.length - 3, tampered.length - 2],
      baselineDecoded:
        protocol === "gdl90"
          ? parseGdl90Frame(clean).decoded
          : parseMavlinkFrame(clean).decoded,
      note: `Flipped payload bytes [${flipA}, ${flipB}] without recomputing CRC-16`,
    };
  }

  const fallback =
    ctx.replaySourceRaw ??
    (protocol === "gdl90"
      ? encodeGdl90Heartbeat(51720)
      : encodeMavlinkGlobalPositionInt({
          timeBootMs: Math.max(0, tsMs - 30000),
          latDeg: ownship.lat,
          lonDeg: ownship.lon,
          altM: ownship.altM,
          relAltM: 120,
          vxMps: 20,
          vyMps: 0,
          vzMps: 0,
          headingDeg: ownship.headingDeg,
          seq: 1,
        }));

  return {
    attackId,
    label: "Frame Replay (t - 30 s)",
    timestampMs: tsMs,
    protocol,
    raw: fallback.slice(),
    mutatedByteIndices: protocol === "gdl90" ? [1, 2, 3, 4] : [4],
    baselineDecoded: null,
    note: `Re-injected captured frame originally recorded at t=${(ctx.replaySourceTsMs / 1000).toFixed(1)}s`,
  };
}

export function hexStringToBytes(hex: string): Uint8Array {
  return fromHex(hex);
}

export function getAttackDescriptor(id: AttackId, protocol: ProtocolKind): {
  title: string;
  subtitle: string;
  rule: string;
} {
  switch (id) {
    case "gps_step_jump":
      return {
        title: "GPS Step-Jump Spoof",
        subtitle: "4.2 km displacement in 1 s",
        rule: "NIS_KINEMATIC_VIOLATION",
      };
    case "phantom_intruder":
      return {
        title: "Phantom Collision Intruder",
        subtitle: protocol === "mavlink" ? "Forged #246 · 195 m/s" : "Forged 0x14 · 520 kt",
        rule: "TRACK_ENVELOPE_EXCEEDED",
      };
    case "baro_meaconing":
      return {
        title: "Baro-GPS Altitude Meaconing",
        subtitle: "+2,800 ft GNSS ramp vs baro",
        rule: "CROSS_SENSOR_ALT_DIVERGENCE",
      };
    case "replay_tamper":
      return {
        title: "Replay & CRC/Byte Tamper",
        subtitle: "t - 30 s frame / bit flip",
        rule: "SEQ_REPLAY / CRC16_MISMATCH",
      };
  }
}
