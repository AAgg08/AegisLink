import {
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
} from "./constants.ts";
import { gdl90Crc16, gdl90Stuff, gdl90Unstuff, mavlinkCrc16 } from "./crc.ts";

export interface ParseResult {
  ok: boolean;
  protocol: "gdl90" | "mavlink";
  msgId: number | null;
  msgName: string;
  rule: string;
  reason: string;
  corruptedByteIndices: number[];
  unsignedV2: boolean;
  payloadBytes: Uint8Array;
  decoded: Record<string, unknown> | null;
}

const textDecoder = new TextDecoder("ascii");
const textEncoder = new TextEncoder();

function roundTo(val: number, digits: number): number {
  const f = Math.pow(10, digits);
  return Math.round(val * f) / f;
}

function decodeS24Be(b0: number, b1: number, b2: number): number {
  let val = (b0 << 16) | (b1 << 8) | b2;
  if (val & 0x800000) val -= 0x1000000;
  return val;
}

function encodeS24Be(val: number): [number, number, number] {
  const v = Math.trunc(val) & 0xffffff;
  return [(v >> 16) & 0xff, (v >> 8) & 0xff, v & 0xff];
}

function decodeS12(val: number): number {
  return val & 0x800 ? val - 0x1000 : val;
}

function gdl90LatLonFromDeg(deg: number): number {
  return Math.round((deg * 8388608.0) / 180.0);
}

function gdl90DegFromRaw(raw: number): number {
  return raw * (180.0 / 8388608.0);
}

export function parseGdl90Frame(raw: Uint8Array): ParseResult {
  const { bytes: unstuffed, error, badIndices } = gdl90Unstuff(raw);
  if (error !== null || unstuffed === null) {
    return {
      ok: false,
      protocol: "gdl90",
      msgId: null,
      msgName: "UNKNOWN",
      rule: "BAD_FRAMING",
      reason: error ?? "Invalid GDL-90 framing",
      corruptedByteIndices: badIndices,
      unsignedV2: false,
      payloadBytes: new Uint8Array(0),
      decoded: null,
    };
  }

  const body = unstuffed.subarray(0, unstuffed.length - 2);
  const wireCrc = unstuffed[unstuffed.length - 2] | (unstuffed[unstuffed.length - 1] << 8);
  const calcCrc = gdl90Crc16(body);
  const msgId = body[0];
  const msgName =
    GDL90_MSG_NAMES[msgId] ?? `GDL90_0x${msgId.toString(16).toUpperCase().padStart(2, "0")}`;

  if (wireCrc !== calcCrc) {
    return {
      ok: false,
      protocol: "gdl90",
      msgId,
      msgName,
      rule: "CRC16_MISMATCH",
      reason: `GDL-90 CRC-16 mismatch: wire=0x${wireCrc.toString(16).toUpperCase().padStart(4, "0")} calc=0x${calcCrc.toString(16).toUpperCase().padStart(4, "0")}`,
      corruptedByteIndices: [Math.max(0, raw.length - 3), Math.max(0, raw.length - 2)],
      unsignedV2: false,
      payloadBytes: new Uint8Array(0),
      decoded: null,
    };
  }

  if (msgId === GDL90_MSG_HEARTBEAT) {
    if (body.length !== 7) {
      return {
        ok: false,
        protocol: "gdl90",
        msgId,
        msgName,
        rule: "MALFORMED_PAYLOAD",
        reason: `Heartbeat expected 7 bytes, got ${body.length}`,
        corruptedByteIndices: [],
        unsignedV2: false,
        payloadBytes: new Uint8Array(0),
        decoded: null,
      };
    }
    const status1 = body[1];
    const status2 = body[2];
    const tsRaw = ((status2 >> 7) << 16) | (body[4] << 8) | body[3];
    return {
      ok: true,
      protocol: "gdl90",
      msgId,
      msgName,
      rule: "",
      reason: "",
      corruptedByteIndices: [],
      unsignedV2: false,
      payloadBytes: body,
      decoded: {
        gpsPosValid: Boolean(status1 & 0x80),
        uatInitialized: Boolean(status1 & 0x01),
        timeOfDayS: tsRaw,
      },
    };
  }

  if (msgId === GDL90_MSG_OWNSHIP || msgId === GDL90_MSG_TRAFFIC) {
    if (body.length !== 28) {
      return {
        ok: false,
        protocol: "gdl90",
        msgId,
        msgName,
        rule: "MALFORMED_PAYLOAD",
        reason: `${msgName} expected 28 bytes, got ${body.length}`,
        corruptedByteIndices: [],
        unsignedV2: false,
        payloadBytes: new Uint8Array(0),
        decoded: null,
      };
    }
    const alertStatus = (body[1] >> 4) & 0x0f;
    const addrType = body[1] & 0x0f;
    const icao = (body[2] << 16) | (body[3] << 8) | body[4];
    const lat = gdl90DegFromRaw(decodeS24Be(body[5], body[6], body[7]));
    const lon = gdl90DegFromRaw(decodeS24Be(body[8], body[9], body[10]));
    const altRaw = (body[11] << 4) | (body[12] >> 4);
    const pressureAltFt = altRaw === 0xfff ? null : altRaw * 25 - 1000;
    const misc = body[12] & 0x0f;
    const nic = (body[13] >> 4) & 0x0f;
    const nacp = body[13] & 0x0f;
    const hVelRaw = (body[14] << 4) | (body[15] >> 4);
    const hVelKt = hVelRaw === 0xfff ? null : hVelRaw;
    const vVelRaw = ((body[15] & 0x0f) << 8) | body[16];
    const vVelFpm = vVelRaw === 0x800 ? null : decodeS12(vVelRaw) * 64;
    const trackDeg = body[17] * (360.0 / 256.0);
    const emitterCat = body[18];
    const callsign = textDecoder.decode(body.subarray(19, 27)).trim();
    const emergency = (body[27] >> 4) & 0x0f;
    return {
      ok: true,
      protocol: "gdl90",
      msgId,
      msgName,
      rule: "",
      reason: "",
      corruptedByteIndices: [],
      unsignedV2: false,
      payloadBytes: body,
      decoded: {
        alertStatus,
        addrType,
        icao: icao.toString(16).toUpperCase().padStart(6, "0"),
        icaoInt: icao,
        lat: roundTo(lat, 6),
        lon: roundTo(lon, 6),
        pressureAltFt,
        pressureAltM: pressureAltFt !== null ? roundTo(pressureAltFt * FT_TO_M, 3) : null,
        misc,
        nic,
        nacp,
        hVelKt,
        hVelMps: hVelKt !== null ? roundTo(hVelKt * KT_TO_MPS, 3) : null,
        vVelFpm,
        vVelMps: vVelFpm !== null ? roundTo(vVelFpm * FPM_TO_MPS, 3) : null,
        trackDeg: roundTo(trackDeg, 2),
        emitterCat,
        callsign,
        emergency,
      },
    };
  }

  if (msgId === GDL90_MSG_OWNSHIP_GEO_ALT) {
    if (body.length !== 5) {
      return {
        ok: false,
        protocol: "gdl90",
        msgId,
        msgName,
        rule: "MALFORMED_PAYLOAD",
        reason: `OWNSHIP_GEO_ALT expected 5 bytes, got ${body.length}`,
        corruptedByteIndices: [],
        unsignedV2: false,
        payloadBytes: new Uint8Array(0),
        decoded: null,
      };
    }
    const dv = new DataView(body.buffer, body.byteOffset, body.byteLength);
    const geoAltFt = dv.getInt16(1, false) * 5;
    const metrics = dv.getUint16(3, false);
    return {
      ok: true,
      protocol: "gdl90",
      msgId,
      msgName,
      rule: "",
      reason: "",
      corruptedByteIndices: [],
      unsignedV2: false,
      payloadBytes: body,
      decoded: {
        geoAltFt,
        geoAltM: roundTo(geoAltFt * FT_TO_M, 3),
        verticalWarning: Boolean(metrics & 0x8000),
        vfomM: metrics & 0x7fff,
      },
    };
  }

  return {
    ok: true,
    protocol: "gdl90",
    msgId,
    msgName,
    rule: "",
    reason: "",
    corruptedByteIndices: [],
    unsignedV2: false,
    payloadBytes: body,
    decoded: { rawPayloadLen: body.length - 1 },
  };
}

export function parseMavlinkFrame(raw: Uint8Array): ParseResult {
  if (raw.length === 0) {
    return {
      ok: false,
      protocol: "mavlink",
      msgId: null,
      msgName: "UNKNOWN",
      rule: "BAD_FRAMING",
      reason: "Empty MAVLink frame",
      corruptedByteIndices: [],
      unsignedV2: false,
      payloadBytes: new Uint8Array(0),
      decoded: null,
    };
  }

  const magic = raw[0];
  let version = 2;
  let headerLen = 10;
  let payLen = 0;
  let incompatFlags = 0;
  let seq = 0;
  let sysId = 0;
  let compId = 0;
  let msgId = 0;
  let expectedLen = 0;
  let unsignedV2 = false;

  if (magic === MAVLINK_V1_MAGIC) {
    version = 1;
    headerLen = 6;
    if (raw.length < headerLen + 2) {
      return {
        ok: false,
        protocol: "mavlink",
        msgId: null,
        msgName: "UNKNOWN",
        rule: "BAD_FRAMING",
        reason: "Truncated MAVLink v1 header",
        corruptedByteIndices: [0],
        unsignedV2: false,
        payloadBytes: new Uint8Array(0),
        decoded: null,
      };
    }
    payLen = raw[1];
    seq = raw[2];
    sysId = raw[3];
    compId = raw[4];
    msgId = raw[5];
    expectedLen = headerLen + payLen + 2;
  } else if (magic === MAVLINK_V2_MAGIC) {
    version = 2;
    headerLen = 10;
    if (raw.length < headerLen + 2) {
      return {
        ok: false,
        protocol: "mavlink",
        msgId: null,
        msgName: "UNKNOWN",
        rule: "BAD_FRAMING",
        reason: "Truncated MAVLink v2 header",
        corruptedByteIndices: [0],
        unsignedV2: false,
        payloadBytes: new Uint8Array(0),
        decoded: null,
      };
    }
    payLen = raw[1];
    incompatFlags = raw[2];
    seq = raw[4];
    sysId = raw[5];
    compId = raw[6];
    msgId = raw[7] | (raw[8] << 8) | (raw[9] << 16);
    const isSigned = Boolean(incompatFlags & MAVLINK_IFLAG_SIGNED);
    unsignedV2 = !isSigned;
    const sigLen = isSigned ? MAVLINK_SIGNATURE_LEN : 0;
    expectedLen = headerLen + payLen + 2 + sigLen;
  } else {
    return {
      ok: false,
      protocol: "mavlink",
      msgId: null,
      msgName: "UNKNOWN",
      rule: "BAD_FRAMING",
      reason: `Invalid MAVLink magic byte 0x${magic.toString(16).toUpperCase().padStart(2, "0")}`,
      corruptedByteIndices: [0],
      unsignedV2: false,
      payloadBytes: new Uint8Array(0),
      decoded: null,
    };
  }

  const msgName = MAVLINK_MSG_NAMES[msgId] ?? `MAVLINK_${msgId}`;

  if (raw.length !== expectedLen) {
    if (
      version === 2 &&
      (incompatFlags & MAVLINK_IFLAG_SIGNED) !== 0 &&
      raw.length === headerLen + payLen + 2
    ) {
      return {
        ok: false,
        protocol: "mavlink",
        msgId,
        msgName,
        rule: "TRUNCATED_SIGNATURE",
        reason: "MAVLINK_IFLAG_SIGNED set but 13-byte signature missing",
        corruptedByteIndices: [2],
        unsignedV2: false,
        payloadBytes: new Uint8Array(0),
        decoded: null,
      };
    }
    return {
      ok: false,
      protocol: "mavlink",
      msgId,
      msgName,
      rule: "MALFORMED_PAYLOAD",
      reason: `Expected ${expectedLen} bytes for MAVLink v${version} msg #${msgId}, got ${raw.length}`,
      corruptedByteIndices: [],
      unsignedV2,
      payloadBytes: new Uint8Array(0),
      decoded: null,
    };
  }

  const crcExtra = MAVLINK_CRC_EXTRA[msgId];
  if (crcExtra === undefined) {
    return {
      ok: false,
      protocol: "mavlink",
      msgId,
      msgName,
      rule: "UNKNOWN_MESSAGE_ID",
      reason: `No CRC_EXTRA registered for MAVLink message #${msgId}`,
      corruptedByteIndices: [],
      unsignedV2,
      payloadBytes: new Uint8Array(0),
      decoded: null,
    };
  }

  const crcOffset = headerLen + payLen;
  const wireCrc = raw[crcOffset] | (raw[crcOffset + 1] << 8);
  const calcCrc = mavlinkCrc16(raw.subarray(1, crcOffset), crcExtra);
  if (wireCrc !== calcCrc) {
    return {
      ok: false,
      protocol: "mavlink",
      msgId,
      msgName,
      rule: "CRC16_MISMATCH",
      reason: `MAVLink CRC-16/MCRF4XX mismatch: wire=0x${wireCrc.toString(16).toUpperCase().padStart(4, "0")} calc=0x${calcCrc.toString(16).toUpperCase().padStart(4, "0")}`,
      corruptedByteIndices: [crcOffset, crcOffset + 1],
      unsignedV2,
      payloadBytes: new Uint8Array(0),
      decoded: null,
    };
  }

  const rawPayload = raw.subarray(headerLen, crcOffset);
  const fullLen = MAVLINK_PAYLOAD_LEN[msgId];
  let payload: Uint8Array;
  if (version === 1) {
    if (rawPayload.length !== fullLen) {
      return {
        ok: false,
        protocol: "mavlink",
        msgId,
        msgName,
        rule: "MALFORMED_PAYLOAD",
        reason: `MAVLink v1 msg #${msgId} expected ${fullLen} bytes, got ${rawPayload.length}`,
        corruptedByteIndices: [],
        unsignedV2,
        payloadBytes: new Uint8Array(0),
        decoded: null,
      };
    }
    payload = rawPayload;
  } else {
    if (rawPayload.length > fullLen) {
      return {
        ok: false,
        protocol: "mavlink",
        msgId,
        msgName,
        rule: "MALFORMED_PAYLOAD",
        reason: `MAVLink v2 msg #${msgId} payload ${rawPayload.length} exceeds ${fullLen}`,
        corruptedByteIndices: [],
        unsignedV2,
        payloadBytes: new Uint8Array(0),
        decoded: null,
      };
    }
    payload = new Uint8Array(fullLen);
    payload.set(rawPayload, 0);
  }

  const dv = new DataView(payload.buffer, payload.byteOffset, payload.byteLength);
  const common = {
    mavVersion: version,
    seq,
    sysId,
    compId,
    signed: version === 2 ? !unsignedV2 : false,
  };

  if (msgId === MAVLINK_MSG_SCALED_PRESSURE) {
    return {
      ok: true,
      protocol: "mavlink",
      msgId,
      msgName,
      rule: "",
      reason: "",
      corruptedByteIndices: [],
      unsignedV2,
      payloadBytes: payload,
      decoded: {
        ...common,
        timeBootMs: dv.getUint32(0, true),
        pressAbsHpa: roundTo(dv.getFloat32(4, true), 4),
        pressDiffHpa: roundTo(dv.getFloat32(8, true), 4),
        temperatureC: roundTo(dv.getInt16(12, true) / 100.0, 2),
      },
    };
  }

  if (msgId === MAVLINK_MSG_GLOBAL_POSITION_INT) {
    const hdg = dv.getUint16(26, true);
    return {
      ok: true,
      protocol: "mavlink",
      msgId,
      msgName,
      rule: "",
      reason: "",
      corruptedByteIndices: [],
      unsignedV2,
      payloadBytes: payload,
      decoded: {
        ...common,
        timeBootMs: dv.getUint32(0, true),
        lat: roundTo(dv.getInt32(4, true) / 1e7, 7),
        lon: roundTo(dv.getInt32(8, true) / 1e7, 7),
        altM: roundTo(dv.getInt32(12, true) / 1000.0, 3),
        relativeAltM: roundTo(dv.getInt32(16, true) / 1000.0, 3),
        vxMps: roundTo(dv.getInt16(20, true) / 100.0, 2),
        vyMps: roundTo(dv.getInt16(22, true) / 100.0, 2),
        vzMps: roundTo(dv.getInt16(24, true) / 100.0, 2),
        headingDeg: hdg === 0xffff ? null : roundTo(hdg / 100.0, 2),
      },
    };
  }

  if (msgId === MAVLINK_MSG_ADSB_VEHICLE) {
    const icao = dv.getUint32(0, true);
    const csSlice = payload.subarray(27, 36);
    const nullIdx = csSlice.indexOf(0);
    const callsign = textDecoder
      .decode(nullIdx >= 0 ? csSlice.subarray(0, nullIdx) : csSlice)
      .trim();
    return {
      ok: true,
      protocol: "mavlink",
      msgId,
      msgName,
      rule: "",
      reason: "",
      corruptedByteIndices: [],
      unsignedV2,
      payloadBytes: payload,
      decoded: {
        ...common,
        icao: (icao & 0xffffff).toString(16).toUpperCase().padStart(6, "0"),
        icaoInt: icao,
        lat: roundTo(dv.getInt32(4, true) / 1e7, 7),
        lon: roundTo(dv.getInt32(8, true) / 1e7, 7),
        altM: roundTo(dv.getInt32(12, true) / 1000.0, 3),
        headingDeg: roundTo(dv.getUint16(16, true) / 100.0, 2),
        hVelMps: roundTo(dv.getUint16(18, true) / 100.0, 2),
        vVelMps: roundTo(dv.getInt16(20, true) / 100.0, 2),
        flags: dv.getUint16(22, true),
        squawk: dv.getUint16(24, true),
        altitudeType: payload[26],
        callsign,
        emitterType: payload[36],
        tslc: payload[37],
      },
    };
  }

  return {
    ok: false,
    protocol: "mavlink",
    msgId,
    msgName,
    rule: "UNKNOWN_MESSAGE_ID",
    reason: `Unsupported MAVLink message #${msgId}`,
    corruptedByteIndices: [],
    unsignedV2,
    payloadBytes: new Uint8Array(0),
    decoded: null,
  };
}

// --- Binary Encoders (used by live attack injectors & tests) ---

export function encodeGdl90Heartbeat(timeOfDayS: number, gpsPosValid = true): Uint8Array {
  const tod = timeOfDayS & 0x1ffff;
  const status1 = (gpsPosValid ? 0x80 : 0x00) | 0x01;
  const status2 = ((tod >> 16) & 0x01) << 7;
  const body = Uint8Array.from([
    GDL90_MSG_HEARTBEAT,
    status1,
    status2,
    tod & 0xff,
    (tod >> 8) & 0xff,
    0,
    0,
  ]);
  const crc = gdl90Crc16(body);
  const full = new Uint8Array(body.length + 2);
  full.set(body, 0);
  full[body.length] = crc & 0xff;
  full[body.length + 1] = (crc >> 8) & 0xff;
  return gdl90Stuff(full);
}

export function encodeGdl90Target(params: {
  msgId: number;
  icao: number;
  latDeg: number;
  lonDeg: number;
  pressureAltFt: number;
  hVelKt: number;
  vVelFpm: number;
  trackDeg: number;
  callsign: string;
  alertStatus?: number;
  addrType?: number;
  emitterCat?: number;
  nic?: number;
  nacp?: number;
  misc?: number;
}): Uint8Array {
  const [lat0, lat1, lat2] = encodeS24Be(gdl90LatLonFromDeg(params.latDeg));
  const [lon0, lon1, lon2] = encodeS24Be(gdl90LatLonFromDeg(params.lonDeg));
  const altEnc = Math.max(0, Math.min(0xffe, Math.round((params.pressureAltFt + 1000.0) / 25.0)));
  const hVelEnc = Math.max(0, Math.min(0xffe, Math.round(params.hVelKt)));
  const vVelUnits = Math.max(-2047, Math.min(2047, Math.round(params.vVelFpm / 64.0))) & 0xfff;
  const trkEnc = Math.round((((params.trackDeg % 360.0) + 360.0) % 360.0) * 256.0 / 360.0) & 0xff;
  const csBytes = textEncoder.encode(params.callsign.toUpperCase().slice(0, 8).padEnd(8, " "));
  const body = new Uint8Array(28);
  body[0] = params.msgId & 0xff;
  body[1] = (((params.alertStatus ?? 0) & 0x0f) << 4) | ((params.addrType ?? 0) & 0x0f);
  body[2] = (params.icao >> 16) & 0xff;
  body[3] = (params.icao >> 8) & 0xff;
  body[4] = params.icao & 0xff;
  body[5] = lat0;
  body[6] = lat1;
  body[7] = lat2;
  body[8] = lon0;
  body[9] = lon1;
  body[10] = lon2;
  body[11] = (altEnc >> 4) & 0xff;
  body[12] = ((altEnc & 0x0f) << 4) | ((params.misc ?? 0x09) & 0x0f);
  body[13] = (((params.nic ?? 8) & 0x0f) << 4) | ((params.nacp ?? 9) & 0x0f);
  body[14] = (hVelEnc >> 4) & 0xff;
  body[15] = ((hVelEnc & 0x0f) << 4) | ((vVelUnits >> 8) & 0x0f);
  body[16] = vVelUnits & 0xff;
  body[17] = trkEnc;
  body[18] = (params.emitterCat ?? 1) & 0xff;
  body.set(csBytes.subarray(0, 8), 19);
  body[27] = 0x00;

  const crc = gdl90Crc16(body);
  const full = new Uint8Array(30);
  full.set(body, 0);
  full[28] = crc & 0xff;
  full[29] = (crc >> 8) & 0xff;
  return gdl90Stuff(full);
}

export function encodeGdl90GeoAlt(
  geoAltFt: number,
  verticalWarning = false,
  vfomM = 12
): Uint8Array {
  const altEnc = Math.max(-32768, Math.min(32767, Math.round(geoAltFt / 5.0)));
  const metrics = (verticalWarning ? 0x8000 : 0) | (vfomM & 0x7fff);
  const body = new Uint8Array(5);
  body[0] = GDL90_MSG_OWNSHIP_GEO_ALT;
  const dv = new DataView(body.buffer);
  dv.setInt16(1, altEnc, false);
  dv.setUint16(3, metrics, false);
  const crc = gdl90Crc16(body);
  const full = new Uint8Array(7);
  full.set(body, 0);
  full[5] = crc & 0xff;
  full[6] = (crc >> 8) & 0xff;
  return gdl90Stuff(full);
}

function encodeMavlinkRaw(
  msgId: number,
  payload: Uint8Array,
  seq: number,
  sysId = 1,
  compId = 1,
  version: 1 | 2 = 2,
  signed = false
): Uint8Array {
  let header: Uint8Array;
  let bodyPayload: Uint8Array;
  let sigLen = 0;

  if (version === 1) {
    header = Uint8Array.from([
      MAVLINK_V1_MAGIC,
      payload.length,
      seq & 0xff,
      sysId & 0xff,
      compId & 0xff,
      msgId & 0xff,
    ]);
    bodyPayload = payload;
  } else {
    let end = payload.length;
    while (end > 1 && payload[end - 1] === 0) end--;
    bodyPayload = payload.subarray(0, end);
    header = Uint8Array.from([
      MAVLINK_V2_MAGIC,
      bodyPayload.length,
      signed ? MAVLINK_IFLAG_SIGNED : 0,
      0,
      seq & 0xff,
      sysId & 0xff,
      compId & 0xff,
      msgId & 0xff,
      (msgId >> 8) & 0xff,
      (msgId >> 16) & 0xff,
    ]);
    sigLen = signed ? MAVLINK_SIGNATURE_LEN : 0;
  }

  const crcInput = new Uint8Array(header.length - 1 + bodyPayload.length);
  crcInput.set(header.subarray(1), 0);
  crcInput.set(bodyPayload, header.length - 1);
  const crc = mavlinkCrc16(crcInput, MAVLINK_CRC_EXTRA[msgId]);

  const out = new Uint8Array(header.length + bodyPayload.length + 2 + sigLen);
  out.set(header, 0);
  out.set(bodyPayload, header.length);
  const crcPos = header.length + bodyPayload.length;
  out[crcPos] = crc & 0xff;
  out[crcPos + 1] = (crc >> 8) & 0xff;
  if (signed) {
    out[crcPos + 2] = 0x01;
    out.set([0xaa, 0xbb, 0xcc, 0xdd, 0xee, 0xff], crcPos + 9);
  }
  return out;
}

export function encodeMavlinkGlobalPositionInt(params: {
  timeBootMs: number;
  latDeg: number;
  lonDeg: number;
  altM: number;
  relAltM: number;
  vxMps: number;
  vyMps: number;
  vzMps: number;
  headingDeg: number;
  seq: number;
  sysId?: number;
  compId?: number;
  version?: 1 | 2;
  signed?: boolean;
}): Uint8Array {
  const payload = new Uint8Array(28);
  const dv = new DataView(payload.buffer);
  dv.setUint32(0, Math.trunc(params.timeBootMs), true);
  dv.setInt32(4, Math.round(params.latDeg * 1e7), true);
  dv.setInt32(8, Math.round(params.lonDeg * 1e7), true);
  dv.setInt32(12, Math.round(params.altM * 1000.0), true);
  dv.setInt32(16, Math.round(params.relAltM * 1000.0), true);
  dv.setInt16(20, Math.round(params.vxMps * 100.0), true);
  dv.setInt16(22, Math.round(params.vyMps * 100.0), true);
  dv.setInt16(24, Math.round(params.vzMps * 100.0), true);
  dv.setUint16(26, Math.round((((params.headingDeg % 360.0) + 360.0) % 360.0) * 100.0), true);
  return encodeMavlinkRaw(
    MAVLINK_MSG_GLOBAL_POSITION_INT,
    payload,
    params.seq,
    params.sysId ?? 1,
    params.compId ?? 1,
    params.version ?? 2,
    params.signed ?? false
  );
}

export function encodeMavlinkScaledPressure(params: {
  timeBootMs: number;
  pressAbsHpa: number;
  pressDiffHpa: number;
  temperatureC: number;
  seq: number;
  sysId?: number;
  compId?: number;
  version?: 1 | 2;
  signed?: boolean;
}): Uint8Array {
  const payload = new Uint8Array(14);
  const dv = new DataView(payload.buffer);
  dv.setUint32(0, Math.trunc(params.timeBootMs), true);
  dv.setFloat32(4, params.pressAbsHpa, true);
  dv.setFloat32(8, params.pressDiffHpa, true);
  dv.setInt16(12, Math.round(params.temperatureC * 100.0), true);
  return encodeMavlinkRaw(
    MAVLINK_MSG_SCALED_PRESSURE,
    payload,
    params.seq,
    params.sysId ?? 1,
    params.compId ?? 1,
    params.version ?? 2,
    params.signed ?? false
  );
}

export function encodeMavlinkAdsbVehicle(params: {
  icao: number;
  latDeg: number;
  lonDeg: number;
  altM: number;
  headingDeg: number;
  hVelMps: number;
  vVelMps: number;
  callsign: string;
  seq: number;
  sysId?: number;
  compId?: number;
  flags?: number;
  squawk?: number;
  altType?: number;
  emitterType?: number;
  tslc?: number;
  version?: 1 | 2;
  signed?: boolean;
}): Uint8Array {
  const payload = new Uint8Array(38);
  const dv = new DataView(payload.buffer);
  dv.setUint32(0, params.icao, true);
  dv.setInt32(4, Math.round(params.latDeg * 1e7), true);
  dv.setInt32(8, Math.round(params.lonDeg * 1e7), true);
  dv.setInt32(12, Math.round(params.altM * 1000.0), true);
  dv.setUint16(16, Math.round((((params.headingDeg % 360.0) + 360.0) % 360.0) * 100.0), true);
  dv.setUint16(18, Math.round(params.hVelMps * 100.0), true);
  dv.setInt16(20, Math.round(params.vVelMps * 100.0), true);
  dv.setUint16(22, params.flags ?? 0x001f, true);
  dv.setUint16(24, params.squawk ?? 0x1200, true);
  payload[26] = params.altType ?? 0;
  const cs = textEncoder.encode(params.callsign.toUpperCase().slice(0, 9));
  payload.set(cs, 27);
  payload[36] = params.emitterType ?? 14;
  payload[37] = params.tslc ?? 1;
  return encodeMavlinkRaw(
    MAVLINK_MSG_ADSB_VEHICLE,
    payload,
    params.seq,
    params.sysId ?? 1,
    params.compId ?? 1,
    params.version ?? 2,
    params.signed ?? false
  );
}
