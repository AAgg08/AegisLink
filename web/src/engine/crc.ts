import { GDL90_ESCAPE, GDL90_ESCAPE_XOR, GDL90_FLAG } from "./constants.ts";

function buildGdl90CrcTable(): Uint16Array {
  const table = new Uint16Array(256);
  for (let i = 0; i < 256; i++) {
    let crc = (i << 8) & 0xffff;
    for (let bit = 0; bit < 8; bit++) {
      if (crc & 0x8000) {
        crc = ((crc << 1) ^ 0x1021) & 0xffff;
      } else {
        crc = (crc << 1) & 0xffff;
      }
    }
    table[i] = crc;
  }
  return table;
}

export const GDL90_CRC_TABLE = buildGdl90CrcTable();

export function gdl90Crc16(data: Uint8Array): number {
  let crc = 0;
  for (let i = 0; i < data.length; i++) {
    crc = (GDL90_CRC_TABLE[(crc >> 8) & 0xff] ^ ((crc << 8) & 0xffff) ^ data[i]) & 0xffff;
  }
  return crc;
}

export function gdl90Stuff(payloadWithCrc: Uint8Array): Uint8Array {
  const out: number[] = [GDL90_FLAG];
  for (let i = 0; i < payloadWithCrc.length; i++) {
    const b = payloadWithCrc[i];
    if (b === GDL90_FLAG || b === GDL90_ESCAPE) {
      out.push(GDL90_ESCAPE, b ^ GDL90_ESCAPE_XOR);
    } else {
      out.push(b);
    }
  }
  out.push(GDL90_FLAG);
  return Uint8Array.from(out);
}

export interface UnstuffResult {
  bytes: Uint8Array | null;
  error: string | null;
  badIndices: number[];
}

export function gdl90Unstuff(raw: Uint8Array): UnstuffResult {
  if (raw.length < 4) {
    return {
      bytes: null,
      error: "GDL-90 frame shorter than 4 bytes",
      badIndices: raw.length > 0 ? [0] : [],
    };
  }
  if (raw[0] !== GDL90_FLAG || raw[raw.length - 1] !== GDL90_FLAG) {
    const bad: number[] = [];
    if (raw[0] !== GDL90_FLAG) bad.push(0);
    if (raw[raw.length - 1] !== GDL90_FLAG) bad.push(raw.length - 1);
    return { bytes: null, error: "Missing 0x7E start/end framing flags", badIndices: bad };
  }

  const innerLen = raw.length - 2;
  const out: number[] = [];
  let i = 0;
  while (i < innerLen) {
    const b = raw[1 + i];
    if (b === GDL90_FLAG) {
      return {
        bytes: null,
        error: "Unexpected 0x7E flag byte inside frame body",
        badIndices: [i + 1],
      };
    }
    if (b === GDL90_ESCAPE) {
      if (i + 1 >= innerLen) {
        return {
          bytes: null,
          error: "Dangling 0x7D escape byte at end of frame",
          badIndices: [i + 1],
        };
      }
      const escaped = raw[1 + i + 1];
      if (escaped !== 0x5e && escaped !== 0x5d) {
        return {
          bytes: null,
          error: `Invalid escape sequence 0x7D 0x${escaped.toString(16).toUpperCase().padStart(2, "0")}`,
          badIndices: [i + 1, i + 2],
        };
      }
      out.push(escaped ^ GDL90_ESCAPE_XOR);
      i += 2;
    } else {
      out.push(b);
      i += 1;
    }
  }
  if (out.length < 3) {
    return {
      bytes: null,
      error: "Unstuffed GDL-90 payload shorter than msg_id + 2-byte CRC",
      badIndices: [],
    };
  }
  return { bytes: Uint8Array.from(out), error: null, badIndices: [] };
}

export function mavlinkCrcAccumulate(byte: number, crc: number): number {
  let tmp = (byte ^ (crc & 0xff)) & 0xff;
  tmp = (tmp ^ ((tmp << 4) & 0xff)) & 0xff;
  return ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xffff;
}

export function mavlinkCrc16(data: Uint8Array, crcExtra: number): number {
  let crc = 0xffff;
  for (let i = 0; i < data.length; i++) {
    crc = mavlinkCrcAccumulate(data[i], crc);
  }
  return mavlinkCrcAccumulate(crcExtra & 0xff, crc);
}

export function fnv1a32(data: Uint8Array): number {
  let h = 0x811c9dc5;
  for (let i = 0; i < data.length; i++) {
    h ^= data[i];
    h = Math.imul(h, 0x01000193) >>> 0;
  }
  return h >>> 0;
}

export function toHex(data: Uint8Array): string {
  const parts = new Array<string>(data.length);
  for (let i = 0; i < data.length; i++) {
    parts[i] = data[i].toString(16).toUpperCase().padStart(2, "0");
  }
  return parts.join(" ");
}

export function fromHex(hex: string): Uint8Array {
  const clean = hex.replace(/\s+/g, "");
  const out = new Uint8Array(clean.length / 2);
  for (let i = 0; i < out.length; i++) {
    out[i] = parseInt(clean.slice(i * 2, i * 2 + 2), 16);
  }
  return out;
}
