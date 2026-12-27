import {
  FIXTURE_MAGIC,
  FIXTURE_PROTO_GDL90,
  FIXTURE_PROTO_MAVLINK,
  FIXTURE_VERSION,
} from "./constants.ts";
import type { CaptureFile, CaptureRecord } from "./types.ts";

export function parseAglfCapture(buffer: ArrayBuffer | Uint8Array): CaptureFile {
  const bytes = buffer instanceof Uint8Array ? buffer : new Uint8Array(buffer);
  if (bytes.length < 8) {
    throw new Error(`AGLF capture too short: ${bytes.length} bytes`);
  }
  const magic = String.fromCharCode(bytes[0], bytes[1], bytes[2], bytes[3]);
  const version = bytes[4];
  const protoId = bytes[5];
  const dv = new DataView(bytes.buffer, bytes.byteOffset, bytes.byteLength);
  const flags = dv.getUint16(6, true);

  if (magic !== FIXTURE_MAGIC || version !== FIXTURE_VERSION) {
    throw new Error(`Invalid AGLF header: magic=${magic}, version=${version}`);
  }
  const protocol =
    protoId === FIXTURE_PROTO_GDL90
      ? "gdl90"
      : protoId === FIXTURE_PROTO_MAVLINK
        ? "mavlink"
        : null;
  if (!protocol) {
    throw new Error(`Unknown AGLF protocol id: ${protoId}`);
  }

  const records: CaptureRecord[] = [];
  let offset = 8;
  while (offset < bytes.length) {
    if (offset + 6 > bytes.length) {
      throw new Error(`Truncated record header at offset ${offset}`);
    }
    const timestampMs = dv.getUint32(offset, true);
    const frameLen = dv.getUint16(offset + 4, true);
    offset += 6;
    if (offset + frameLen > bytes.length) {
      throw new Error(`Truncated record payload at offset ${offset}`);
    }
    records.push({
      timestampMs,
      raw: bytes.slice(offset, offset + frameLen),
    });
    offset += frameLen;
  }
  return { protocol, flags, records };
}
