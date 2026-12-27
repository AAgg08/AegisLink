import fs from "node:fs";
import path from "node:path";
import { describe, expect, it } from "vitest";
import {
  TelemetryFirewall,
  altMToIsaPressureHpa,
  ecefDistance,
  encodeGdl90GeoAlt,
  encodeGdl90Heartbeat,
  encodeGdl90Target,
  encodeMavlinkScaledPressure,
  fromHex,
  gdl90Crc16,
  gdl90Stuff,
  geodeticToEcef,
  isaPressureToAltM,
  parseAglfCapture,
  parseGdl90Frame,
} from "./index.ts";
import { buildAttackFrame } from "../data/attacks.ts";

const FIXTURES_DIR = path.resolve(__dirname, "../../../shared/fixtures");

describe("AegisLink TypeScript verification engine", () => {
  it("round-trips GDL-90 byte stuffing and CRC-16-CCITT", () => {
    const body = Uint8Array.from([0x00, 0x81, 0x41, 0xdb, 0xd0, 0x08, 0x02]);
    const crc = gdl90Crc16(body);
    const wire = new Uint8Array(body.length + 2);
    wire.set(body, 0);
    wire[body.length] = crc & 0xff;
    wire[body.length + 1] = (crc >> 8) & 0xff;
    const stuffed = gdl90Stuff(wire);
    expect(stuffed.slice(1, -1).includes(0x7e)).toBe(false);
    const parsed = parseGdl90Frame(stuffed);
    expect(parsed.ok).toBe(true);
    expect(parsed.msgId).toBe(0x00);
  });

  it("computes WGS-84 ECEF distances and ISA pressure altitude accurately", () => {
    const a = geodeticToEcef(32.9875, -97.0403, 868.68);
    const b = geodeticToEcef(32.9875, -96.9953, 868.68);
    const dist = ecefDistance(a, b);
    expect(dist).toBeGreaterThan(4150);
    expect(dist).toBeLessThan(4250);
    for (const alt of [0, 200, 850, 3000]) {
      expect(Math.abs(isaPressureToAltM(altMToIsaPressureHpa(alt)) - alt)).toBeLessThan(0.01);
    }
  });

  it("passes 100% of synthetic DFW GDL-90 capture frames with zero false positives", () => {
    const bytes = fs.readFileSync(path.join(FIXTURES_DIR, "dfw_approach_gdl90.bin"));
    const cap = parseAglfCapture(bytes);
    const fw = new TelemetryFirewall();
    for (const rec of cap.records) {
      const v = fw.inspect(rec.raw, rec.timestampMs, cap.protocol);
      expect(v.verdict, `Frame ${v.frameIndex}: ${v.rule} ${v.reason}`).toBe("PASS");
    }
    expect(fw.totalQuarantined).toBe(0);
    expect(fw.totalDropped).toBe(0);
  });

  it("passes 100% of synthetic VTOL MAVLink capture frames with zero false positives", () => {
    const bytes = fs.readFileSync(path.join(FIXTURES_DIR, "vtol_patrol_mavlink.bin"));
    const cap = parseAglfCapture(bytes);
    const fw = new TelemetryFirewall();
    for (const rec of cap.records) {
      const v = fw.inspect(rec.raw, rec.timestampMs, cap.protocol);
      expect(v.verdict, `Frame ${v.frameIndex}: ${v.rule} ${v.reason}`).toBe("PASS");
    }
    expect(fw.totalQuarantined).toBe(0);
    expect(fw.totalDropped).toBe(0);
  });

  it("catches all 4 adversarial attack injectors on GDL-90", () => {
    const fw = new TelemetryFirewall();
    const lat = 32.98;
    const lon = -97.0403;
    let firstOwnshipRaw: Uint8Array | null = null;
    for (let i = 0; i < 6; i++) {
      const ts = i * 1000;
      fw.inspect(encodeGdl90Heartbeat(51720 + i), ts);
      const own = encodeGdl90Target({
        msgId: 0x0a,
        icao: 0xa5f312,
        latDeg: lat - i * 0.00065,
        lonDeg: lon,
        pressureAltFt: 2700 - i * 12,
        hVelKt: 140,
        vVelFpm: -720,
        trackDeg: 180,
        callsign: "N482TX",
      });
      if (!firstOwnshipRaw) firstOwnshipRaw = own;
      expect(fw.inspect(own, ts + 50).verdict).toBe("PASS");
      expect(fw.inspect(encodeGdl90GeoAlt(2785 - i * 12), ts + 100).verdict).toBe("PASS");
    }

    const baseCtx = {
      protocol: "gdl90" as const,
      ownship: {
        lat: lat - 5 * 0.00065,
        lon,
        altM: 800,
        pressureAltFt: 2640,
        headingDeg: 180,
        speedMps: 72,
        tsMs: 6000,
        seq: 10,
      },
      replaySourceRaw: firstOwnshipRaw,
      replaySourceTsMs: 50,
      tamperSourceRaw: firstOwnshipRaw,
      rampStep: 2,
      useTamperFlip: false,
      seqCounter: 11,
    };

    const jump = buildAttackFrame("gps_step_jump", baseCtx);
    expect(fw.inspect(jump.raw, jump.timestampMs).rule).toBe("NIS_KINEMATIC_VIOLATION");

    const phantom = buildAttackFrame("phantom_intruder", baseCtx);
    expect(fw.inspect(phantom.raw, phantom.timestampMs).rule).toBe("TRACK_ENVELOPE_EXCEEDED");

    const meacon = buildAttackFrame("baro_meaconing", baseCtx);
    expect(fw.inspect(meacon.raw, meacon.timestampMs).rule).toBe("CROSS_SENSOR_ALT_DIVERGENCE");

    const replay = buildAttackFrame("replay_tamper", baseCtx);
    expect(fw.inspect(replay.raw, replay.timestampMs).rule).toBe("SEQ_REPLAY_DETECTED");

    const tamper = buildAttackFrame("replay_tamper", { ...baseCtx, useTamperFlip: true });
    expect(fw.inspect(tamper.raw, tamper.timestampMs).rule).toBe("CRC16_MISMATCH");
  });

  it("enforces strict MAVLink v2 signing mode", () => {
    const fw = new TelemetryFirewall(null, true);
    const unsigned = encodeMavlinkScaledPressure({
      timeBootMs: 1000,
      pressAbsHpa: 978,
      pressDiffHpa: 4,
      temperatureC: 20,
      seq: 0,
      signed: false,
    });
    const signed = encodeMavlinkScaledPressure({
      timeBootMs: 1500,
      pressAbsHpa: 978,
      pressDiffHpa: 4,
      temperatureC: 20,
      seq: 1,
      signed: true,
    });
    expect(fw.inspect(unsigned, 1000).rule).toBe("UNSIGNED_MAVLINK_V2");
    expect(fw.inspect(signed, 1500).verdict).toBe("PASS");
  });

  it("survives 500 fuzzed malformed byte streams without throwing", () => {
    const fw = new TelemetryFirewall();
    let seed = 1337;
    const rand = () => {
      seed = (seed * 1664525 + 1013904223) >>> 0;
      return seed / 0x100000000;
    };
    for (let i = 0; i < 500; i++) {
      const len = Math.floor(rand() * 96);
      const buf = new Uint8Array(len);
      for (let j = 0; j < len; j++) buf[j] = Math.floor(rand() * 256);
      if (len > 0 && i % 3 === 0) buf[0] = 0x7e;
      if (len > 0 && i % 3 === 1) buf[0] = 0xfd;
      const v = fw.inspect(buf, i * 10);
      expect(["PASS", "QUARANTINE", "DROP"]).toContain(v.verdict);
    }
  });

  it("evaluates all shared parity vectors cleanly", () => {
    const rawJson = fs.readFileSync(path.join(FIXTURES_DIR, "parity_vectors.json"), "utf-8");
    const parity = JSON.parse(rawJson) as {
      streams: Array<{
        name: string;
        strictV2Signing: boolean;
        frames: Array<{
          label: string;
          timestampMs: number;
          protocolHint: "gdl90" | "mavlink" | null;
          hex: string;
        }>;
      }>;
    };
    const seenRules = new Set<string>();
    for (const stream of parity.streams) {
      const fw = new TelemetryFirewall(null, stream.strictV2Signing);
      for (const f of stream.frames) {
        const v = fw.inspect(fromHex(f.hex), f.timestampMs, f.protocolHint);
        seenRules.add(v.rule);
        if (f.label === "mav_valid_signed") {
          expect(v.verdict).toBe("PASS");
        }
      }
    }
    expect(seenRules.has("NIS_KINEMATIC_VIOLATION")).toBe(true);
    expect(seenRules.has("TRACK_ENVELOPE_EXCEEDED")).toBe(true);
    expect(seenRules.has("CROSS_SENSOR_ALT_DIVERGENCE")).toBe(true);
    expect(seenRules.has("SEQ_REPLAY_DETECTED")).toBe(true);
    expect(seenRules.has("CRC16_MISMATCH")).toBe(true);
    expect(seenRules.has("UNSIGNED_MAVLINK_V2")).toBe(true);
  });
});
