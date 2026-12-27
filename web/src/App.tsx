import React, { useCallback, useEffect, useMemo, useRef, useState } from "react";
import {
  FT_TO_M,
  GDL90_MSG_OWNSHIP,
  GDL90_MSG_OWNSHIP_GEO_ALT,
  GDL90_MSG_TRAFFIC,
  KT_TO_MPS,
  MAVLINK_MSG_ADSB_VEHICLE,
  MAVLINK_MSG_GLOBAL_POSITION_INT,
  MAVLINK_MSG_SCALED_PRESSURE,
  TelemetryFirewall,
  isaPressureToAltM,
  parseAglfCapture,
  parseGdl90Frame,
  parseMavlinkFrame,
  type CaptureFile,
  type Verdict,
} from "./engine/index.ts";
import {
  buildAttackFrame,
  getAttackDescriptor,
  type AttackId,
} from "./data/attacks.ts";
import {
  SplitRadarCanvas,
  type QuarantinedMarker,
  type RadarSceneState,
  type TrackPoint,
  type TrafficTrack,
} from "./components/SplitRadarCanvas.tsx";
import type { NisSample } from "./components/NisSparkline.tsx";
import {
  InspectorPanel,
  type InspectedEntry,
} from "./components/InspectorPanel.tsx";

type WorkbenchMode = "gdl90" | "mavlink" | "live";

const ATTACK_IDS: AttackId[] = [
  "gps_step_jump",
  "phantom_intruder",
  "baro_meaconing",
  "replay_tamper",
];

function defaultCenter(proto: "gdl90" | "mavlink") {
  return proto === "gdl90"
    ? { lat: 32.952, lon: -97.032, spanKm: 11.5 }
    : { lat: 33.147, lon: -97.13, spanKm: 3.1 };
}

function makeEmptyScene(proto: "gdl90" | "mavlink"): RadarSceneState {
  const c = defaultCenter(proto);
  return {
    protocol: proto,
    centerLat: c.lat,
    centerLon: c.lon,
    spanKm: c.spanKm,
    ownshipTrail: [],
    ownshipCurrent: null,
    traffic: [],
    quarantined: [],
    baroAltFt: null,
    gnssAltFt: null,
    hasTrafficAlert: false,
    hasAltAlert: false,
    nisSamples: [],
    nisGate: 21.108,
  };
}

interface EngineBuffers {
  fw: TelemetryFirewall;
  rawScene: RadarSceneState;
  protScene: RadarSceneState;
  rawTraffic: Map<string, TrafficTrack>;
  protTraffic: Map<string, TrafficTrack>;
  entries: InspectedEntry[];
  allVerdicts: Verdict[];
  nextEntryId: number;
  lastOwnshipRaw: Uint8Array | null;
  replaySourceRaw: Uint8Array | null;
  replaySourceTsMs: number;
  lastCursorTsMs: number;
  lastLat: number;
  lastLon: number;
  lastAltM: number;
  lastBaroFt: number;
  lastHeadingDeg: number;
  lastSpeedMps: number;
  lastSeq: number;
  latencySum: number;
  latencyCount: number;
  lastNis: number;
}

function initBuffers(proto: "gdl90" | "mavlink", strictV2Signing: boolean): EngineBuffers {
  return {
    fw: new TelemetryFirewall(null, strictV2Signing),
    rawScene: makeEmptyScene(proto),
    protScene: makeEmptyScene(proto),
    rawTraffic: new Map(),
    protTraffic: new Map(),
    entries: [],
    allVerdicts: [],
    nextEntryId: 1,
    lastOwnshipRaw: null,
    replaySourceRaw: null,
    replaySourceTsMs: 0,
    lastCursorTsMs: 0,
    lastLat: proto === "gdl90" ? 32.9875 : 33.1493,
    lastLon: proto === "gdl90" ? -97.0403 : -97.13,
    lastAltM: proto === "gdl90" ? 868 : 320,
    lastBaroFt: proto === "gdl90" ? 2850 : 1050,
    lastHeadingDeg: proto === "gdl90" ? 180 : 90,
    lastSpeedMps: proto === "gdl90" ? 74 : 28,
    lastSeq: 10,
    latencySum: 0,
    latencyCount: 0,
    lastNis: 0,
  };
}

function applyFrameToRadar(
  buf: EngineBuffers,
  raw: Uint8Array,
  tsMs: number,
  proto: "gdl90" | "mavlink",
  attackMeta?: {
    mutatedByteIndices: number[];
    baselineDecoded: Record<string, unknown> | null;
    note: string;
    attackId: AttackId;
  }
): { entry: InspectedEntry; verdict: Verdict } {
  // Raw unguarded path (no firewall!)
  const rawParsed =
    proto === "gdl90" ? parseGdl90Frame(raw) : parseMavlinkFrame(raw);
  const verdict = buf.fw.inspect(raw, tsMs, proto);

  if (rawParsed.ok && rawParsed.decoded) {
    const d = rawParsed.decoded;
    if (proto === "gdl90") {
      if (rawParsed.msgId === GDL90_MSG_OWNSHIP) {
        const pt: TrackPoint = {
          lat: d.lat as number,
          lon: d.lon as number,
          altFt: (d.pressureAltFt as number) ?? buf.rawScene.baroAltFt ?? 0,
          headingDeg: d.trackDeg as number,
          speedKt: (d.hVelKt as number) ?? 0,
          tsMs,
        };
        buf.rawScene.ownshipCurrent = pt;
        buf.rawScene.ownshipTrail = [...buf.rawScene.ownshipTrail.slice(-79), pt];
        if (d.pressureAltFt !== null) {
          buf.rawScene.baroAltFt = d.pressureAltFt as number;
        }
        if (!attackMeta) {
          buf.lastOwnshipRaw = raw.slice();
          if (!buf.replaySourceRaw) {
            buf.replaySourceRaw = raw.slice();
            buf.replaySourceTsMs = tsMs;
          }
        }
      } else if (rawParsed.msgId === GDL90_MSG_OWNSHIP_GEO_ALT) {
        const gFt = d.geoAltFt as number;
        buf.rawScene.gnssAltFt = gFt;
        if (
          buf.rawScene.baroAltFt !== null &&
          Math.abs(gFt - buf.rawScene.baroAltFt) > 492
        ) {
          buf.rawScene.hasAltAlert = true;
        } else {
          buf.rawScene.hasAltAlert = false;
        }
      } else if (rawParsed.msgId === GDL90_MSG_TRAFFIC) {
        const icao = String(d.icao);
        const speedKt = (d.hVelKt as number) ?? 0;
        const isAlert = Boolean(attackMeta?.attackId === "phantom_intruder") || speedKt > 360;
        buf.rawTraffic.set(icao, {
          icao,
          callsign: String(d.callsign || icao),
          lat: d.lat as number,
          lon: d.lon as number,
          altFt: (d.pressureAltFt as number) ?? 0,
          headingDeg: d.trackDeg as number,
          speedKt,
          alert: isAlert,
        });
        buf.rawScene.traffic = Array.from(buf.rawTraffic.values());
        buf.rawScene.hasTrafficAlert = buf.rawScene.traffic.some((t) => t.alert);
      }
    } else {
      if (rawParsed.msgId === MAVLINK_MSG_SCALED_PRESSURE) {
        const bAltFt = isaPressureToAltM(d.pressAbsHpa as number) / FT_TO_M;
        buf.rawScene.baroAltFt = bAltFt;
      } else if (rawParsed.msgId === MAVLINK_MSG_GLOBAL_POSITION_INT) {
        const altFt = (d.altM as number) / FT_TO_M;
        const spdMps = Math.hypot(d.vxMps as number, d.vyMps as number);
        const pt: TrackPoint = {
          lat: d.lat as number,
          lon: d.lon as number,
          altFt,
          headingDeg: (d.headingDeg as number) ?? 0,
          speedKt: spdMps / KT_TO_MPS,
          tsMs,
        };
        buf.rawScene.ownshipCurrent = pt;
        buf.rawScene.ownshipTrail = [...buf.rawScene.ownshipTrail.slice(-99), pt];
        buf.rawScene.gnssAltFt = altFt;
        if (
          buf.rawScene.baroAltFt !== null &&
          Math.abs(altFt - buf.rawScene.baroAltFt) > 492
        ) {
          buf.rawScene.hasAltAlert = true;
        } else {
          buf.rawScene.hasAltAlert = false;
        }
        if (!attackMeta) {
          buf.lastOwnshipRaw = raw.slice();
          if (!buf.replaySourceRaw) {
            buf.replaySourceRaw = raw.slice();
            buf.replaySourceTsMs = tsMs;
          }
          buf.lastSeq = (d.seq as number) + 1;
        }
      } else if (rawParsed.msgId === MAVLINK_MSG_ADSB_VEHICLE) {
        const icao = String(d.icao);
        const spdMps = d.hVelMps as number;
        const isAlert = Boolean(attackMeta?.attackId === "phantom_intruder") || spdMps > 90;
        buf.rawTraffic.set(icao, {
          icao,
          callsign: String(d.callsign || icao),
          lat: d.lat as number,
          lon: d.lon as number,
          altFt: (d.altM as number) / FT_TO_M,
          headingDeg: d.headingDeg as number,
          speedKt: spdMps / KT_TO_MPS,
          alert: isAlert,
        });
        buf.rawScene.traffic = Array.from(buf.rawTraffic.values());
        buf.rawScene.hasTrafficAlert = buf.rawScene.traffic.some((t) => t.alert);
      }
    }
  }

  // Protected path (ONLY update track on PASS verdicts!)
  const d = verdict.decoded;
  if (verdict.verdict === "PASS") {
    buf.lastCursorTsMs = Math.max(buf.lastCursorTsMs, tsMs);
    if (proto === "gdl90") {
      if (verdict.msgId === GDL90_MSG_OWNSHIP) {
        const pt: TrackPoint = {
          lat: d.lat as number,
          lon: d.lon as number,
          altFt: (d.pressureAltFt as number) ?? buf.protScene.baroAltFt ?? 0,
          headingDeg: d.trackDeg as number,
          speedKt: (d.hVelKt as number) ?? 0,
          tsMs,
        };
        buf.protScene.ownshipCurrent = pt;
        buf.protScene.ownshipTrail = [...buf.protScene.ownshipTrail.slice(-79), pt];
        if (d.pressureAltFt !== null) {
          buf.protScene.baroAltFt = d.pressureAltFt as number;
          buf.lastBaroFt = d.pressureAltFt as number;
        }
        buf.lastLat = pt.lat;
        buf.lastLon = pt.lon;
        buf.lastAltM = pt.altFt * FT_TO_M;
        buf.lastHeadingDeg = pt.headingDeg;
        buf.lastSpeedMps = pt.speedKt * KT_TO_MPS;
      } else if (verdict.msgId === GDL90_MSG_OWNSHIP_GEO_ALT) {
        buf.protScene.gnssAltFt = d.geoAltFt as number;
      } else if (verdict.msgId === GDL90_MSG_TRAFFIC) {
        const icao = String(d.icao);
        buf.protTraffic.set(icao, {
          icao,
          callsign: String(d.callsign || icao),
          lat: d.lat as number,
          lon: d.lon as number,
          altFt: (d.pressureAltFt as number) ?? 0,
          headingDeg: d.trackDeg as number,
          speedKt: (d.hVelKt as number) ?? 0,
        });
        buf.protScene.traffic = Array.from(buf.protTraffic.values());
      }
    } else {
      if (verdict.msgId === MAVLINK_MSG_SCALED_PRESSURE) {
        const bAltFt = isaPressureToAltM(d.pressAbsHpa as number) / FT_TO_M;
        buf.protScene.baroAltFt = bAltFt;
        buf.lastBaroFt = bAltFt;
      } else if (verdict.msgId === MAVLINK_MSG_GLOBAL_POSITION_INT) {
        const altFt = (d.altM as number) / FT_TO_M;
        const spdMps = Math.hypot(d.vxMps as number, d.vyMps as number);
        const pt: TrackPoint = {
          lat: d.lat as number,
          lon: d.lon as number,
          altFt,
          headingDeg: (d.headingDeg as number) ?? 0,
          speedKt: spdMps / KT_TO_MPS,
          tsMs,
        };
        buf.protScene.ownshipCurrent = pt;
        buf.protScene.ownshipTrail = [...buf.protScene.ownshipTrail.slice(-99), pt];
        buf.protScene.gnssAltFt = altFt;
        buf.lastLat = pt.lat;
        buf.lastLon = pt.lon;
        buf.lastAltM = d.altM as number;
        buf.lastHeadingDeg = pt.headingDeg;
        buf.lastSpeedMps = spdMps;
        buf.lastCursorTsMs = Math.max(buf.lastCursorTsMs, tsMs);
      } else if (verdict.msgId === MAVLINK_MSG_ADSB_VEHICLE) {
        const icao = String(d.icao);
        buf.protTraffic.set(icao, {
          icao,
          callsign: String(d.callsign || icao),
          lat: d.lat as number,
          lon: d.lon as number,
          altFt: (d.altM as number) / FT_TO_M,
          headingDeg: d.headingDeg as number,
          speedKt: (d.hVelMps as number) / KT_TO_MPS,
        });
        buf.protScene.traffic = Array.from(buf.protTraffic.values());
      }
    }
  } else {
    // Quarantined or Dropped — plot dashed crimson marker on protected scope
    const lat =
      typeof d.lat === "number"
        ? d.lat
        : buf.protScene.ownshipCurrent?.lat ?? buf.lastLat;
    const lon =
      typeof d.lon === "number"
        ? d.lon
        : buf.protScene.ownshipCurrent?.lon ?? buf.lastLon;
    const qm: QuarantinedMarker = {
      id: buf.nextEntryId,
      lat,
      lon,
      rule: verdict.rule,
      label: attackMeta?.attackId ?? verdict.rule,
      tsMs,
    };
    buf.protScene.quarantined = [...buf.protScene.quarantined.slice(-5), qm];
  }

  // Update NIS sparkline
  if (verdict.nis !== null) {
    buf.lastNis = verdict.nis;
    const sample: NisSample = {
      nis: verdict.nis,
      blocked: verdict.verdict !== "PASS",
    };
    buf.protScene.nisSamples = [...buf.protScene.nisSamples.slice(-47), sample];
  }

  buf.latencySum += verdict.latencyMs;
  buf.latencyCount += 1;

  const entry: InspectedEntry = {
    id: buf.nextEntryId++,
    verdict,
    mutatedByteIndices: attackMeta?.mutatedByteIndices ?? [],
    baselineDecoded: attackMeta?.baselineDecoded ?? null,
    note: attackMeta?.note,
  };
  buf.entries = [entry, ...buf.entries.slice(0, 79)];
  buf.allVerdicts.push(verdict);
  if (buf.allVerdicts.length > 2000) buf.allVerdicts.shift();

  return { entry, verdict };
}

export const App: React.FC = () => {
  const [mode, setMode] = useState<WorkbenchMode>("gdl90");
  const [playing, setPlaying] = useState(true);
  const [speed, setSpeed] = useState(1);
  const [strictV2Signing, setStrictV2Signing] = useState(false);
  const [capture, setCapture] = useState<CaptureFile | null>(null);
  const [cursorIdx, setCursorIdx] = useState(0);
  const [selectedEntryId, setSelectedEntryId] = useState<number | null>(null);
  const [activeAttack, setActiveAttack] = useState<AttackId | null>(null);
  const [wsStatus, setWsStatus] = useState<"disconnected" | "connecting" | "connected">("disconnected");
  const [renderTick, setRenderTick] = useState(0);

  const buffersRef = useRef<EngineBuffers>(initBuffers("gdl90", false));
  const captureRef = useRef<CaptureFile | null>(null);
  const cursorRef = useRef(0);
  const strictRef = useRef(strictV2Signing);
  strictRef.current = strictV2Signing;
  const attackStepRef = useRef({ baroRamp: 0, tamperFlip: false });
  const wsRef = useRef<WebSocket | null>(null);

  const activeProto: "gdl90" | "mavlink" = mode === "mavlink" ? "mavlink" : "gdl90";

  const bump = useCallback(() => setRenderTick((t) => t + 1), []);

  const resetWithCapture = useCallback(
    (cap: CaptureFile, proto: "gdl90" | "mavlink", warmupFrames: number, strict: boolean) => {
      const buf = initBuffers(proto, strict);
      const count = Math.min(warmupFrames, cap.records.length);
      for (let i = 0; i < count; i++) {
        const rec = cap.records[i];
        applyFrameToRadar(buf, rec.raw, rec.timestampMs, proto);
      }
      buffersRef.current = buf;
      cursorRef.current = count;
      setCursorIdx(count);
      setActiveAttack(null);
      setSelectedEntryId(buf.entries[0]?.id ?? null);
      bump();
    },
    [bump]
  );

  // Load synthetic binary fixture whenever switching between GDL-90 and MAVLink modes
  useEffect(() => {
    if (mode === "live") {
      captureRef.current = null;
      setCapture(null);
      buffersRef.current = initBuffers("gdl90", strictRef.current);
      cursorRef.current = 0;
      setCursorIdx(0);
      setActiveAttack(null);
      setSelectedEntryId(null);
      bump();
      return;
    }

    let cancelled = false;
    const url =
      mode === "gdl90"
        ? "./fixtures/dfw_approach_gdl90.bin"
        : "./fixtures/vtol_patrol_mavlink.bin";

    fetch(url)
      .then((res) => {
        if (!res.ok) throw new Error(`HTTP ${res.status}`);
        return res.arrayBuffer();
      })
      .then((arr) => {
        if (cancelled) return;
        const parsed = parseAglfCapture(arr);
        captureRef.current = parsed;
        setCapture(parsed);
        const warmup = mode === "gdl90" ? 72 : 70;
        resetWithCapture(parsed, mode, warmup, strictRef.current);
        setPlaying(true);
      })
      .catch((err) => {
        console.error("Failed to load capture fixture:", err);
      });

    return () => {
      cancelled = true;
    };
  }, [mode, resetWithCapture, bump]);

  // Live Local UDP Bridge WebSocket connection
  useEffect(() => {
    if (mode !== "live") {
      wsRef.current?.close();
      wsRef.current = null;
      setWsStatus("disconnected");
      return;
    }
    setWsStatus("connecting");
    const ws = new WebSocket("ws://127.0.0.1:8765");
    wsRef.current = ws;

    ws.onopen = () => {
      setWsStatus("connected");
      ws.send(JSON.stringify({ type: "setStrictSigning", enabled: strictRef.current }));
    };
    ws.onmessage = (ev) => {
      try {
        const msg = JSON.parse(String(ev.data)) as {
          type: string;
          verdict?: Verdict;
        };
        if (msg.type === "telemetry" && msg.verdict) {
          const v = msg.verdict;
          const proto = v.protocol === "mavlink" ? "mavlink" : "gdl90";
          const bytes = v.rawHex
            ? Uint8Array.from(
                v.rawHex
                  .split(" ")
                  .filter(Boolean)
                  .map((h) => parseInt(h, 16))
              )
            : new Uint8Array(0);
          if (buffersRef.current.rawScene.protocol !== proto) {
            buffersRef.current = initBuffers(proto, strictRef.current);
          }
          const { entry } = applyFrameToRadar(buffersRef.current, bytes, v.timestampMs, proto);
          if (entry.verdict.verdict !== "PASS") {
            setSelectedEntryId(entry.id);
          }
          bump();
        }
      } catch {
        // Ignore malformed bridge messages
      }
    };
    ws.onerror = () => setWsStatus("disconnected");
    ws.onclose = () => setWsStatus("disconnected");

    return () => {
      ws.close();
      wsRef.current = null;
    };
  }, [mode, bump]);

  // Playback timer
  useEffect(() => {
    if (mode === "live" || !playing || !capture) return;
    const intervalMs = Math.max(90, Math.round(280 / speed));
    const timer = window.setInterval(() => {
      const cap = captureRef.current;
      if (!cap || cap.records.length === 0) return;
      const idx = cursorRef.current;
      if (idx >= cap.records.length) {
        resetWithCapture(cap, cap.protocol, 60, strictV2Signing);
        return;
      }
      const rec = cap.records[idx];
      applyFrameToRadar(buffersRef.current, rec.raw, rec.timestampMs, cap.protocol);
      cursorRef.current = idx + 1;
      setCursorIdx(idx + 1);
      bump();
    }, intervalMs);

    return () => window.clearInterval(timer);
  }, [mode, playing, speed, capture, resetWithCapture, strictV2Signing, bump]);

  const handleToggleStrict = () => {
    const next = !strictV2Signing;
    setStrictV2Signing(next);
    buffersRef.current.fw.setStrictV2Signing(next);
    if (mode === "live" && wsRef.current?.readyState === WebSocket.OPEN) {
      wsRef.current.send(JSON.stringify({ type: "setStrictSigning", enabled: next }));
    }
    bump();
  };

  const handleScrub = (targetIdx: number) => {
    const cap = captureRef.current;
    if (!cap || mode === "live") return;
    resetWithCapture(cap, cap.protocol, targetIdx, strictV2Signing);
  };

  const handleInjectAttack = (attackId: AttackId) => {
    const buf = buffersRef.current;
    const proto = buf.rawScene.protocol;
    setActiveAttack(attackId);

    if (attackId === "baro_meaconing") {
      // Inject 4-step realistic +2,800 ft GNSS altitude ramp vs flat baro
      let lastId = 0;
      for (let step = 0; step < 4; step++) {
        const atk = buildAttackFrame("baro_meaconing", {
          protocol: proto,
          ownship: {
            lat: buf.lastLat,
            lon: buf.lastLon,
            altM: buf.lastAltM,
            pressureAltFt: buf.lastBaroFt,
            headingDeg: buf.lastHeadingDeg,
            speedMps: buf.lastSpeedMps,
            tsMs: buf.lastCursorTsMs + step * 500,
            seq: buf.lastSeq + step,
          },
          replaySourceRaw: buf.replaySourceRaw,
          replaySourceTsMs: buf.replaySourceTsMs,
          tamperSourceRaw: buf.lastOwnshipRaw,
          rampStep: step,
          useTamperFlip: false,
          seqCounter: buf.lastSeq + step,
        });
        const { entry } = applyFrameToRadar(buf, atk.raw, atk.timestampMs, proto, {
          mutatedByteIndices: atk.mutatedByteIndices,
          baselineDecoded: atk.baselineDecoded,
          note: atk.note,
          attackId,
        });
        lastId = entry.id;
      }
      attackStepRef.current.baroRamp += 1;
      setSelectedEntryId(lastId);
      bump();
      return;
    }

    const useFlip = attackId === "replay_tamper" ? attackStepRef.current.tamperFlip : false;
    if (attackId === "replay_tamper") {
      attackStepRef.current.tamperFlip = !attackStepRef.current.tamperFlip;
    }

    const atk = buildAttackFrame(attackId, {
      protocol: proto,
      ownship: {
        lat: buf.lastLat,
        lon: buf.lastLon,
        altM: buf.lastAltM,
        pressureAltFt: buf.lastBaroFt,
        headingDeg: buf.lastHeadingDeg,
        speedMps: buf.lastSpeedMps,
        tsMs: buf.lastCursorTsMs,
        seq: buf.lastSeq,
      },
      replaySourceRaw: buf.replaySourceRaw,
      replaySourceTsMs: buf.replaySourceTsMs,
      tamperSourceRaw: buf.lastOwnshipRaw,
      rampStep: 3,
      useTamperFlip: useFlip,
      seqCounter: buf.lastSeq + 1,
    });
    const { entry } = applyFrameToRadar(buf, atk.raw, atk.timestampMs, proto, {
      mutatedByteIndices: atk.mutatedByteIndices,
      baselineDecoded: atk.baselineDecoded,
      note: atk.note,
      attackId,
    });
    setSelectedEntryId(entry.id);
    bump();
  };

  const handleClearAlerts = () => {
    const buf = buffersRef.current;
    buf.rawTraffic.forEach((t, k) => {
      if (t.alert) buf.rawTraffic.delete(k);
    });
    buf.rawScene.traffic = Array.from(buf.rawTraffic.values());
    buf.rawScene.hasTrafficAlert = false;
    buf.rawScene.hasAltAlert = false;
    buf.rawScene.gnssAltFt = buf.protScene.gnssAltFt;
    if (buf.protScene.ownshipCurrent) {
      buf.rawScene.ownshipCurrent = { ...buf.protScene.ownshipCurrent };
      buf.rawScene.ownshipTrail = [...buf.protScene.ownshipTrail];
    }
    buf.protScene.quarantined = [];
    setActiveAttack(null);
    bump();
  };

  const handleExportJsonl = () => {
    const lines = buffersRef.current.allVerdicts.map((v) => JSON.stringify(v)).join("\n");
    const blob = new Blob([lines + "\n"], { type: "application/x-ndjson" });
    const url = URL.createObjectURL(blob);
    const a = document.createElement("a");
    a.href = url;
    a.download = `aegislink-audit-${mode}.jsonl`;
    a.click();
    URL.revokeObjectURL(url);
  };

  // Derive snapshot view from current tick with fresh scene refs so Canvas 2D repaints cleanly
  const snap = useMemo(() => {
    void renderTick;
    const b = buffersRef.current;
    const avgLat = b.latencyCount > 0 ? b.latencySum / b.latencyCount : 0;
    return {
      fw: b.fw,
      rawScene: {
        ...b.rawScene,
        ownshipTrail: [...b.rawScene.ownshipTrail],
        traffic: [...b.rawScene.traffic],
        quarantined: [...b.rawScene.quarantined],
      },
      protScene: {
        ...b.protScene,
        ownshipTrail: [...b.protScene.ownshipTrail],
        traffic: [...b.protScene.traffic],
        quarantined: [...b.protScene.quarantined],
        nisSamples: [...b.protScene.nisSamples],
      },
      entries: b.entries,
      avgLat,
      lastNis: b.lastNis,
      blocked: b.fw.totalQuarantined + b.fw.totalDropped,
    };
  }, [renderTick]);

  const totalRecords = capture?.records.length ?? 0;

  return (
    <div className="app-shell">
      {/* Top Bar + KPI Strip */}
      <header className="topbar">
        <div className="topbar-row">
          <div className="brand">
            <div className="brand-mark" aria-hidden="true">
              <svg width="18" height="18" viewBox="0 0 24 24" fill="none">
                <path
                  d="M12 2.5L20 6v6.2c0 4.6-3.4 8.2-8 9.3-4.6-1.1-8-4.7-8-9.3V6l8-3.5z"
                  stroke="currentColor"
                  strokeWidth="1.8"
                  strokeLinejoin="round"
                />
                <circle cx="12" cy="11.5" r="2.6" stroke="#38BDF8" strokeWidth="1.6" />
                <path d="M12 6.8v2.1M12 14.1v2.2M7.3 11.5h2.1M14.6 11.5h2.1" stroke="#14D990" strokeWidth="1.3" />
              </svg>
            </div>
            <div>
              <h1 className="brand-title">AegisLink</h1>
              <div className="brand-sub">GDL-90 · MAVLink Telemetry Firewall</div>
            </div>
          </div>

          <nav className="mode-tabs" aria-label="Operating Mode Switcher">
            <button
              id="mode-gdl90"
              type="button"
              className={`mode-tab ${mode === "gdl90" ? "active" : ""}`}
              onClick={() => setMode("gdl90")}
            >
              GDL-90 Manned · DFW Approach
            </button>
            <button
              id="mode-mavlink"
              type="button"
              className={`mode-tab ${mode === "mavlink" ? "active" : ""}`}
              onClick={() => setMode("mavlink")}
            >
              MAVLink UAV · VTOL Patrol
            </button>
            <button
              id="mode-live"
              type="button"
              className={`mode-tab live ${mode === "live" ? "active" : ""}`}
              onClick={() => setMode("live")}
            >
              Live UDP :4000/:14550
            </button>
          </nav>

          {mode !== "live" && (
            <div className="playback-controls">
              <button
                id="btn-play-pause"
                type="button"
                className="ctrl-btn primary"
                onClick={() => setPlaying((p) => !p)}
              >
                {playing ? "Pause" : "Play"}
              </button>
              <button
                id="btn-reset"
                type="button"
                className="ctrl-btn"
                onClick={() => capture && resetWithCapture(capture, capture.protocol, 60, strictV2Signing)}
              >
                Reset
              </button>
              <label className="scrub-wrap" htmlFor="timeline-scrub">
                <span>
                  {cursorIdx}/{totalRecords}
                </span>
                <input
                  id="timeline-scrub"
                  className="scrub-range"
                  type="range"
                  min={10}
                  max={Math.max(10, totalRecords)}
                  value={Math.min(cursorIdx, Math.max(10, totalRecords))}
                  onChange={(e) => handleScrub(Number(e.target.value))}
                />
              </label>
              <select
                id="speed-select"
                aria-label="Playback Speed"
                className="speed-select"
                value={speed}
                onChange={(e) => setSpeed(Number(e.target.value))}
              >
                <option value={1}>1×</option>
                <option value={2}>2×</option>
                <option value={4}>4×</option>
              </select>
            </div>
          )}
        </div>

        <div className="topbar-row">
          <div className="kpi-strip">
            <div className="kpi-item">
              <span className="kpi-label">Inspected</span>
              <span className="kpi-value">{snap.fw.totalInspected}</span>
            </div>
            <div className="kpi-item">
              <span className="kpi-label">Blocked / Quarantined</span>
              <span className={`kpi-value ${snap.blocked > 0 ? "alert" : "ok"}`}>
                {snap.blocked}
              </span>
            </div>
            <div className="kpi-item">
              <span className="kpi-label">Avg Latency</span>
              <span className="kpi-value ok">{snap.avgLat.toFixed(3)} ms</span>
            </div>
            <div className="kpi-item">
              <span className="kpi-label">Kalman NIS</span>
              <span
                className={`kpi-value ${
                  snap.lastNis > snap.protScene.nisGate ? "alert" : "ok"
                }`}
              >
                {snap.lastNis.toFixed(snap.lastNis > 99 ? 0 : 2)}
              </span>
            </div>
            <div className="kpi-item">
              <span className="kpi-label">Gate χ²</span>
              <span className="kpi-value">{snap.protScene.nisGate.toFixed(3)}</span>
            </div>
          </div>

          <div className="kpi-right">
            <span className="disclosure-tag">
              {mode === "live"
                ? `WS ${wsStatus.toUpperCase()} · ws://127.0.0.1:8765`
                : "SYNTHETIC PHYSICS-AUTHENTIC REPLAY"}
            </span>
            <label
              className="toggle-label"
              htmlFor="strict-signing-toggle"
              onClick={handleToggleStrict}
            >
              <span
                id="strict-signing-toggle"
                role="switch"
                aria-checked={strictV2Signing}
                className={`toggle-switch ${strictV2Signing ? "on" : ""}`}
              >
                <span className="toggle-knob" />
              </span>
              Strict v2 Signing
            </label>
          </div>
        </div>
      </header>

      {/* Center Split-Screen Canvas 2D Radar Overlay */}
      <main className="radar-grid">
        <SplitRadarCanvas
          variant="unguarded"
          scene={snap.rawScene}
          liveHint={
            mode === "live" && wsStatus !== "connected" ? (
              <div className="live-banner">
                <span>
                  Bridge offline. Start locally:{" "}
                  <strong>aegislink-cli bridge --gdl90-port 4000 --mavlink-port 14550</strong>
                </span>
                <span>ws://127.0.0.1:8765</span>
              </div>
            ) : undefined
          }
        />
        <SplitRadarCanvas variant="protected" scene={snap.protScene} />
      </main>

      {/* 4 One-Click Adversarial Attack Injectors */}
      <section className="attack-bar" aria-label="Adversarial Attack Injectors">
        <span className="attack-label">Inject Attack</span>
        <div className="attack-group">
          {ATTACK_IDS.map((id) => {
            const desc = getAttackDescriptor(id, activeProto);
            return (
              <button
                key={id}
                id={`attack-${id}`}
                type="button"
                className={`attack-btn ${activeAttack === id ? "active" : ""}`}
                onClick={() => handleInjectAttack(id)}
              >
                <span className="attack-btn-title">{desc.title}</span>
                <span className="attack-btn-sub">{desc.subtitle}</span>
              </button>
            );
          })}
        </div>
        <div className="attack-actions">
          <button
            id="btn-clear-alerts"
            type="button"
            className="ctrl-btn"
            onClick={handleClearAlerts}
          >
            Clear Markers
          </button>
        </div>
      </section>

      {/* Bottom Byte-Level Hex & JSON Verdict Inspector */}
      <InspectorPanel
        entries={snap.entries}
        selectedId={selectedEntryId}
        onSelect={setSelectedEntryId}
        onExportJsonl={handleExportJsonl}
      />
    </div>
  );
};

export default App;
