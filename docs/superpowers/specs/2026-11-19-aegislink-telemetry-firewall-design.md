# AegisLink — Dual-Use GDL-90 + MAVLink Telemetry Firewall Design Spec

**Date:** 2026-11-19 (implemented 2026-12-27)  
**Status:** Locked  
**Cost Target:** $0 hosting, zero paid APIs, offline-capable static browser demo + local Python UDP daemon

---

## 1. Purpose & Dual-Use Scope

AegisLink is a deterministic, sub-millisecond telemetry firewall that sits inline between unauthenticated aviation/unmanned RF receivers (ADS-B In, ForeFlight/Stratux GDL-90, MAVLink ground links) and downstream consumers (Electronic Flight Bags, Ground Control Stations, autonomy stacks).

Unlike ML anomaly detectors that require training corpora and exhibit nondeterministic false-negative modes, AegisLink enforces four mathematically explicit, auditable protocol and physics invariants with **exact TypeScript and Python parity**.

### Operating Modes
1. **GDL-90 Manned Aviation — DFW Terminal Approach:** Synthetic physics-authentic capture simulating an ILS/RNAV approach to KDFW Runway 18R (`0x00` Heartbeat, `0x0A` Ownship Report, `0x0B` Ownship Geo Altitude, `0x14` Traffic Report).
2. **MAVLink Autonomous UAV — VTOL Patrol:** Synthetic physics-authentic capture simulating a quadplane/VTOL ISR survey pattern (`#29 SCALED_PRESSURE`, `#33 GLOBAL_POSITION_INT`, `#246 ADSB_VEHICLE`) encoded in MAVLink v2 (`0xFD`).
3. **Live Local UDP Bridge (`:4000` / `:14550`):** Python daemon `aegislink-cli` ingesting real UDP packets from ForeFlight/Stratux/dump1090 on `:4000` and PX4/ArduPilot SITL/MAVSDK on `:14550`, running the 4-stage engine, and streaming raw + verified verdicts over WebSocket `ws://localhost:8765`.

> **Data Honesty Note:** All bundled `.bin` capture files under `shared/fixtures/` are **synthetic physics-authentic replay captures** generated deterministically by `shared/fixtures/generate_fixtures.py` and do not represent live FAA/ATC or military operational intercepts.

---

## 2. Repository Architecture

```text
AegisLink/
├── docs/
│   ├── superpowers/specs/2026-11-19-aegislink-telemetry-firewall-design.md
│   ├── BENCHMARKS.md
│   └── DEMO_AND_OUTREACH.md
├── shared/
│   └── fixtures/
│       ├── generate_fixtures.py          # Deterministic synthetic capture generator
│       ├── dfw_approach_gdl90.bin        # Length/ts-prefixed GDL-90 binary replay capture
│       ├── vtol_patrol_mavlink.bin       # Length/ts-prefixed MAVLink v2 binary replay capture
│       ├── parity_vectors.json           # 120+ mixed valid + adversarial frames for TS/PY parity
│       └── parity_meta.json              # Fixture metadata and synthetic disclosure
├── daemon/
│   ├── pyproject.toml                    # Python 3.11+ package `aegislink` + `aegislink-cli`
│   ├── aegislink/
│   │   ├── __init__.py
│   │   ├── engine/
│   │   │   ├── constants.py              # Shared protocol/physics constants & CRC tables
│   │   │   ├── crc.py                    # GDL-90 CCITT + MAVLink MCRF4XX (X.25)
│   │   │   ├── parsers.py                # GDL-90 & MAVLink v1/v2 decoders + encoders
│   │   │   ├── ecef.py                   # WGS-84 geodetic <-> ECEF conversion
│   │   │   ├── kalman.py                 # Constant-velocity 6-state Kalman + NIS gate
│   │   │   ├── firewall.py               # 4-stage deterministic pipeline
│   │   │   └── types.py                  # Structured verdict & telemetry dataclasses
│   │   ├── fixtures.py                   # `.bin` replay reader helper
│   │   ├── bridge.py                     # Asyncio UDP :4000 / :14550 + WebSocket :8765
│   │   └── cli.py                        # `aegislink-cli` entrypoint (bridge, replay, bench)
│   └── tests/                            # pytest unit, UDP loopback, fuzz, and parity suite
├── web/
│   ├── package.json                      # Vite + React 19 + TypeScript + Vitest
│   ├── tsconfig.json
│   ├── vite.config.ts
│   ├── index.html
│   └── src/
│       ├── engine/                       # Exact TypeScript parity port of daemon/aegislink/engine
│       ├── data/                         # Bundled fixture loader + attack injector factories
│       ├── components/                   # TopBar, SplitRadarCanvas, NisSparkline, InspectorPanel
│       ├── styles/                       # Dark aerospace-grade CSS design tokens
│       ├── App.tsx
│       └── main.tsx
├── scripts/
│   ├── run_parity.py                     # Executes Python + TS engines on parity_vectors.json
│   └── benchmark.py                      # Measures honest p50/p95/p99 latency for PY + TS
└── .github/workflows/ci.yml              # Build + Vitest + pytest + cross-language parity CI
```

---

## 3. Binary Capture Envelope Format (`.bin`)

Each `.bin` fixture begins with an 8-byte header followed by sequential framed records:
- Magic: `b"AGLF"` (4 bytes)
- Format version: `uint8` (`1`)
- Protocol ID: `uint8` (`1` = GDL-90, `2` = MAVLink)
- Flags: `uint16` LE (`0x0001` = synthetic physics-authentic replay)
- Records: `[timestamp_ms: uint32 LE][frame_len: uint16 LE][raw_frame: frame_len bytes]`

This keeps raw wire bytes completely unmodified inside each record while enabling deterministic timestamp replay and sub-second offline loading in both Python and browser `fetch`/`Uint8Array` bundles.

---

## 4. Shared 4-Stage Deterministic Verification Engine

Every frame flows sequentially through four stages; the first failing rule terminates acceptance and emits a structured verdict (`PASS`, `QUARANTINE`, or `DROP`).

### Stage 1 — Framing & Integrity
- **GDL-90 (FAA ICD 560-1058-00):**
  - Delimited by `0x7E` start/end flag bytes.
  - Byte unstuffing: `0x7D` followed by `b` yields `b ^ 0x20`.
  - CRC-16-CCITT (`0x1021` forward polynomial, initial `0x0000`, table-driven MSB-first accumulation, 2-byte FCS transmitted **LSB-first**).
  - Decoded message IDs: `0x00` (Heartbeat), `0x0A` (Ownship Report, 28 B), `0x0B` (Ownship Geo Altitude, 5 B), `0x14` (Traffic Report, 28 B).
- **MAVLink v1 / v2:**
  - Magic byte `0xFE` (v1, 6-byte header) or `0xFD` (v2, 10-byte header).
  - CRC-16/MCRF4XX (X.25 reflected `0x8408` / normal `0x1021`, initial `0xFFFF`) computed over header bytes after magic through payload plus `CRC_EXTRA[msgid]`.
  - Official `CRC_EXTRA` values:
    - `#29 SCALED_PRESSURE`: `115` (14 B base payload; v2 trailing zero trimming handled by zero-padding up to 14 B)
    - `#33 GLOBAL_POSITION_INT`: `104` (28 B payload)
    - `#246 ADSB_VEHICLE`: `184` (38 B payload)
  - MAVLink v2 signing: if `incompat_flags & 0x01` (`MAVLINK_IFLAG_SIGNED`), verifies the trailing 13-byte signature block is present (`TRUNCATED_SIGNATURE` -> `DROP` otherwise). When `strict_v2_signing` is enabled, unsigned v2 frames yield `UNSIGNED_MAVLINK_V2` (`QUARANTINE`).
- Framing errors, truncated payloads, invalid lengths, and checksum mismatches yield `DROP` with rule `BAD_FRAMING`, `MALFORMED_PAYLOAD`, or `CRC16_MISMATCH`.

### Stage 2 — Monotonic Sequence & Replay Window
- **MAVLink:** Keyed by `(sysid, compid, msgid)`. Tracks `last_seq` (`uint8`). Computes `delta = (seq - last_seq) & 0xFF`. Rejects `delta == 0` (exact duplicate) or `delta > 200` (backward jump inside the 55-frame replay window) with `SEQ_REPLAY_DETECTED` (`QUARANTINE`).
- **GDL-90:**
  - Heartbeat `0x00`: rejects `time_of_day_s <= last_heartbeat_tod` (duplicate or backward UTC clock jump) with `SEQ_REPLAY_DETECTED` (`QUARANTINE`).
  - Ownship `0x0A` and Traffic `0x14`: maintains a 128-entry FIFO ring of exact unescaped payload FNV-1a-32 hashes paired with arrival timestamps (`60 s` window), plus timestamp-regression checking. Re-injected captures from `t - 30 s` trip `SEQ_REPLAY_DETECTED` (`QUARANTINE`).

### Stage 3 — ECEF Constant-Velocity Kalman Filter (NIS Gate)
- Converts WGS-84 geodetic `(lat_deg, lon_deg, alt_m)` to ECEF `(X, Y, Z)` meters (`a = 6378137.0`, `f = 1/298.257223563`).
- Tracks a 6-state constant-velocity model `x = [X, Y, Z, Vx, Vy, Vz]^T` independently for `ownship` and each traffic/intruder ICAO target.
- Prediction uses `dt = (frame_ts_ms - last_accepted_ts_ms) / 1000.0` (clamped to `[0.05, 10.0]` s; stale regressions already rejected at Stage 2).
- Measurement `z = [X, Y, Z]^T`, residual `v = z - H x_pred`, innovation covariance `S = H P_pred H^T + R`, **Normalized Innovation Squared** `NIS = v^T S^-1 v`.
- **Airframe Kinematic Profiles:**

| Parameter | `manned_aircraft` (GDL-90) | `autonomous_vtol` (MAVLink) |
| --- | ---: | ---: |
| Process accel noise `sigma_a` | `4.0 m/s^2` | `6.5 m/s^2` |
| Measurement sigma `r_pos` | `18.0 m` | `8.0 m` |
| Chi-square NIS gate (`df=3`) | `21.108` (`p=0.0001`) | `21.108` (`p=0.0001`) |
| Max horizontal speed | `160.0 m/s` (~311 kt) | `65.0 m/s` (~126 kt) |
| Max lateral accel | `2.5 g` | `3.5 g` |
| Max climb/descent rate | `20.0 m/s` (~3,937 fpm) | `15.0 m/s` (~2,953 fpm) |
| Max turn rate | `12.0 deg/s` | `45.0 deg/s` |

- Ownship failures emit `NIS_KINEMATIC_VIOLATION` (`QUARANTINE`).
- Traffic/intruder failures (including impossible reported velocity, climb rate, closing speed, or turn rate on first or subsequent sighting) emit `TRACK_ENVELOPE_EXCEEDED` (`QUARANTINE`).
- **State Isolation Invariant:** Rejected frames NEVER mutate Kalman state, velocity history, baro baseline, or sequence watermarks.

### Stage 4 — Cross-Sensor Altitude Consistency
- Compares GNSS geometric altitude (`0x0B` or `#33`) against barometric altitude (`0x0A` pressure alt or `#29` ISA conversion `44330.0 * (1 - (P / 1013.25)^0.190294957)`).
- Learns the benign QNH/geoid offset `baseline_bias_m` from the first 5 accepted paired samples (mean), with slow EMA tracking (`alpha = 0.01`) only when `divergence_m < 40 m`.
- Trips `CROSS_SENSOR_ALT_DIVERGENCE` (`QUARANTINE`) when `abs((gnss_alt_m - baro_alt_m) - baseline_bias_m) > 150.0 m` (~492 ft) or when instantaneous climb-rate mismatch between GNSS and barometric altitude exceeds `35.0 m/s`.

---

## 5. Structured Verdict Schema

```json
{
  "frameIndex": 42,
  "timestampMs": 21000,
  "protocol": "gdl90",
  "msgId": 10,
  "msgName": "OWNSHIP_REPORT",
  "verdict": "QUARANTINE",
  "stage": 3,
  "rule": "NIS_KINEMATIC_VIOLATION",
  "reason": "NIS=44120.84 exceeds gate 21.108 (jump=4201.3m in 1.00s)",
  "nis": 44120.84,
  "nisGate": 21.108,
  "altDivergenceM": 4.2,
  "latencyMs": 0.041,
  "unsignedV2": false,
  "rawHex": "7E 0A ... 7E",
  "corruptedByteIndices": [],
  "decoded": { "...": "..." }
}
```

Numeric fields compared in cross-language parity checks (`nis`, `altDivergenceM`) are verified within `1e-3` tolerance; categorical fields (`verdict`, `stage`, `rule`, `protocol`, `msgId`, `msgName`) must match **100% identically**.

---

## 6. Local Live Bridge & Zero-Cost Web Architecture

- **Python Daemon (`aegislink-cli`):**
  - `aegislink-cli bridge --gdl90-port 4000 --mavlink-port 14550 --ws-port 8765 [--strict-v2-signing]`
  - Broadcasts JSON messages (`{ type: "telemetry", verdict, rawState, protectedState, stats }`) to connected browser clients.
  - Supports runtime control messages (`{ type: "setStrictSigning", enabled: bool }`, `{ type: "reset" }`).
- **Static Browser Workbench (`web/`):**
  - Built with Vite + React + TypeScript + HTML5 Canvas 2D (no external map tile API keys, no paid services).
  - High-contrast dark aerospace vector radar/corridor overlay with runway/waypoint context, range rings, heading vectors, traffic collision alerts on the left panel, dashed crimson quarantined markers on the right panel, and live NIS residual sparkline.
  - 4 one-click adversarial attack injectors operate on real serialized binary wire frames (`Uint8Array`) fed directly into the TypeScript firewall engine so the bottom hex inspector highlights exact mutated/tampered bytes in red.
