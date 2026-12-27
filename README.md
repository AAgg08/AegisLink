# AegisLink

**Dual-use GDL-90 + MAVLink deterministic telemetry firewall.**  
Zero-cost static browser workbench + local Python UDP/WebSocket bridge daemon with **100% TypeScript ↔ Python engine parity** and **sub-millisecond (`< 0.17 ms p99`)** per-frame verification.

![CI](https://img.shields.io/badge/CI-pytest%20%2B%20vitest%20%2B%20parity-14D990?style=flat-square&labelColor=0D131A)
![Parity](https://img.shields.io/badge/TS%2FPY%20Parity-148%2F148%20frames-38BDF8?style=flat-square&labelColor=0D131A)
![Latency](https://img.shields.io/badge/p99%20Latency-0.09%20ms%20TS%20%7C%200.17%20ms%20PY-14D990?style=flat-square&labelColor=0D131A)
![License](https://img.shields.io/badge/License-MIT-8EA1B5?style=flat-square&labelColor=0D131A)

---

## Architecture

```text
  ForeFlight / Stratux         PX4 / ArduPilot SITL
   (GDL-90 UDP :4000)          (MAVLink UDP :14550)
           │                            │
           └──────────────┬─────────────┘
                          ▼
        ┌───────────────────────────────────┐
        │   AegisLink 4-Stage Firewall      │
        │   (Identical TS & Python Core)    │
        │                                   │
        │  S1  Framing, Stuffing & CRC-16   │
        │      + strict MAVLink v2 signing  │
        │  S2  Monotonic Seq / Replay Ring  │
        │  S3  ECEF 6-State Kalman NIS Gate │
        │  S4  Baro vs GNSS Alt Consistency │
        └─────────┬───────────────┬─────────┘
                  │               │
           [PASS] ▼               ▼ [QUARANTINE / DROP]
         Verified EFB / GCS    Dashed Crimson Marker +
         State Estimator       Hex Diff & JSONL Audit Log
                  │
                  ▼ ws://127.0.0.1:8765
        ┌───────────────────────────────────┐
        │  Static Split-Screen Workbench    │
        │  React + TS + Canvas 2D (Offline) │
        └───────────────────────────────────┘
```

---

## 4-Stage Deterministic Verification Engine

Every frame flows through identical rules in `web/src/engine/` and `daemon/aegislink/engine/`:

| Stage | Rule(s) | Protocol Coverage | Failure Verdict |
| --- | --- | --- | --- |
| **1 — Framing & Integrity** | `BAD_FRAMING`, `MALFORMED_PAYLOAD`, `CRC16_MISMATCH`, `TRUNCATED_SIGNATURE`, `UNSIGNED_MAVLINK_V2` | **GDL-90:** `0x7E` flags, `0x7D` unstuffing, CRC-16-CCITT (`0x1021`, LSB-first FCS) for `0x00`, `0x0A`, `0x0B`, `0x14`.<br>**MAVLink v1/v2:** `0xFE`/`0xFD`, CRC-16/MCRF4XX (X.25) with `CRC_EXTRA` (`#29=115`, `#33=104`, `#246=184`), optional strict v2 signing check. | `DROP` (or `QUARANTINE` for unsigned v2 in strict mode) |
| **2 — Monotonic Seq & Replay** | `SEQ_REPLAY_DETECTED` | **MAVLink:** `(sysId, compId, msgId)` seq mod 256 (55-frame backward window).<br>**GDL-90:** Heartbeat UTC `time_of_day_s` progression + 128-entry FNV-1a-32 payload dedup ring (60 s window). | `QUARANTINE` |
| **3 — ECEF Kalman NIS Gate** | `NIS_KINEMATIC_VIOLATION`, `TRACK_ENVELOPE_EXCEEDED` | WGS-84 → ECEF `(X, Y, Z)` 6-state constant-velocity Kalman filter computing `NIS = vᵀ S⁻¹ v` against `χ²(df=3) = 21.108`. Separate envelopes for `manned_aircraft` vs. `autonomous_vtol`. Per-ICAO tracker catches ghost intruders on first sighting. **Rejected frames never update filter state.** | `QUARANTINE` |
| **4 — Cross-Sensor Altitude** | `CROSS_SENSOR_ALT_DIVERGENCE` | Learns nominal QNH/geoid offset from the first 5 accepted paired samples, then flags GNSS vs. baro/ISA divergence `> 150 m` or climb-rate mismatch `> 35 m/s`. | `QUARANTINE` |

---

## Quick Start

### 1. Run the Offline Split-Screen Browser Workbench (`$0`, No Backend Needed)

```bash
cd web
npm install
npm run dev
```

Open the printed local URL (default `http://127.0.0.1:5173`). Use the top switcher for:
- **GDL-90 Manned · DFW Approach** (KDFW Runway 18R synthetic approach)
- **MAVLink UAV · VTOL Patrol** (Autonomous ISR orbit synthetic patrol)
- **Live UDP :4000/:14550** (Connects to local `aegislink-cli bridge` over `ws://127.0.0.1:8765`)

Click any of the **4 adversarial attack injectors** (`GPS Step-Jump Spoof`, `Phantom Collision Intruder`, `Baro-GPS Altitude Meaconing`, `Replay & CRC/Byte Tamper`) to watch the left (`UNGUARDED`) and right (`AEGISLINK PROTECTED`) scopes diverge while exact mutated wire bytes highlight in red in the bottom hex/JSON inspector.

### 2. Run the Local Python UDP Bridge (`ForeFlight` / `Stratux` / `PX4` / `ArduPilot SITL`)

```bash
python3 -m venv daemon/.venv
daemon/.venv/bin/pip install -e "daemon[dev]"

# Start live firewall daemon on UDP :4000 (GDL-90), UDP :14550 (MAVLink), WS :8765
daemon/.venv/bin/aegislink-cli bridge --gdl90-port 4000 --mavlink-port 14550 --ws-port 8765

# In a second terminal, replay a bundled synthetic capture into the live bridge
daemon/.venv/bin/aegislink-cli replay shared/fixtures/dfw_approach_gdl90.bin --speed 2
daemon/.venv/bin/aegislink-cli replay shared/fixtures/vtol_patrol_mavlink.bin --speed 2
```

- **Stratux / ForeFlight:** Point GDL-90 UDP output to `<host>:4000`.
- **PX4 / ArduPilot SITL:** Configure MAVLink UDP telemetry output to `127.0.0.1:14550` (e.g., `mavproxy.py --out=udp:127.0.0.1:14550`).
- **Offline CLI audit:** `aegislink-cli inspect shared/fixtures/dfw_approach_gdl90.bin --jsonl`

---

## Verification, Parity & Benchmarks

```bash
# Python unit, capture, fuzz, and real UDP loopback tests
daemon/.venv/bin/pytest -v daemon/tests

# TypeScript unit, attack injector, fuzz, and parity vector tests
npm --prefix web test

# Cross-language parity (148/148 frames matched across Python & TypeScript)
PYTHONPATH=daemon daemon/.venv/bin/python scripts/run_parity.py

# Honest p50 / p95 / p99 latency benchmarks
PYTHONPATH=daemon daemon/.venv/bin/python scripts/benchmark.py

# Static production build
npm --prefix web run build
```

Measured single-threaded latency (`scripts/benchmark.py`, 20 rounds/capture — full details in [`docs/BENCHMARKS.md`](docs/BENCHMARKS.md)):
- **Python 3.12:** `0.067 ms` mean / `0.168 ms` p99 (GDL-90) · `0.080 ms` mean / `0.168 ms` p99 (MAVLink)
- **TypeScript (Node 22):** `0.016 ms` mean / `0.091 ms` p99 (GDL-90) · `0.014 ms` mean / `0.069 ms` p99 (MAVLink)

---

## Honest Data Disclosure

All bundled `.bin` replay captures (`shared/fixtures/dfw_approach_gdl90.bin` and `shared/fixtures/vtol_patrol_mavlink.bin`) and `parity_vectors.json` are **synthetic physics-authentic replay captures** generated deterministically by `shared/fixtures/generate_fixtures.py`. They contain **no real FAA, ATC, ADS-B, or defense operational intercepts**.

---

## Documentation

- [`docs/superpowers/specs/2026-11-19-aegislink-telemetry-firewall-design.md`](docs/superpowers/specs/2026-11-19-aegislink-telemetry-firewall-design.md) — Locked design spec & wire protocol formats
- [`docs/BENCHMARKS.md`](docs/BENCHMARKS.md) — p50/p95/p99 benchmark results
- [`docs/DEMO_AND_OUTREACH.md`](docs/DEMO_AND_OUTREACH.md) — 30-second demo script, Show HN post draft, and engineering outreach templates

## License

MIT — see [`LICENSE`](LICENSE).
