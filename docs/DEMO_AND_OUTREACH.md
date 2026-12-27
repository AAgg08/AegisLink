# AegisLink — 30-Second Demo Script, Show HN Draft & Outreach Templates

---

## 1. 30-Second Split-Screen Demo Script

**Setup:** Open the deployed static demo (or `npm --prefix web run dev` -> `1440×900`). It opens mid-approach on **KDFW Runway 18R** (`GDL-90 Manned · DFW Approach`) with smooth emerald track on the right and cooperative `SWA412` / `AAL1190` traffic.

- **[0:00 – 0:06]** *"GDL-90 and MAVLink run unauthenticated over UDP on real cockpits and UAVs. Left panel is a raw unguarded EFB/GCS; right panel runs AegisLink's deterministic 4-stage firewall in sub-millisecond TypeScript — exact parity with the Python UDP daemon."*
- **[0:06 – 0:12]** Click **`GPS Step-Jump Spoof`**. *"4.2 km spoofed jump hits Stage 3's ECEF Kalman NIS gate. Left jumps miles off the localizer. Right stays locked on 18R, tags the spoofed marker `NIS_KINEMATIC_VIOLATION`, spikes the χ² sparkline, and highlights the mutated lat/lon bytes in crimson below."*
- **[0:12 – 0:18]** Click **`Phantom Collision Intruder`**. *"Forged `0x14` ghost traffic closing at 520 kt 400 m ahead. Left flashes `TRAFFIC ALERT`. Right rejects it instantly via `TRACK_ENVELOPE_EXCEEDED`."*
- **[0:18 – 0:24]** Click **`MAVLink UAV · VTOL Patrol`**, then **`Baro-GPS Altitude Meaconing`**. *"GNSS ramps +2,800 ft while `#29 SCALED_PRESSURE` stays flat. Left corrupts altitude; right catches `CROSS_SENSOR_ALT_DIVERGENCE`."*
- **[0:24 – 0:30]** Click **`Replay & CRC/Byte Tamper`** twice. *"First replay from `t - 30 s` hits `SEQ_REPLAY_DETECTED`; second flips payload bits without recomputing CRC-16/MCRF4XX and drops at Stage 1 — zero ML black boxes, 148/148 PY/TS parity, ~0.015 ms in TS / ~0.08 ms in Python, and $0 to host."*

---

## 2. Show HN Draft

**Title:** `Show HN: AegisLink – Deterministic GDL-90 + MAVLink telemetry firewall (TS/Python parity)`

**Body:**
> Most general-aviation EFB links (GDL-90 / ForeFlight / Stratux) and MAVLink UAV telemetry links still run unauthenticated over UDP. If an attacker injects spoofed GPS fixes, ghost ADS-B traffic, baro-GPS elevation meaconing, or replayed frames, downstream consumers accept them verbatim.
>
> I built **AegisLink** — a zero-cost, deterministic 4-stage telemetry firewall implemented identically in TypeScript (offline browser workbench) and Python (local UDP `:4000` / `:14550` -> WebSocket `:8765` daemon):
>
> 1. **Stage 1 — Framing & Integrity:** GDL-90 `0x7E`/`0x7D` byte-unstuffing + CRC-16-CCITT (`0x0A`, `0x0B`, `0x14`, `0x00`); MAVLink v1/v2 (`0xFE`/`0xFD`) + CRC-16/MCRF4XX with `CRC_EXTRA` (`#29`, `#33`, `#246`) and an optional strict v2 signing flag gate.
> 2. **Stage 2 — Replay Window:** Per-`(sysid, compid, msgid)` mod-256 sequence checks for MAVLink and heartbeat UTC / FNV-1a-32 payload dedup windows for GDL-90.
> 3. **Stage 3 — ECEF Constant-Velocity Kalman Filter (NIS Gate):** WGS-84 geodetic -> ECEF `(X, Y, Z)` 6-state tracker computing Normalized Innovation Squared against a χ² gate (`df=3`, `21.108`) with separate kinematic envelopes for manned aircraft vs. autonomous VTOLs. Rejected frames never mutate filter state.
> 4. **Stage 4 — Cross-Sensor Altitude Consistency:** Compares GNSS geometric altitude vs. barometric/ISA altitude after calibrating QNH/geoid bias so elevation meaconing trips `CROSS_SENSOR_ALT_DIVERGENCE` instead of being masked by 3D NIS.
>
> **Parity & benchmarks:** A CI test runs Python and TypeScript side-by-side over 148 mixed benign + adversarial wire vectors and verifies 100% identical verdicts, rules, and corrupted byte indices. On synthetic physics-authentic replay captures (`dfw_approach_gdl90.bin` and `vtol_patrol_mavlink.bin`), p99 latency is **0.09 ms (TS)** and **0.17 ms (Python)** with zero false positives.
>
> Repo (MIT): https://github.com/AAgg08/AegisLink
>
> All bundled `.bin` captures are explicitly synthetic physics-authentic replays, not real ATC/DoD intercepts. Would love feedback from anyone running Stratux, PX4/ArduPilot SITL, or custom ADS-B fusion filters on whether you'd tune the chi-square gate or baro-bias adaptation differently.

---

## 3. Cold-Outreach Templates (Aerospace / Defense Engineering Leads)

Keep every email under 90 words, zero fluff, technical signal first, direct link to demo + GitHub.

### Shield AI (Hivemind / Autonomy Safety)
> **Subject:** Deterministic MAVLink telemetry firewall (~0.09 ms p99, open-source)
>
> Hi [Name] — built **AegisLink**, a deterministic 4-stage telemetry firewall for GDL-90 + MAVLink v1/v2 that catches GPS step-jumps (ECEF Kalman NIS gate), ghost `#246` ADS-B intruders, baro-GPS meaconing, and mod-256 sequence replays before they hit state estimation.
>
> 148/148 exact Python/TypeScript parity, zero ML black boxes, and a split-screen browser demo showing unguarded vs. protected tracks side-by-side on synthetic VTOL patrol captures: https://github.com/AAgg08/AegisLink
>
> Worth a 30-second look — happy to walk through the kinematic gate design or trade notes on denied-environment hardening.
>
> — Aryan

### Saronic (Autonomous Maritime / Multi-Domain Comms)
> **Subject:** Open-source MAVLink framing + Kalman NIS firewall (zero deps)
>
> Hi [Name] — sharing a small engineering build relevant to contested RF links: **AegisLink** sits inline on UDP `:14550` (MAVLink v1/v2) and `:4000` (GDL-90) with four deterministic checks — framing/CRC (`CRC_EXTRA` + strict v2 signing flag), sequence replay window, 6-state ECEF constant-velocity NIS gating, and baro-GNSS consistency.
>
> Runs in 0.09 ms p99 (TS) / 0.17 ms p99 (Python) with 0 false positives on synthetic replays: https://github.com/AAgg08/AegisLink
>
> Would love any feedback on how you handle spoiled/spoofed telemetry before autonomy ingestion.
>
> — Aryan

### Hermeus (Flight Test / Avionics Telemetry)
> **Subject:** Dual-use GDL-90 + MAVLink wire-level firewall for test ranges
>
> Hi [Name] — built **AegisLink**, a lightweight inline firewall that parses raw GDL-90 (`0x0A`/`0x0B`/`0x14`) and MAVLink (`#29`/`#33`/`#246`) frames, isolates rejected spoofs without polluting Kalman state, and logs byte-highlighted hex + JSONL verdicts.
>
> You can trigger GPS step-jumps, phantom intruders, baro-GPS meaconing, and CRC bit-flips in a split-screen browser workbench (no backend required) or run `aegislink-cli bridge` against SITL/Stratux: https://github.com/AAgg08/AegisLink
>
> Always eager to hear what flight-test engineers want out of wire-level sanity gates.
>
> — Aryan

### Boom Supersonic (Avionics / Flight Controls Verification)
> **Subject:** Deterministic physics-gated telemetry firewall (GDL-90 / MAVLink parity)
>
> Hi [Name] — sharing **AegisLink**, an open-source reference implementation of a deterministic telemetry firewall with cross-language Python/TS parity tests (148/148 frames matched), ECEF constant-velocity NIS gating, and cross-sensor baro vs. GNSS altitude checks.
>
> Demo captures are explicitly synthetic physics-authentic DFW approach and VTOL patrol logs, benchmarked at ~0.08 ms mean in Python and ~0.015 ms in TS: https://github.com/AAgg08/AegisLink
>
> Let me know if deterministic residual gating like this aligns with how your avionics team thinks about sensor-stream integrity.
>
> — Aryan

### Epirus (C-UAS / RF Countermeasures)
> **Subject:** Detecting telemetry spoofing/meaconing at the wire boundary (~0.015 ms)
>
> Hi [Name] — built the defensive counterpart to RF telemetry manipulation: **AegisLink** inspects raw GDL-90 and MAVLink frames deterministically using CRC/framing, replay windows, ECEF Kalman NIS gates, and baro-GNSS divergence, outputting byte-exact JSONL audit trails.
>
> Interactive split-screen attack injector demo (GPS step-jump, ghost intruder, altitude meaconing, replay/CRC tamper) + local UDP daemon: https://github.com/AAgg08/AegisLink
>
> Would welcome a quick gut check on whether our airframe kinematic envelopes look realistic from a C-UAS perspective.
>
> — Aryan

### Mach Industries (Unmanned Autonomy / Tactical Edge)
> **Subject:** Zero-dep Python/TS MAVLink firewall for contested UAV links
>
> Hi [Name] — put together **AegisLink**, a zero-cost, zero-ML MAVLink/GDL-90 firewall meant for tactical edge telemetry: strict v2 signing toggle, mod-256 replay window, 6-state ECEF Kalman NIS gate tuned for agile VTOL airframes, and ISA baro vs. GNSS cross-checks.
>
> Tested via real UDP loopback (`:14550` / `:4000`), fuzzing (1,000 malformed streams across TS + PY), and 148-frame cross-language parity: https://github.com/AAgg08/AegisLink
>
> Would love to connect if you're hiring or exploring autonomous link-integrity tooling.
>
> — Aryan
