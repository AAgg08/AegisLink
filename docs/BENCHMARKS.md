# AegisLink Latency & Throughput Benchmarks

All numbers below were measured directly by running `scripts/benchmark.py` (20 full replay rounds per capture after warmup, per-frame wall-clock timing around `TelemetryFirewall.inspect()`).

## Test Environment

| Component | Value |
| --- | --- |
| CPU / OS | Linux (`x86_64`) |
| Python | `3.12.16` |
| Node.js / V8 | `v22.23.5` (via `tsx`) |
| Target Budget | `< 1.5000 ms / frame` |

## Results (20 Rounds per Capture)

### Python Engine (`daemon/aegislink/engine/`)

| Capture Fixture | Frames Measured (`n`) | Mean (ms) | p50 (ms) | p95 (ms) | p99 (ms) | Throughput |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| `dfw_approach_gdl90.bin` | 8,100 | `0.0668` | `0.0808` | `0.1297` | `0.1678` | 14,972 fps |
| `vtol_patrol_mavlink.bin` | 9,000 | `0.0804` | `0.0848` | `0.1384` | `0.1682` | 12,438 fps |

### TypeScript Engine (`web/src/engine/`)

| Capture Fixture | Frames Measured (`n`) | Mean (ms) | p50 (ms) | p95 (ms) | p99 (ms) | Throughput |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| `dfw_approach_gdl90.bin` | 8,100 | `0.0160` | `0.0111` | `0.0413` | `0.0906` | 62,356 fps |
| `vtol_patrol_mavlink.bin` | 9,000 | `0.0144` | `0.0099` | `0.0227` | `0.0694` | 69,536 fps |

## Headroom vs Real-Time Budgets

- **p99 margin:** Python p99 (`0.168 ms`) is **8.9× faster** than the `1.5 ms` budget; TypeScript p99 (`0.091 ms`) is **16.5× faster**.
- **Typical avionics link rates:** ForeFlight/Stratux GDL-90 runs at ~5–30 frames/s; PX4/ArduPilot telemetry typically runs at 10–100 frames/s. A single core of either engine handles >12,000 frames/s with zero heap allocations inside the inner matrix math.
- **False positives:** `0 / 405` on `dfw_approach_gdl90.bin` and `0 / 450` on `vtol_patrol_mavlink.bin`.

## Reproducing Locally

```bash
PYTHONPATH=daemon daemon/.venv/bin/python scripts/benchmark.py
```

Raw machine-readable output is committed at `shared/fixtures/latest_benchmarks.json`.

> Note: Benchmark numbers reflect synthetic physics-authentic replay captures executed on single-threaded CPU in the listed Linux environment. Browser UI rendering overhead (Canvas 2D) is decoupled from firewall inspection latency.
