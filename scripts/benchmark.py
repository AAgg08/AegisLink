#!/usr/bin/env python3
"""Honest p50/p95/p99 latency benchmark runner for both Python and TypeScript engines."""

from __future__ import annotations

import json
import platform
import statistics
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "daemon"))

from aegislink.engine.firewall import TelemetryFirewall  # noqa: E402
from aegislink.fixtures import read_capture  # noqa: E402

FIXTURES = ROOT / "shared" / "fixtures"

TS_BENCH = r"""
import fs from "node:fs";
import { performance } from "node:perf_hooks";
import { TelemetryFirewall, parseAglfCapture } from "./src/engine/index.ts";

function pct(sorted, p) {
  return sorted[Math.min(sorted.length - 1, Math.floor(p * (sorted.length - 1)))];
}

const fixtures = process.argv[2];
const out = {};
for (const name of ["dfw_approach_gdl90.bin", "vtol_patrol_mavlink.bin"]) {
  const cap = parseAglfCapture(fs.readFileSync(`${fixtures}/${name}`));
  // Warmup
  const warm = new TelemetryFirewall();
  for (const r of cap.records) warm.inspect(r.raw, r.timestampMs, cap.protocol);

  const lats = [];
  const rounds = 20;
  for (let k = 0; k < rounds; k++) {
    const fw = new TelemetryFirewall();
    for (const r of cap.records) {
      const t0 = performance.now();
      fw.inspect(r.raw, r.timestampMs, cap.protocol);
      lats.push(performance.now() - t0);
    }
  }
  lats.sort((a, b) => a - b);
  const sum = lats.reduce((a, b) => a + b, 0);
  out[name] = {
    samples: lats.length,
    meanMs: sum / lats.length,
    p50Ms: pct(lats, 0.50),
    p95Ms: pct(lats, 0.95),
    p99Ms: pct(lats, 0.99),
    maxMs: lats[lats.length - 1],
    throughputFps: 1000 / (sum / lats.length),
  };
}
console.log(JSON.stringify(out));
"""


def pct(sorted_vals: list[float], p: float) -> float:
    idx = min(len(sorted_vals) - 1, int(p * (len(sorted_vals) - 1)))
    return sorted_vals[idx]


def bench_python() -> dict:
    out = {}
    for name in ("dfw_approach_gdl90.bin", "vtol_patrol_mavlink.bin"):
        cap = read_capture(FIXTURES / name)
        # Warmup
        warm = TelemetryFirewall()
        for r in cap.records:
            warm.inspect(r.raw, r.timestamp_ms, cap.protocol)

        lats: list[float] = []
        rounds = 20
        for _ in range(rounds):
            fw = TelemetryFirewall()
            for r in cap.records:
                t0 = time.perf_counter_ns()
                fw.inspect(r.raw, r.timestamp_ms, cap.protocol)
                lats.append((time.perf_counter_ns() - t0) / 1_000_000.0)
        lats.sort()
        mean_ms = statistics.fmean(lats)
        out[name] = {
            "samples": len(lats),
            "meanMs": mean_ms,
            "p50Ms": pct(lats, 0.50),
            "p95Ms": pct(lats, 0.95),
            "p99Ms": pct(lats, 0.99),
            "maxMs": lats[-1],
            "throughputFps": 1000.0 / mean_ms,
        }
    return out


def bench_ts() -> dict:
    p = ROOT / "web" / ".bench_runner.tmp.ts"
    p.write_text(TS_BENCH)
    try:
        proc = subprocess.run(
            ["npx", "tsx", str(p), str(FIXTURES)],
            cwd=str(ROOT / "web"),
            check=True,
            capture_output=True,
            text=True,
        )
        return json.loads(proc.stdout)
    finally:
        p.unlink(missing_ok=True)


def main() -> int:
    py = bench_python()
    ts = bench_ts()
    node_v = subprocess.check_output(["node", "--version"], text=True).strip()
    print(f"Environment: Python {platform.python_version()}, Node {node_v}, {platform.machine()} {platform.system()}")
    print("\n=== Python Engine Latency (20 rounds per capture) ===")
    for k, v in py.items():
        print(
            f"  {k:26s} n={v['samples']:5d} mean={v['meanMs']:.4f}ms "
            f"p50={v['p50Ms']:.4f}ms p95={v['p95Ms']:.4f}ms p99={v['p99Ms']:.4f}ms "
            f"({v['throughputFps']:,.0f} fps)"
        )
    print("\n=== TypeScript Engine Latency (20 rounds per capture) ===")
    for k, v in ts.items():
        print(
            f"  {k:26s} n={v['samples']:5d} mean={v['meanMs']:.4f}ms "
            f"p50={v['p50Ms']:.4f}ms p95={v['p95Ms']:.4f}ms p99={v['p99Ms']:.4f}ms "
            f"({v['throughputFps']:,.0f} fps)"
        )
    out_json = ROOT / "shared" / "fixtures" / "latest_benchmarks.json"
    out_json.write_text(
        json.dumps(
            {
                "pythonVersion": platform.python_version(),
                "nodeVersion": node_v,
                "platform": f"{platform.system()} {platform.machine()}",
                "python": py,
                "typescript": ts,
            },
            indent=2,
        )
        + "\n"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
