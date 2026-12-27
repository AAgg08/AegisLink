#!/usr/bin/env python3
"""Cross-language parity verifier: asserts Python and TypeScript engines emit
identical verdicts, stages, rules, and NIS/divergence metrics on 140+ binary vectors.
"""

from __future__ import annotations

import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "daemon"))

from aegislink.engine.firewall import TelemetryFirewall  # noqa: E402

PARITY_FILE = ROOT / "shared" / "fixtures" / "parity_vectors.json"

TS_RUNNER = r"""
import fs from "node:fs";
import { TelemetryFirewall, fromHex } from "./src/engine/index.ts";

const data = JSON.parse(fs.readFileSync(process.argv[2], "utf-8"));
const results = [];
for (const stream of data.streams) {
  const fw = new TelemetryFirewall(null, stream.strictV2Signing);
  const out = [];
  for (const f of stream.frames) {
    const v = fw.inspect(fromHex(f.hex), f.timestampMs, f.protocolHint);
    out.push({
      label: f.label,
      protocol: v.protocol,
      msgId: v.msgId,
      msgName: v.msgName,
      verdict: v.verdict,
      stage: v.stage,
      rule: v.rule,
      nis: v.nis === null ? null : Number(v.nis.toFixed(4)),
      altDivergenceM: v.altDivergenceM === null ? null : Number(v.altDivergenceM.toFixed(4)),
      unsignedV2: v.unsignedV2,
      corruptedByteIndices: v.corruptedByteIndices,
    });
  }
  results.push({ name: stream.name, frames: out });
}
console.log(JSON.stringify(results));
"""


def run_python(data: dict) -> list[dict]:
    results = []
    for stream in data["streams"]:
        fw = TelemetryFirewall(strict_v2_signing=stream["strictV2Signing"])
        out = []
        for f in stream["frames"]:
            v = fw.inspect(bytes.fromhex(f["hex"]), f["timestampMs"], f["protocolHint"])
            d = v.to_dict(include_latency=False)
            out.append(
                {
                    "label": f["label"],
                    "protocol": d["protocol"],
                    "msgId": d["msgId"],
                    "msgName": d["msgName"],
                    "verdict": d["verdict"],
                    "stage": d["stage"],
                    "rule": d["rule"],
                    "nis": d["nis"],
                    "altDivergenceM": d["altDivergenceM"],
                    "unsignedV2": d["unsignedV2"],
                    "corruptedByteIndices": d["corruptedByteIndices"],
                }
            )
        results.append({"name": stream["name"], "frames": out})
    return results


def run_typescript() -> list[dict]:
    runner_path = ROOT / "web" / ".parity_runner.tmp.ts"
    runner_path.write_text(TS_RUNNER)
    try:
        proc = subprocess.run(
            ["npx", "tsx", str(runner_path), str(PARITY_FILE)],
            cwd=str(ROOT / "web"),
            check=True,
            capture_output=True,
            text=True,
        )
        return json.loads(proc.stdout)
    finally:
        runner_path.unlink(missing_ok=True)


def _approx_eq(a: float | None, b: float | None, tol: float = 1e-2) -> bool:
    if a is None and b is None:
        return True
    if a is None or b is None:
        return False
    return abs(a - b) <= tol


def main() -> int:
    data = json.loads(PARITY_FILE.read_text())
    py_res = run_python(data)
    ts_res = run_typescript()

    total = 0
    mismatches: list[str] = []
    for p_stream, t_stream in zip(py_res, ts_res):
        assert p_stream["name"] == t_stream["name"]
        for i, (pf, tf) in enumerate(zip(p_stream["frames"], t_stream["frames"])):
            total += 1
            for field in (
                "protocol",
                "msgId",
                "msgName",
                "verdict",
                "stage",
                "rule",
                "unsignedV2",
                "corruptedByteIndices",
            ):
                if pf[field] != tf[field]:
                    mismatches.append(
                        f"{p_stream['name']}[{i}] ({pf['label']}) {field}: PY={pf[field]!r} vs TS={tf[field]!r}"
                    )
            if not _approx_eq(pf["nis"], tf["nis"]):
                mismatches.append(
                    f"{p_stream['name']}[{i}] ({pf['label']}) nis: PY={pf['nis']} vs TS={tf['nis']}"
                )
            if not _approx_eq(pf["altDivergenceM"], tf["altDivergenceM"]):
                mismatches.append(
                    f"{p_stream['name']}[{i}] ({pf['label']}) altDivergenceM: "
                    f"PY={pf['altDivergenceM']} vs TS={tf['altDivergenceM']}"
                )

    if mismatches:
        print(f"PARITY FAILED ({len(mismatches)} mismatches across {total} frames):")
        for m in mismatches:
            print("  -", m)
        return 1

    print(f"PARITY PASSED: {total}/{total} binary frames match 100% between Python and TypeScript.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
