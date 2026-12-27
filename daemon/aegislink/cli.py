"""Command-line interface `aegislink-cli` for live bridging, replay, and benchmarking."""

from __future__ import annotations

import argparse
import asyncio
import json
import logging
import socket
import statistics
import time
from pathlib import Path

from .bridge import TelemetryBridge
from .engine.firewall import TelemetryFirewall
from .fixtures import read_capture


def _cmd_bridge(args: argparse.Namespace) -> int:
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    bridge = TelemetryBridge(
        host=args.host,
        gdl90_port=args.gdl90_port,
        mavlink_port=args.mavlink_port,
        ws_port=args.ws_port,
        strict_v2_signing=args.strict_v2_signing,
    )
    try:
        asyncio.run(bridge.serve_forever())
    except KeyboardInterrupt:
        return 0
    return 0


def _cmd_replay(args: argparse.Namespace) -> int:
    capture = read_capture(Path(args.capture))
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    target_port = args.port or (4000 if capture.protocol == "gdl90" else 14550)
    prev_ts: int | None = None
    sent = 0
    try:
        for rec in capture.records:
            if args.speed > 0 and prev_ts is not None:
                delay = max(0.0, (rec.timestamp_ms - prev_ts) / 1000.0 / args.speed)
                time.sleep(min(delay, 2.0))
            sock.sendto(rec.raw, (args.host, target_port))
            prev_ts = rec.timestamp_ms
            sent += 1
    finally:
        sock.close()
    print(f"Sent {sent} {capture.protocol.upper()} frames to udp://{args.host}:{target_port}")
    return 0


def _cmd_inspect(args: argparse.Namespace) -> int:
    capture = read_capture(Path(args.capture))
    fw = TelemetryFirewall(strict_v2_signing=args.strict_v2_signing)
    latencies: list[float] = []
    for rec in capture.records:
        v = fw.inspect(rec.raw, rec.timestamp_ms, protocol_hint=capture.protocol)
        latencies.append(v.latency_ms)
        if args.jsonl:
            print(json.dumps(v.to_dict()))
    lat_sorted = sorted(latencies)
    p50 = statistics.median(lat_sorted)
    p95 = lat_sorted[int(0.95 * (len(lat_sorted) - 1))]
    p99 = lat_sorted[int(0.99 * (len(lat_sorted) - 1))]
    summary = {
        "protocol": capture.protocol,
        "frames": fw.total_inspected,
        "passed": fw.total_passed,
        "quarantined": fw.total_quarantined,
        "dropped": fw.total_dropped,
        "p50Ms": round(p50, 4),
        "p95Ms": round(p95, 4),
        "p99Ms": round(p99, 4),
    }
    print(json.dumps(summary, indent=2))
    return 0


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog="aegislink-cli",
        description="AegisLink dual-use GDL-90 + MAVLink deterministic telemetry firewall",
    )
    sub = parser.add_subparsers(dest="command", required=True)

    p_bridge = sub.add_parser("bridge", help="Run live UDP :4000/:14550 + WebSocket :8765 daemon")
    p_bridge.add_argument("--host", default="127.0.0.1")
    p_bridge.add_argument("--gdl90-port", type=int, default=4000)
    p_bridge.add_argument("--mavlink-port", type=int, default=14550)
    p_bridge.add_argument("--ws-port", type=int, default=8765)
    p_bridge.add_argument("--strict-v2-signing", action="store_true")
    p_bridge.set_defaults(func=_cmd_bridge)

    p_replay = sub.add_parser("replay", help="Stream a .bin capture over localhost UDP")
    p_replay.add_argument("capture", help="Path to AGLF .bin capture file")
    p_replay.add_argument("--host", default="127.0.0.1")
    p_replay.add_argument("--port", type=int, default=0)
    p_replay.add_argument("--speed", type=float, default=1.0)
    p_replay.set_defaults(func=_cmd_replay)

    p_inspect = sub.add_parser("inspect", help="Run firewall offline on a .bin capture")
    p_inspect.add_argument("capture", help="Path to AGLF .bin capture file")
    p_inspect.add_argument("--strict-v2-signing", action="store_true")
    p_inspect.add_argument("--jsonl", action="store_true")
    p_inspect.set_defaults(func=_cmd_inspect)

    args = parser.parse_args(argv)
    return args.func(args)


if __name__ == "__main__":
    raise SystemExit(main())
