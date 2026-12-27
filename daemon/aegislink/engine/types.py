"""Structured telemetry verdict and decoded record types."""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, Literal

VerdictStatus = Literal["PASS", "QUARANTINE", "DROP"]
ProtocolKind = Literal["gdl90", "mavlink", "unknown"]


@dataclass
class Verdict:
    """Deterministic output emitted by TelemetryFirewall.inspect()."""

    frame_index: int
    timestamp_ms: int
    protocol: ProtocolKind
    msg_id: int | None
    msg_name: str
    verdict: VerdictStatus
    stage: int
    rule: str
    reason: str
    nis: float | None = None
    nis_gate: float | None = None
    alt_divergence_m: float | None = None
    latency_ms: float = 0.0
    unsigned_v2: bool = False
    raw_hex: str = ""
    corrupted_byte_indices: list[int] = field(default_factory=list)
    decoded: dict[str, Any] = field(default_factory=dict)

    def to_dict(self, include_latency: bool = True) -> dict[str, Any]:
        """Serialize verdict using canonical camelCase JSON schema shared with TypeScript."""
        return {
            "frameIndex": self.frame_index,
            "timestampMs": self.timestamp_ms,
            "protocol": self.protocol,
            "msgId": self.msg_id,
            "msgName": self.msg_name,
            "verdict": self.verdict,
            "stage": self.stage,
            "rule": self.rule,
            "reason": self.reason,
            "nis": round(self.nis, 4) if self.nis is not None else None,
            "nisGate": round(self.nis_gate, 4) if self.nis_gate is not None else None,
            "altDivergenceM": (
                round(self.alt_divergence_m, 4)
                if self.alt_divergence_m is not None
                else None
            ),
            "latencyMs": round(self.latency_ms, 4) if include_latency else 0.0,
            "unsignedV2": self.unsigned_v2,
            "rawHex": self.raw_hex,
            "corruptedByteIndices": list(self.corrupted_byte_indices),
            "decoded": self.decoded,
        }
