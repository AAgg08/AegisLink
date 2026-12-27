export type VerdictStatus = "PASS" | "QUARANTINE" | "DROP";
export type ProtocolKind = "gdl90" | "mavlink" | "unknown";

export interface Verdict {
  frameIndex: number;
  timestampMs: number;
  protocol: ProtocolKind;
  msgId: number | null;
  msgName: string;
  verdict: VerdictStatus;
  stage: number;
  rule: string;
  reason: string;
  nis: number | null;
  nisGate: number | null;
  altDivergenceM: number | null;
  latencyMs: number;
  unsignedV2: boolean;
  rawHex: string;
  corruptedByteIndices: number[];
  decoded: Record<string, unknown>;
}

export interface CaptureRecord {
  timestampMs: number;
  raw: Uint8Array;
}

export interface CaptureFile {
  protocol: "gdl90" | "mavlink";
  flags: number;
  records: CaptureRecord[];
}
