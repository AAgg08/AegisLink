import React from "react";

export interface NisSample {
  nis: number;
  blocked: boolean;
}

interface NisSparklineProps {
  samples: NisSample[];
  gate: number;
}

export const NisSparkline: React.FC<NisSparklineProps> = ({ samples, gate }) => {
  const w = 230;
  const h = 54;
  const pad = 4;

  const last = samples.length > 0 ? samples[samples.length - 1] : null;
  const maxVal = Math.max(
    gate * 1.45,
    ...samples.map((s) => Math.min(s.nis, gate * 8))
  );

  // Use log-compressed vertical scale above gate so both 0.5 nominal and 44,000 spikes remain readable
  const mapY = (val: number): number => {
    const capped = Math.max(0, val);
    let norm: number;
    if (capped <= gate) {
      norm = (capped / gate) * 0.58;
    } else {
      const ratio = Math.log10(1 + (capped - gate) / gate) / Math.log10(1 + 200);
      norm = 0.58 + Math.min(0.42, ratio * 0.42);
    }
    return h - pad - norm * (h - pad * 2);
  };

  const gateY = mapY(gate);
  const stepX = samples.length > 1 ? (w - pad * 2) / (samples.length - 1) : 0;

  const pathD = samples
    .map((s, i) => {
      const x = pad + i * stepX;
      const y = mapY(Math.min(s.nis, maxVal * 500));
      return `${i === 0 ? "M" : "L"}${x.toFixed(1)},${y.toFixed(1)}`;
    })
    .join(" ");

  return (
    <div className="sparkline-overlay" aria-label="Kalman NIS Residual Sparkline">
      <div className="sparkline-head">
        <span>NIS RESIDUAL (χ² GATE {gate.toFixed(1)})</span>
        <span
          style={{
            color: last && last.nis > gate ? "#F43F5E" : "#14D990",
            fontWeight: 600,
          }}
        >
          {last ? last.nis.toFixed(last.nis > 99 ? 0 : 2) : "0.00"}
        </span>
      </div>
      <svg width="100%" viewBox={`0 0 ${w} ${h}`} style={{ display: "block" }}>
        <line
          x1={pad}
          y1={gateY}
          x2={w - pad}
          y2={gateY}
          stroke="#F43F5E"
          strokeWidth="1"
          strokeDasharray="3 3"
          opacity="0.7"
        />
        {pathD && (
          <path
            d={pathD}
            fill="none"
            stroke="#38BDF8"
            strokeWidth="1.4"
            strokeLinejoin="round"
          />
        )}
        {samples.map((s, i) =>
          s.blocked ? (
            <circle
              key={i}
              cx={pad + i * stepX}
              cy={mapY(s.nis)}
              r={2.5}
              fill="#F43F5E"
            />
          ) : null
        )}
      </svg>
    </div>
  );
};
