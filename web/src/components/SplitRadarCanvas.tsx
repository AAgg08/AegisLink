import React, { useEffect, useRef } from "react";
import { NisSparkline, type NisSample } from "./NisSparkline.tsx";

export interface TrackPoint {
  lat: number;
  lon: number;
  altFt: number;
  headingDeg: number;
  speedKt: number;
  tsMs: number;
}

export interface TrafficTrack {
  icao: string;
  callsign: string;
  lat: number;
  lon: number;
  altFt: number;
  headingDeg: number;
  speedKt: number;
  alert?: boolean;
  quarantined?: boolean;
  rule?: string;
}

export interface QuarantinedMarker {
  id: number;
  lat: number;
  lon: number;
  rule: string;
  label: string;
  tsMs: number;
}

export interface RadarSceneState {
  protocol: "gdl90" | "mavlink";
  centerLat: number;
  centerLon: number;
  spanKm: number;
  ownshipTrail: TrackPoint[];
  ownshipCurrent: TrackPoint | null;
  traffic: TrafficTrack[];
  quarantined: QuarantinedMarker[];
  baroAltFt: number | null;
  gnssAltFt: number | null;
  hasTrafficAlert: boolean;
  hasAltAlert: boolean;
  nisSamples: NisSample[];
  nisGate: number;
}

interface SplitRadarCanvasProps {
  variant: "unguarded" | "protected";
  scene: RadarSceneState;
  liveHint?: React.ReactNode;
}

function projectToCanvas(
  lat: number,
  lon: number,
  centerLat: number,
  centerLon: number,
  pxPerKm: number,
  cx: number,
  cy: number
): [number, number] {
  const cosLat = Math.cos((centerLat * Math.PI) / 180);
  const dxKm = (lon - centerLon) * 111.32 * cosLat;
  const dyKm = (lat - centerLat) * 111.32;
  return [cx + dxKm * pxPerKm, cy - dyKm * pxPerKm];
}

function drawChevron(
  ctx: CanvasRenderingContext2D,
  x: number,
  y: number,
  headingDeg: number,
  size: number,
  color: string
): void {
  ctx.save();
  ctx.translate(x, y);
  ctx.rotate((headingDeg * Math.PI) / 180);
  ctx.beginPath();
  ctx.moveTo(0, -size);
  ctx.lineTo(size * 0.68, size * 0.72);
  ctx.lineTo(0, size * 0.36);
  ctx.lineTo(-size * 0.68, size * 0.72);
  ctx.closePath();
  ctx.fillStyle = color;
  ctx.fill();
  ctx.lineWidth = 1.1;
  ctx.strokeStyle = "#060A0E";
  ctx.stroke();
  ctx.restore();
}

export const SplitRadarCanvas: React.FC<SplitRadarCanvasProps> = ({
  variant,
  scene,
  liveHint,
}) => {
  const canvasRef = useRef<HTMLCanvasElement | null>(null);
  const hostRef = useRef<HTMLDivElement | null>(null);

  useEffect(() => {
    const canvas = canvasRef.current;
    const host = hostRef.current;
    if (!canvas || !host) return;

    const render = () => {
      const rect = host.getBoundingClientRect();
      const dpr = window.devicePixelRatio || 1;
      const w = Math.max(200, Math.floor(rect.width));
      const h = Math.max(180, Math.floor(rect.height));
      if (canvas.width !== Math.floor(w * dpr) || canvas.height !== Math.floor(h * dpr)) {
        canvas.width = Math.floor(w * dpr);
        canvas.height = Math.floor(h * dpr);
      }

      const ctx = canvas.getContext("2d");
      if (!ctx) return;
      ctx.setTransform(dpr, 0, 0, dpr, 0, 0);

      // Background
      ctx.fillStyle = "#060A0E";
      ctx.fillRect(0, 0, w, h);

      const cx = w * 0.5;
      const cy = h * 0.5;
      const pxPerKm = Math.min(w, h) / (scene.spanKm * 1.15);

      // Subtle concentric radar range rings
      const ringsKm = scene.protocol === "gdl90" ? [2, 4, 6] : [0.5, 1, 1.5, 2];
      ctx.save();
      ctx.font = '10px "IBM Plex Mono", monospace';
      for (const rKm of ringsKm) {
        const rPx = rKm * pxPerKm;
        ctx.beginPath();
        ctx.arc(cx, cy, rPx, 0, Math.PI * 2);
        ctx.strokeStyle = "rgba(42, 58, 76, 0.45)";
        ctx.lineWidth = 1;
        ctx.stroke();
        ctx.fillStyle = "#4A5E73";
        ctx.fillText(
          scene.protocol === "gdl90" ? `${rKm} km` : `${(rKm * 1000).toFixed(0)} m`,
          cx + 4,
          cy - rPx + 11
        );
      }

      // Crosshair axes
      ctx.strokeStyle = "rgba(42, 58, 76, 0.25)";
      ctx.beginPath();
      ctx.moveTo(cx, 8);
      ctx.lineTo(cx, h - 8);
      ctx.moveTo(8, cy);
      ctx.lineTo(w - 8, cy);
      ctx.stroke();

      // Context vector overlay (KDFW RWY 18R/18L or VTOL patrol orbit corridor)
      if (scene.protocol === "gdl90") {
        // KDFW Runway 18R localizer centerline & threshold ticks
        const [rwyTopX, rwyTopY] = projectToCanvas(
          33.015,
          -97.0403,
          scene.centerLat,
          scene.centerLon,
          pxPerKm,
          cx,
          cy
        );
        const [rwyThrX, rwyThrY] = projectToCanvas(
          32.911,
          -97.0403,
          scene.centerLat,
          scene.centerLon,
          pxPerKm,
          cx,
          cy
        );
        ctx.setLineDash([6, 5]);
        ctx.strokeStyle = "rgba(20, 217, 144, 0.28)";
        ctx.lineWidth = 1.2;
        ctx.beginPath();
        ctx.moveTo(rwyTopX, rwyTopY);
        ctx.lineTo(rwyThrX, rwyThrY);
        ctx.stroke();
        ctx.setLineDash([]);

        // Draw runway 18R & parallel 18L bars
        const [r18lX, r18lY] = projectToCanvas(
          32.911,
          -97.0226,
          scene.centerLat,
          scene.centerLon,
          pxPerKm,
          cx,
          cy
        );
        ctx.fillStyle = "rgba(142, 161, 181, 0.55)";
        ctx.fillRect(rwyThrX - 2, rwyThrY, 4, 24);
        ctx.fillRect(r18lX - 2, r18lY, 4, 22);
        ctx.fillStyle = "#6F8399";
        ctx.fillText("KDFW 18R", rwyThrX - 54, rwyThrY + 12);
        ctx.fillText("18L", r18lX + 6, r18lY + 12);
        ctx.fillText("LOC CRS 180°", rwyTopX - 80, Math.max(22, rwyTopY + 26));
      } else {
        // VTOL survey racetrack orbit corridor
        const [ocX, ocY] = projectToCanvas(
          33.145,
          -97.13,
          scene.centerLat,
          scene.centerLon,
          pxPerKm,
          cx,
          cy
        );
        const orbitPx = 0.48 * pxPerKm;
        ctx.setLineDash([5, 4]);
        ctx.strokeStyle = "rgba(20, 217, 144, 0.34)";
        ctx.lineWidth = 1.25;
        ctx.beginPath();
        ctx.arc(ocX, ocY, orbitPx, 0, Math.PI * 2);
        ctx.stroke();
        ctx.setLineDash([]);
        ctx.fillStyle = "#6F8399";
        ctx.fillText("ISR ORBIT · R=480m · 28 m/s", ocX - 78, ocY + 4);
      }

      // Draw ownship trail
      if (scene.ownshipTrail.length > 1) {
        ctx.beginPath();
        scene.ownshipTrail.forEach((pt, idx) => {
          const [px, py] = projectToCanvas(
            pt.lat,
            pt.lon,
            scene.centerLat,
            scene.centerLon,
            pxPerKm,
            cx,
            cy
          );
          if (idx === 0) ctx.moveTo(px, py);
          else ctx.lineTo(px, py);
        });
        ctx.strokeStyle =
          variant === "protected"
            ? "rgba(20, 217, 144, 0.85)"
            : scene.hasAltAlert || scene.hasTrafficAlert
              ? "rgba(245, 158, 11, 0.8)"
              : "rgba(56, 189, 248, 0.8)";
        ctx.lineWidth = 2;
        ctx.stroke();
      }

      // Draw traffic targets
      for (const tr of scene.traffic) {
        const [tx, ty] = projectToCanvas(
          tr.lat,
          tr.lon,
          scene.centerLat,
          scene.centerLon,
          pxPerKm,
          cx,
          cy
        );
        const clampedX = Math.max(20, Math.min(w - 20, tx));
        const clampedY = Math.max(20, Math.min(h - 20, ty));

        if (variant === "unguarded" && tr.alert) {
          // Collision alert vector directly toward ownship
          if (scene.ownshipCurrent) {
            const [ox, oy] = projectToCanvas(
              scene.ownshipCurrent.lat,
              scene.ownshipCurrent.lon,
              scene.centerLat,
              scene.centerLon,
              pxPerKm,
              cx,
              cy
            );
            ctx.beginPath();
            ctx.moveTo(ox, oy);
            ctx.lineTo(clampedX, clampedY);
            ctx.strokeStyle = "#F43F5E";
            ctx.lineWidth = 1.6;
            ctx.stroke();
          }
          ctx.beginPath();
          ctx.arc(clampedX, clampedY, 14, 0, Math.PI * 2);
          ctx.strokeStyle = "#F43F5E";
          ctx.lineWidth = 1.5;
          ctx.stroke();
          ctx.fillStyle = "rgba(244, 63, 94, 0.25)";
          ctx.fill();
          ctx.fillStyle = "#FF6B85";
          ctx.font = 'bold 10px "IBM Plex Mono", monospace';
          const aLabel = `TRAFFIC ALERT: ${tr.callsign}`;
          const aw = ctx.measureText(aLabel).width + 8;
          const ax = Math.max(8, Math.min(w - aw - 8, clampedX - aw * 0.5));
          const ay = Math.max(8, clampedY - 34);
          ctx.fillStyle = "rgba(38, 12, 19, 0.9)";
          ctx.fillRect(ax, ay, aw, 14);
          ctx.fillStyle = "#FF6B85";
          ctx.fillText(aLabel, ax + 4, ay + 10);
        } else {
          // Normal cooperative diamond
          ctx.save();
          ctx.translate(clampedX, clampedY);
          ctx.rotate(Math.PI / 4);
          ctx.fillStyle = "rgba(56, 189, 248, 0.18)";
          ctx.strokeStyle = "#38BDF8";
          ctx.lineWidth = 1.2;
          ctx.fillRect(-4.5, -4.5, 9, 9);
          ctx.strokeRect(-4.5, -4.5, 9, 9);
          ctx.restore();
          ctx.fillStyle = "#8EA1B5";
          ctx.font = '9.5px "IBM Plex Mono", monospace';
          ctx.fillText(
            `${tr.callsign || tr.icao} ${Math.round(tr.altFt)}ft`,
            clampedX + 8,
            clampedY + 3
          );
        }
      }

      // Draw ownship chevron & label underneath quarantine pills so rule pills remain readable
      if (scene.ownshipCurrent) {
        const own = scene.ownshipCurrent;
        const [ox, oy] = projectToCanvas(
          own.lat,
          own.lon,
          scene.centerLat,
          scene.centerLon,
          pxPerKm,
          cx,
          cy
        );
        const cxO = Math.max(16, Math.min(w - 16, ox));
        const cyO = Math.max(16, Math.min(h - 16, oy));

        // Velocity vector
        const vRad = ((own.headingDeg - 90) * Math.PI) / 180;
        ctx.strokeStyle =
          variant === "protected" ? "rgba(20, 217, 144, 0.6)" : "rgba(56, 189, 248, 0.6)";
        ctx.lineWidth = 1.4;
        ctx.beginPath();
        ctx.moveTo(cxO, cyO);
        ctx.lineTo(cxO + Math.cos(vRad) * 28, cyO + Math.sin(vRad) * 28);
        ctx.stroke();

        drawChevron(
          ctx,
          cxO,
          cyO,
          own.headingDeg,
          8.5,
          variant === "protected"
            ? "#14D990"
            : scene.hasAltAlert || scene.hasTrafficAlert
              ? "#F59E0B"
              : "#38BDF8"
        );

        const labelX = Math.max(10, Math.min(w - 120, cxO + 12));
        const labelY = Math.max(20, Math.min(h - 12, cyO + 6));
        ctx.fillStyle = "#E6EDF3";
        ctx.font = 'bold 10px "IBM Plex Mono", monospace';
        ctx.fillText(
          scene.protocol === "gdl90" ? "N482TX" : "VTOL-01",
          labelX,
          labelY
        );
        ctx.fillStyle = "#8EA1B5";
        ctx.font = '9.5px "IBM Plex Mono", monospace';
        ctx.fillText(
          `${Math.round(own.altFt)}ft · ${Math.round(own.speedKt)}kt`,
          labelX,
          labelY + 11
        );
      }

      // Draw quarantined markers on Protected scope (stagger overlapping pills for crisp readability)
      if (variant === "protected") {
        const placedPills: Array<{ x: number; y: number; w: number }> = [];
        const uniqueMarkers = scene.quarantined.slice(-4);
        for (const qm of uniqueMarkers) {
          const [qx, qy] = projectToCanvas(
            qm.lat,
            qm.lon,
            scene.centerLat,
            scene.centerLon,
            pxPerKm,
            cx,
            cy
          );
          const cxQ = Math.max(24, Math.min(w - 24, qx));
          const cyQ = Math.max(28, Math.min(h - 70, qy));

          // Leader line from true ownship if displaced
          if (scene.ownshipCurrent) {
            const [ox, oy] = projectToCanvas(
              scene.ownshipCurrent.lat,
              scene.ownshipCurrent.lon,
              scene.centerLat,
              scene.centerLon,
              pxPerKm,
              cx,
              cy
            );
            ctx.setLineDash([4, 4]);
            ctx.strokeStyle = "rgba(244, 63, 94, 0.7)";
            ctx.lineWidth = 1.1;
            ctx.beginPath();
            ctx.moveTo(ox, oy);
            ctx.lineTo(cxQ, cyQ);
            ctx.stroke();
            ctx.setLineDash([]);
          }

          // Dashed crimson quarantine reticle
          ctx.setLineDash([3, 3]);
          ctx.strokeStyle = "#F43F5E";
          ctx.lineWidth = 1.4;
          ctx.beginPath();
          ctx.arc(cxQ, cyQ, 11, 0, Math.PI * 2);
          ctx.stroke();
          ctx.setLineDash([]);

          // X mark
          ctx.beginPath();
          ctx.moveTo(cxQ - 5, cyQ - 5);
          ctx.lineTo(cxQ + 5, cyQ + 5);
          ctx.moveTo(cxQ + 5, cyQ - 5);
          ctx.lineTo(cxQ - 5, cyQ + 5);
          ctx.stroke();

          // Rule tag pill with vertical collision avoidance
          const tag = `QUARANTINED · ${qm.rule}`;
          ctx.font = 'bold 9px "IBM Plex Mono", monospace';
          const tw = ctx.measureText(tag).width + 8;
          const tx = Math.max(8, Math.min(w - tw - 8, cxQ - tw * 0.5));
          let ty = Math.max(8, cyQ - 28);
          for (let tries = 0; tries < 5; tries++) {
            const overlaps = placedPills.some(
              (p) => Math.abs(p.y - ty) < 16 && tx < p.x + p.w + 4 && tx + tw + 4 > p.x
            );
            if (!overlaps) break;
            ty = Math.max(8, ty - 17);
          }
          placedPills.push({ x: tx, y: ty, w: tw });
          ctx.fillStyle = "rgba(38, 12, 19, 0.96)";
          ctx.fillRect(tx, ty, tw, 14);
          ctx.strokeStyle = "rgba(244, 63, 94, 0.82)";
          ctx.lineWidth = 1;
          ctx.strokeRect(tx, ty, tw, 14);
          ctx.fillStyle = "#FF8499";
          ctx.fillText(tag, tx + 4, ty + 10);
        }
      }

      // Corner Altitude Cross-Check indicator
      if (scene.baroAltFt !== null || scene.gnssAltFt !== null) {
        const bx = 10;
        const by = h - 42;
        ctx.fillStyle = "rgba(10, 16, 22, 0.88)";
        ctx.fillRect(bx, by, 178, 34);
        ctx.strokeStyle =
          variant === "unguarded" && scene.hasAltAlert
            ? "#F43F5E"
            : "rgba(42, 58, 76, 0.85)";
        ctx.lineWidth = 1;
        ctx.strokeRect(bx, by, 178, 34);
        ctx.font = '9.5px "IBM Plex Mono", monospace';
        ctx.fillStyle = "#8EA1B5";
        ctx.fillText(
          `BARO ${scene.baroAltFt !== null ? `${Math.round(scene.baroAltFt)} ft` : "—"}`,
          bx + 7,
          by + 13
        );
        ctx.fillStyle =
          variant === "unguarded" && scene.hasAltAlert ? "#F43F5E" : "#14D990";
        ctx.fillText(
          `GNSS ${scene.gnssAltFt !== null ? `${Math.round(scene.gnssAltFt)} ft` : "—"}`,
          bx + 7,
          by + 27
        );
        if (variant === "unguarded" && scene.hasAltAlert) {
          ctx.fillStyle = "#F43F5E";
          ctx.font = 'bold 9px "IBM Plex Mono", monospace';
          ctx.fillText("MEACONING!", bx + 110, by + 27);
        }
      }

      ctx.restore();
    };

    render();
    const ro = new ResizeObserver(render);
    ro.observe(host);
    return () => ro.disconnect();
  }, [scene, variant]);

  const isAlert =
    variant === "unguarded"
      ? scene.hasTrafficAlert || scene.hasAltAlert
      : scene.quarantined.length > 0;

  return (
    <section
      className={`radar-pane ${isAlert && variant === "unguarded" ? "alert-active" : ""}`}
      aria-label={variant === "unguarded" ? "Unguarded EFB/GCS Radar" : "AegisLink Protected Radar"}
    >
      <div className="radar-pane-header">
        <div className="pane-title-group">
          <span className={`pane-title ${variant}`}>
            {variant === "unguarded"
              ? "LEFT · UNGUARDED EFB / GCS"
              : "RIGHT · AEGISLINK PROTECTED"}
          </span>
          <span
            className={`pane-status ${
              variant === "unguarded"
                ? isAlert
                  ? "danger"
                  : "warn"
                : scene.quarantined.length > 0
                  ? "safe"
                  : "safe"
            }`}
          >
            {variant === "unguarded"
              ? scene.hasTrafficAlert
                ? "FALSE TRAFFIC ALERT"
                : scene.hasAltAlert
                  ? "ALTITUDE CORRUPTED"
                  : "NO FIREWALL"
              : scene.quarantined.length > 0
                ? `${scene.quarantined.length} QUARANTINED`
                : "VERIFIED CORRIDOR"}
          </span>
        </div>
        <span className="pane-readout">
          {scene.ownshipCurrent
            ? `${scene.ownshipCurrent.lat.toFixed(4)}°, ${scene.ownshipCurrent.lon.toFixed(4)}°`
            : "AWAITING TELEMETRY"}
        </span>
      </div>
      <div className="canvas-host" ref={hostRef}>
        <canvas ref={canvasRef} className="radar-canvas" />
        {liveHint}
        {variant === "protected" && (
          <NisSparkline samples={scene.nisSamples} gate={scene.nisGate} />
        )}
      </div>
    </section>
  );
};
