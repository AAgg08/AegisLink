import React, { useMemo, useState } from "react";
import type { Verdict } from "../engine/index.ts";

export interface InspectedEntry {
  id: number;
  verdict: Verdict;
  mutatedByteIndices: number[];
  baselineDecoded: Record<string, unknown> | null;
  note?: string;
}

interface InspectorPanelProps {
  entries: InspectedEntry[];
  selectedId: number | null;
  onSelect: (id: number) => void;
  onExportJsonl: () => void;
}

export const InspectorPanel: React.FC<InspectorPanelProps> = ({
  entries,
  selectedId,
  onSelect,
  onExportJsonl,
}) => {
  const [copied, setCopied] = useState(false);

  const selected = useMemo(() => {
    if (entries.length === 0) return null;
    if (selectedId !== null) {
      const found = entries.find((e) => e.id === selectedId);
      if (found) return found;
    }
    return entries[0];
  }, [entries, selectedId]);

  const hexTokens = useMemo(() => {
    if (!selected || !selected.verdict.rawHex) return [];
    return selected.verdict.rawHex.split(" ");
  }, [selected]);

  const badByteSet = useMemo(() => {
    const s = new Set<number>();
    if (!selected) return s;
    selected.verdict.corruptedByteIndices.forEach((i) => s.add(i));
    selected.mutatedByteIndices.forEach((i) => s.add(i));
    return s;
  }, [selected]);

  const diffEntries = useMemo(() => {
    if (!selected) return [];
    const cur = selected.verdict.decoded ?? {};
    const base = selected.baselineDecoded;
    const keys = Object.keys(cur).filter(
      (k) => !["misc", "addrType", "emitterCat", "emitterType", "flags", "tslc"].includes(k)
    );
    return keys.slice(0, 8).map((k) => {
      const curVal = cur[k];
      const baseVal = base ? base[k] : undefined;
      const changed = base !== null && baseVal !== undefined && String(baseVal) !== String(curVal);
      return {
        key: k,
        curVal: curVal === null || curVal === undefined ? "null" : String(curVal),
        baseVal: baseVal !== undefined ? String(baseVal) : null,
        changed,
      };
    });
  }, [selected]);

  const jsonString = useMemo(() => {
    if (!selected) return "";
    return JSON.stringify(selected.verdict, null, 2);
  }, [selected]);

  const handleCopy = () => {
    if (!jsonString) return;
    void navigator.clipboard?.writeText(jsonString);
    setCopied(true);
    setTimeout(() => setCopied(false), 1200);
  };

  return (
    <section className="inspector" aria-label="Wire Hex and Verdict Inspector">
      {/* Recent frames table */}
      <div className="insp-card">
        <div className="insp-head">
          <span>FRAME STREAM ({entries.length})</span>
          <button className="mini-btn" onClick={onExportJsonl} type="button">
            Export JSONL
          </button>
        </div>
        <div className="insp-body" style={{ padding: "4px 6px" }}>
          {entries.length === 0 ? (
            <div className="empty-hint">No frames ingested yet.</div>
          ) : (
            <table className="frame-table">
              <thead>
                <tr>
                  <th>t (s)</th>
                  <th>Msg</th>
                  <th>Verdict</th>
                  <th>Rule</th>
                  <th>NIS</th>
                </tr>
              </thead>
              <tbody>
                {entries.slice(0, 40).map((item) => {
                  const v = item.verdict;
                  const isSel = selected?.id === item.id;
                  return (
                    <tr
                      key={item.id}
                      className={`frame-row ${isSel ? "selected" : ""}`}
                      onClick={() => onSelect(item.id)}
                    >
                      <td>{(v.timestampMs / 1000).toFixed(1)}</td>
                      <td>{v.msgName}</td>
                      <td>
                        <span className={`badge ${v.verdict}`}>{v.verdict}</span>
                      </td>
                      <td
                        style={{
                          color: v.verdict === "PASS" ? "#5A6D82" : "#FF8499",
                        }}
                      >
                        {v.rule}
                      </td>
                      <td>
                        {v.nis !== null ? v.nis.toFixed(v.nis > 99 ? 0 : 1) : "—"}
                      </td>
                    </tr>
                  );
                })}
              </tbody>
            </table>
          )}
        </div>
      </div>

      {/* Raw Hex + Decoded Diff */}
      <div className="insp-card">
        <div className="insp-head">
          <span>
            WIRE HEX &amp; FIELD DIFF{" "}
            {selected ? `· ${selected.verdict.protocol.toUpperCase()} (${hexTokens.length} B)` : ""}
          </span>
          {selected?.note && (
            <span style={{ color: "#F43F5E", fontSize: "9px" }}>{selected.note}</span>
          )}
        </div>
        <div className="insp-body">
          {!selected ? (
            <div className="empty-hint">Select a frame or trigger an attack injector.</div>
          ) : (
            <>
              <div className="hex-grid" aria-label="Raw wire bytes">
                {hexTokens.map((tok, idx) => {
                  const isBad = badByteSet.has(idx);
                  const isFlag =
                    (selected.verdict.protocol === "gdl90" && (idx === 0 || idx === hexTokens.length - 1)) ||
                    (selected.verdict.protocol === "mavlink" && idx === 0);
                  return (
                    <span
                      key={idx}
                      title={`byte[${idx}] = 0x${tok}`}
                      className={`hex-byte ${isBad ? "bad" : isFlag ? "flag" : ""}`}
                    >
                      {tok}
                    </span>
                  );
                })}
              </div>
              {diffEntries.length > 0 ? (
                <div className="diff-list">
                  {diffEntries.map((d) => (
                    <div className="diff-row" key={d.key}>
                      <span className="diff-key">{d.key}</span>
                      <span className="diff-val">
                        {d.changed && d.baseVal !== null && (
                          <span className="old">{d.baseVal}</span>
                        )}
                        <span className={d.changed ? "new" : ""}>{d.curVal}</span>
                      </span>
                    </div>
                  ))}
                </div>
              ) : (
                <div className="diff-list">
                  <div className="diff-row">
                    <span className="diff-key">reason</span>
                    <span className="diff-val" style={{ color: "#FF8499" }}>
                      {selected.verdict.reason}
                    </span>
                  </div>
                </div>
              )}
            </>
          )}
        </div>
      </div>

      {/* JSON Verdict */}
      <div className="insp-card">
        <div className="insp-head">
          <span>
            STRUCTURED VERDICT{" "}
            {selected ? `· S${selected.verdict.stage} ${selected.verdict.verdict}` : ""}
          </span>
          <button className="mini-btn" onClick={handleCopy} type="button">
            {copied ? "Copied" : "Copy JSON"}
          </button>
        </div>
        <div className="insp-body">
          {!selected ? (
            <div className="empty-hint">Verdict JSON appears here.</div>
          ) : (
            <pre className="json-pre">{jsonString}</pre>
          )}
        </div>
      </div>
    </section>
  );
};
