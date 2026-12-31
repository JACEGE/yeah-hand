// SPDX-License-Identifier: GPL-3.0-or-later
// One measured value over the last minute, like a strip of a chart recorder.
import { useLayoutEffect, useRef, useState } from "react";
import { HISTORY_MS, type Sample } from "./useHand";

type Props = {
  title: string;
  unit: string;
  samples: Sample[];
  value: (s: Sample) => number;
  min: number;
  max: number;
  ticks: number[];
  limit?: { at: number; label: string };
};

const HEIGHT = 132;
const LEFT = 40;
const TOP = 8;
const BOTTOM = 20;

export function StripChart({ title, unit, samples, value, min, max, ticks, limit }: Props) {
  const box = useRef<HTMLDivElement>(null);
  const [width, setWidth] = useState(600);
  const [mouse, setMouse] = useState<number | null>(null);

  useLayoutEffect(() => {
    const observer = new ResizeObserver(([entry]) => setWidth(entry.contentRect.width));
    observer.observe(box.current!);
    return () => observer.disconnect();
  }, []);

  const last = samples[samples.length - 1];
  const end = last?.time ?? 0;
  const x = (time: number) => LEFT + (1 - (end - time) / HISTORY_MS) * (width - LEFT - 6);
  const y = (v: number) => TOP + (1 - (Math.min(max, Math.max(min, v)) - min) / (max - min)) * (HEIGHT - TOP - BOTTOM);
  const path = samples.map((s, i) => `${i ? "L" : "M"}${x(s.time).toFixed(1)} ${y(value(s)).toFixed(1)}`).join("");
  const hit =
    mouse === null || !last
      ? null
      : samples.reduce((a, b) => (Math.abs(x(b.time) - mouse) < Math.abs(x(a.time) - mouse) ? b : a));
  const shown = hit ?? last;

  return (
    <section className="strip">
      <header>
        <h3>{title}</h3>
        <output>
          {shown ? Math.round(value(shown)) : "–"} {unit}
          {hit && <small> {Math.round((end - hit.time) / 1000)} s ago</small>}
        </output>
      </header>
      <div ref={box}>
        <svg
          width={width}
          height={HEIGHT}
          role="img"
          aria-label={`${title}, last 60 seconds`}
          onPointerMove={(e) => setMouse(e.clientX - e.currentTarget.getBoundingClientRect().left)}
          onPointerLeave={() => setMouse(null)}
        >
          {ticks.map((t) => (
            <g key={t}>
              <line className="grid" x1={LEFT} x2={width} y1={y(t)} y2={y(t)} />
              <text x={LEFT - 8} y={y(t) + 4} textAnchor="end">{t}</text>
            </g>
          ))}
          {[60, 40, 20, 0].map((s) => (
            <text key={s} x={LEFT + (1 - s / 60) * (width - LEFT - 6)} y={HEIGHT - 3} textAnchor={s === 0 ? "end" : s === 60 ? "start" : "middle"}>
              {s === 0 ? "now" : `−${s} s`}
            </text>
          ))}
          {limit && (
            <g>
              <line className="limit" x1={LEFT} x2={width} y1={y(limit.at)} y2={y(limit.at)} />
              <text className="limit-label" x={LEFT + 6} y={y(limit.at) + 14}>{limit.label}</text>
            </g>
          )}
          <path className="trace" d={path} />
          {hit && (
            <g>
              <line className="cross" x1={x(hit.time)} x2={x(hit.time)} y1={TOP} y2={HEIGHT - BOTTOM} />
              <circle className="dot" cx={x(hit.time)} cy={y(value(hit))} r={4} />
            </g>
          )}
        </svg>
      </div>
    </section>
  );
}
