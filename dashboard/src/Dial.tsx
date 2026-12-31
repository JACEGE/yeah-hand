// SPDX-License-Identifier: GPL-3.0-or-later
// The horn of the servo as seen from the front, with its angle from the middle.
const at = (deg: number, r: number) => {
  const a = ((deg - 90) * Math.PI) / 180;
  return [120 + r * Math.cos(a), 120 + r * Math.sin(a)];
};

export function Dial({ angle }: { angle: number | null }) {
  return (
    <svg className="dial" viewBox="0 0 240 240" role="img" aria-label={angle === null ? "No motor" : `${Math.round(angle)} degrees`}>
      {Array.from({ length: 36 }, (_, i) => i * 10 - 170).map((deg) => {
        const major = deg % 30 === 0;
        const [x1, y1] = at(deg, major ? 90 : 96);
        const [x2, y2] = at(deg, 102);
        const [tx, ty] = at(deg, 114);
        return (
          <g key={deg}>
            <line className={major ? "major" : ""} x1={x1} y1={y1} x2={x2} y2={y2} />
            {deg % 90 === 0 && <text x={tx} y={ty + 4} textAnchor="middle">{deg}</text>}
          </g>
        );
      })}
      {angle !== null && (
        <g className="horn" transform={`rotate(${angle} 120 120)`}>
          <path d="M112 120 L116 34 L124 34 L128 120 Z" />
          <circle cx="120" cy="120" r="17" />
          <circle className="screw" cx="120" cy="120" r="5" />
        </g>
      )}
    </svg>
  );
}
