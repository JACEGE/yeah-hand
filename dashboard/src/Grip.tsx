// SPDX-License-Identifier: GPL-3.0-or-later
// Saved open and closed positions, and one button that moves the ticked motors there, one after the other.
import { type RefObject, useEffect, useState } from "react";
import type { Answer, Sample } from "./useHand";

type Place = { open?: number; closed?: number; use?: boolean };
type Places = Record<number, Place>;
type Props = {
  names: string[];
  online: boolean;
  busy: boolean;
  found: number[];
  latest: Sample | null;
  stopCount: RefObject<number>; // goes up at once with every STOP
  run: (command: string) => Promise<Answer>;
  note: (text: string, kind: "info" | "stop") => void;
  onRunning: (running: boolean) => void;
};

const STORE = "yeah-hand-places";
const CLOSE_ORDER = [1, 2, 3, 6, 4, 5]; // fingers first, then the thumb; opening goes the other way
const MAX_STEP = 45; // MAX_STEP_DEG in ServoTest.ino
const MAX_SPEED = 60;
const angle = (pos: number) => `${Math.round(((pos - 2048) * 360) / 4096)}°`;

function load(): Places {
  try {
    return JSON.parse(localStorage.getItem(STORE) ?? "{}");
  } catch {
    return {};
  }
}

export function forgetPlace(id: number) {
  const places = load();
  delete places[id];
  localStorage.setItem(STORE, JSON.stringify(places));
  window.dispatchEvent(new Event(STORE));
}

export function Grip({ names, online, busy, found, latest, stopCount, run, note, onRunning }: Props) {
  const [places, setPlaces] = useState(load);
  const [clear, setClear] = useState(false);
  const [running, setRunning] = useState(false);

  useEffect(() => {
    const reload = () => setPlaces(load());
    window.addEventListener(STORE, reload);
    return () => window.removeEventListener(STORE, reload);
  }, []);
  useEffect(() => {
    if (!online) setClear(false);
  }, [online]);

  const change = (id: number, part: Place) => {
    const next = { ...load(), [id]: { ...load()[id], ...part } };
    localStorage.setItem(STORE, JSON.stringify(next));
    setPlaces(next);
  };

  /// Moves one motor to a saved position in steps. Rounds down, so it never goes past it.
  async function moveTo(id: number, target: number, stopped: () => boolean): Promise<boolean> {
    const position = ({ ok, lines }: Answer) => {
      const text = lines.map((l) => /^Servo (\d+): position (\d+)/.exec(l)).find((m) => m && +m[1] === id);
      return ok && text ? +text[2] : null;
    };
    if (stopped() || !(await run(`SERVO ${id}`)).ok) return false;
    if (stopped()) return false;
    let pos = position(await run("INFO"));
    while (pos !== null) {
      const left = target - pos;
      const deg = Math.floor((Math.abs(left) * 360) / 4096);
      if (deg < 1) return true;
      if (stopped()) return false;
      const step = Math.min(deg, MAX_STEP);
      const next = position(await run(`${left > 0 ? "+" : "-"}${step}`));
      // It has to come closer, otherwise something is wrong.
      if (next !== null && Math.abs(target - next) >= Math.abs(left)) return false;
      pos = next;
    }
    return false;
  }

  async function go(goal: "open" | "closed") {
    const before = stopCount.current;
    const stopped = () => stopCount.current !== before;
    const ids = CLOSE_ORDER.filter((id) => ready(id) && places[id].use);
    if (goal === "open") ids.reverse();
    setRunning(true);
    onRunning(true);
    for (const id of ids) {
      if (await moveTo(id, places[id][goal]!, stopped)) continue;
      note(`Stopped at motor ${id}. The other motors were not moved any more.`, "stop");
      break;
    }
    setRunning(false);
    onRunning(false);
  }

  const ready = (id: number) => found.includes(id) && places[id]?.open !== undefined && places[id]?.closed !== undefined;
  const tooFast = (latest?.speed ?? 0) > MAX_SPEED;
  const canGo = online && !busy && !running && clear && !tooFast && names.some((_, i) => ready(i + 1) && places[i + 1].use);
  const canSave = online && !busy && !running && latest !== null;

  return (
    <section className="grip">
      <header>
        <h3>Open and close</h3>
        <div>
          <button disabled={!canSave} onClick={() => change(latest!.id, { open: latest!.pos, use: true })}>
            Save motor {latest?.id ?? "–"} as open
          </button>
          <button disabled={!canSave} onClick={() => change(latest!.id, { closed: latest!.pos, use: true })}>
            Save motor {latest?.id ?? "–"} as closed
          </button>
        </div>
      </header>
      <ul>
        {names.map((name, i) => {
          const id = i + 1;
          const p = places[id] ?? {};
          return (
            <li key={id}>
              <label>
                <input type="checkbox" checked={!!p.use && ready(id)} disabled={!ready(id) || running} onChange={(e) => change(id, { use: e.target.checked })} />
                <b>{id}</b> {name}
              </label>
              <span>open {p.open === undefined ? "–" : angle(p.open)}</span>
              <span>closed {p.closed === undefined ? "–" : angle(p.closed)}</span>
            </li>
          );
        })}
      </ul>
      <label className="arm">
        <input type="checkbox" checked={clear} disabled={!online || running} onChange={(e) => setClear(e.target.checked)} />
        Nothing is in the way, my hand is on the 12 V plug
      </label>
      <div className="go">
        <button disabled={!canGo} onClick={() => go("open")}>Open</button>
        <button disabled={!canGo} onClick={() => go("closed")}>Close</button>
        {tooFast && <span>Set the speed to {MAX_SPEED} °/s or less</span>}
      </div>
    </section>
  );
}
