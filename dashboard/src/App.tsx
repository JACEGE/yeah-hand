// SPDX-License-Identifier: GPL-3.0-or-later
import { useCallback, useEffect, useRef, useState } from "react";
import { Dial } from "./Dial";
import { forgetPlace, Grip } from "./Grip";
import { StripChart } from "./StripChart";
import { type Link, type Sample, useHand } from "./useHand";

const FINGERS = ["Index", "Middle", "Ring", "Thumb flexion", "Thumb rotation", "Little"];
const STEPS = [-10, -5, 5, 10];
const LIMIT_MA = 500; // CURRENT_LIMIT in ServoTest.ino
const toAngle = (s: Sample) => ((s.pos - 2048) * 360) / 4096;

function linkText(link: Link, host: string) {
  if (link === "online") return `Connected to ${host}`;
  if (link === "refused") return "The board refused the token. Run wifi_setup.py again.";
  if (link === "no-token") return "Not set up. Run firmware/tools/wifi_setup.py first.";
  return `Looking for ${host} …`;
}

function saveCsv(samples: Sample[]) {
  const rows = samples.map((s) => [new Date(s.time).toISOString(), s.id, s.pos, s.mA, s.load, s.C, s.V].join(","));
  const url = URL.createObjectURL(new Blob([["time,motor,pos,mA,load,C,V", ...rows].join("\n")], { type: "text/csv" }));
  Object.assign(document.createElement("a"), { href: url, download: "last-minute.csv" }).click();
  URL.revokeObjectURL(url);
}

export function App() {
  const { host, link, busy, chosen, history, latest, samples, log, send, run, note } = useHand();
  const [running, setRunning] = useState(false);
  const stopCount = useRef(0);
  const [armed, setArmed] = useState(false);
  const [sweep, setSweep] = useState(30);
  const [newId, setNewId] = useState(1);
  const online = link === "online";
  const found = Object.keys(history).map(Number);
  const missing = FINGERS.map((_, i) => i + 1).filter((id) => !found.includes(id));
  const canAsk = online && !busy && !running;
  const canMove = canAsk && armed && latest !== null;

  const stop = useCallback(() => {
    stopCount.current++; // ends a running Open or Close
    if (!send("STOP")) note("STOP not sent, no connection: pull the 12 V plug", "stop");
  }, [send, note]);

  const chooseSpeed = (speed: number) => {
    const question = `${speed}° per second?\n\nThe motor turns on for a moment after STOP. Use this only with nothing attached to it.`;
    if (speed <= 60 || window.confirm(question)) send(`SPEED ${speed}`);
  };

  const runSweep = () => {
    // The thumb connector hits the frame in a sweep, and the board cannot know whether it is mounted.
    const question = `Move ${sweep}° to both sides?\n\nThe spool must be off. On the thumb rotation motor the thumb connector must be off too.`;
    if (window.confirm(question)) send(`SWEEP ${sweep}`);
  };

  useEffect(() => {
    const onKey = (e: KeyboardEvent) => {
      if (e.code !== "Space") return;
      e.preventDefault(); // also keeps Space from pressing a focused movement button
      if (!e.repeat) stop();
    };
    const swallow = (e: KeyboardEvent) => e.code === "Space" && e.preventDefault();
    window.addEventListener("keydown", onKey, true);
    window.addEventListener("keyup", swallow, true);
    return () => {
      window.removeEventListener("keydown", onKey, true);
      window.removeEventListener("keyup", swallow, true);
    };
  }, [stop]);

  useEffect(() => setArmed(false), [online, chosen]);

  return (
    <>
      <header className="top">
        <h1>Yeah Hand <span>test bench</span></h1>
        <p className={`link ${link}`} role="status">{linkText(link, host)}</p>
        <button className="stop" onClick={stop}>STOP<small>all motors, space bar</small></button>
      </header>

      <main>
        <section className="motor">
          <div className="motors">
            {FINGERS.map((name, i) => {
              const id = i + 1;
              const last = history[id]?.at(-1);
              return (
                <button key={id} aria-pressed={chosen === id} disabled={!canAsk || !found.includes(id)} onClick={() => send(`SERVO ${id}`)}>
                  <b>{id}</b> {name}
                  <span>{found.includes(id) ? (last ? `${last.mA} mA  ${last.C} °C` : "found") : "–"}</span>
                </button>
              );
            })}
          </div>
          {found.length > 1 && missing.length > 0 && (
            <p className="missing">Not found: {missing.join(", ")}. Check the cable, or whether two motors have the same ID.</p>
          )}
          <button className="wide" disabled={!canAsk} onClick={() => send("SCAN")}>Find motors</button>

          <h2>{latest ? `Motor ${latest.id}` : found.length > 1 ? "Choose a motor" : "No motor"} <span>{latest && FINGERS[latest.id - 1]}</span></h2>
          <Dial angle={latest && toAngle(latest)} />
          <p className="angle">{latest ? `${toAngle(latest).toFixed(1)}°` : "–"}<small>{busy ? "working" : "from the middle"}</small></p>

          <div className="row">
            <label htmlFor="finger">Motor ID</label>
            <select id="finger" value={newId} onChange={(e) => setNewId(+e.target.value)}>
              {FINGERS.map((name, i) => <option key={name} value={i + 1}>{i + 1} {name}</option>)}
            </select>
            <button disabled={!canAsk || !latest || found.length > 1} title="Connect only this one motor" onClick={() => window.confirm(`Give this motor the ID ${newId} (${FINGERS[newId - 1]})?`) && send(`ID ${newId}`) && (forgetPlace(latest!.id), forgetPlace(newId))}>Set ID</button>
          </div>
          <label className="arm">
            <input type="checkbox" checked={armed} disabled={!online || !latest} onChange={(e) => setArmed(e.target.checked)} />
            Motor {latest?.id} can turn freely, my hand is on the 12 V plug
          </label>

          <div className="steps">
            {STEPS.map((deg) => (
              <button key={deg} disabled={!canMove} onClick={() => send(deg > 0 ? `+${deg}` : `${deg}`)}>
                {deg > 0 ? `+${deg}°` : `−${-deg}°`}
              </button>
            ))}
          </div>

          <div className="row">
            <label htmlFor="sweep">Sweep both ways</label>
            <select id="sweep" value={sweep} onChange={(e) => setSweep(+e.target.value)}>
              {[15, 30, 60, 120].map((d) => <option key={d} value={d}>{d}°</option>)}
            </select>
            <button disabled={!canMove} onClick={runSweep}>Run</button>
          </div>
          <div className="row">
            <label htmlFor="speed">Speed</label>
            {latest && latest.speed === null ? (
              <span>needs new firmware</span>
            ) : (
              <select id="speed" value={latest?.speed ?? 10} disabled={!canAsk || !latest} onChange={(e) => chooseSpeed(+e.target.value)}>
                {[5, 10, 20, 30, 45, 60, 90, 120, 180].map((v) => <option key={v} value={v}>{v} °/s</option>)}
              </select>
            )}
          </div>
          <div className="row">
            <label htmlFor="force">Force</label>
            <select id="force" value={latest?.force ?? 10} disabled={!canAsk || !latest} onChange={(e) => send(`FORCE ${e.target.value}`)}>
              {[5, 10, 15, 20, 25, 30].map((f) => <option key={f} value={f}>{f} %</option>)}
            </select>
          </div>
          <div className="row">
            <span>This position is the middle</span>
            <button disabled={!canAsk || !latest} onClick={() => window.confirm("Store this position as the middle?") && send("CENTER") && forgetPlace(latest!.id)}>Store</button>
          </div>
        </section>

        <section className="record">
          <dl>
            <div><dt>Supply</dt><dd>{latest ? latest.V.toFixed(1) : "–"} V</dd></div>
            <div><dt>Temperature</dt><dd>{latest?.C ?? "–"} °C</dd></div>
            <div><dt>Peak, last minute</dt><dd>{samples.length ? Math.max(...samples.map((s) => s.mA)) : "–"} mA</dd></div>
            <div><dt>Position</dt><dd>{latest?.pos ?? "–"}</dd></div>
          </dl>
          <Grip names={FINGERS} online={online} busy={busy} found={found} latest={latest} stopCount={stopCount} run={run} note={note} onRunning={setRunning} />
          <StripChart title="Current" unit="mA" samples={samples} value={(s) => s.mA} min={0} max={600} ticks={[0, 200, 400, 600]}
            limit={{ at: LIMIT_MA, label: "board switches off at 500 mA" }} />
          <StripChart title="Load" unit="of 1000" samples={samples} value={(s) => s.load} min={0} max={1000} ticks={[0, 500, 1000]} />
          <StripChart title="Angle" unit="°" samples={samples} value={toAngle} min={-180} max={180} ticks={[-180, -90, 0, 90, 180]} />

          <div className="log">
            <header>
              <h3>Log</h3>
              <button disabled={!samples.length} onClick={() => saveCsv(samples)}>Save last minute as CSV</button>
            </header>
            <ol>
              {log.map((l) => (
                <li key={l.key} className={l.kind}><time>{l.time.toLocaleTimeString("de-DE")}</time>{l.text}</li>
              ))}
            </ol>
          </div>
        </section>
      </main>
    </>
  );
}
