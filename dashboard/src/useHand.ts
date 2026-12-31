// SPDX-License-Identifier: GPL-3.0-or-later
// Connection to the board. The protocol is described in firmware/src/ServoTest/remote.h.
import { useCallback, useEffect, useRef, useState } from "react";

const HOST: string = import.meta.env.VITE_HAND_HOST ?? "yeahhand.local";
const TOKEN: string = import.meta.env.VITE_HAND_TOKEN ?? "";
const URL = `ws://${HOST.includes(":") ? HOST : `${HOST}:81`}/`;
const PING_MS = 300;
const SILENCE_MS = 3000;
export const HISTORY_MS = 60_000;

export type Sample = {
  time: number; id: number; pos: number; mA: number; load: number; C: number; V: number; force: number; moving: boolean;
  speed: number | null; // null: firmware without the SPEED command
  chosen: boolean; // the servo that movements go to
};
const NONE: Sample[] = [];
export type LogLine = { key: number; time: Date; text: string; kind: "sent" | "stop" | "info" };
export type Link = "connecting" | "online" | "refused" | "no-token";

function parseSample(text: string): Sample | null {
  const v = Object.fromEntries(text.slice(5).split(" ").map((part) => part.split("=")));
  const s = {
    time: Date.now(), id: +v.id, pos: +v.pos, mA: +v.mA, load: +v.load, C: +v.C, V: +v.V, force: +v.force,
    moving: v.moving === "1",
  };
  if (Object.values(s).some((x) => Number.isNaN(x))) return null;
  return { ...s, speed: v.speed ? +v.speed : null, chosen: v.chosen !== "0" };
}

export function useHand() {
  const [link, setLink] = useState<Link>(TOKEN ? "connecting" : "no-token");
  const [busy, setBusy] = useState(false);
  const [history, setHistory] = useState<Record<number, Sample[]>>({}); // by servo ID
  const [chosen, setChosen] = useState<number | null>(null);
  const [log, setLog] = useState<LogLine[]>([]);
  const socket = useRef<WebSocket | null>(null);
  const key = useRef(0);

  const note = useCallback((text: string, kind: LogLine["kind"]) => {
    setLog((old) => [{ key: key.current++, time: new Date(), text, kind }, ...old].slice(0, 200));
  }, []);

  useEffect(() => {
    if (!TOKEN) return;
    let closed = false;
    let retry = 0;
    let ping = 0;

    function open() {
      const ws = new WebSocket(URL);
      let authorised = false;
      let refused = false;
      let answersPings = false; // older firmware does not
      let lastMessage = Date.now();
      socket.current = null;
      ws.onopen = () => ws.send(`AUTH ${TOKEN}`);
      ws.onmessage = ({ data }) => {
        const text = String(data);
        lastMessage = Date.now();
        if (text === "PONG") {
          answersPings = true;
        } else if (text === "OK AUTH") {
          authorised = true;
          socket.current = ws;
          setBusy(false);
          setLink("online");
          note("Connected", "info");
        } else if (text === "ERR AUTH") {
          refused = true;
        } else if (text.startsWith("DATA ")) {
          const s = parseSample(text);
          if (s) {
            if (s.chosen) setChosen(s.id);
            setHistory((old) => ({ ...old, [s.id]: [...(old[s.id] ?? []).filter((o) => s.time - o.time < HISTORY_MS), s] }));
          }
        } else if (text.startsWith("SERVOS")) {
          const ids = text.split(" ").slice(1).map(Number);
          setHistory((old) => Object.fromEntries(ids.map((id) => [id, old[id] ?? []])));
          setChosen((old) => (old !== null && ids.includes(old) ? old : null));
        } else if (text.startsWith("> ")) {
          setBusy(true);
          note(text.slice(2), "sent");
        } else if (text === "READY") {
          setBusy(false);
        } else {
          note(text, /^(STOPPED|!!|FAILED|EMERGENCY)/.test(text) ? "stop" : "info");
        }
      };
      const lost = () => {
        ws.onclose = null;
        ws.onmessage = null;
        ws.close();
        onLost();
      };
      const onLost = () => {
        window.clearInterval(ping);
        socket.current = null;
        if (closed) return;
        if (authorised) note("Connection lost. The board stops a running movement by itself.", "stop");
        setLink(refused ? "refused" : "connecting");
        setHistory({});
        setChosen(null);
        retry = window.setTimeout(open, refused ? 5000 : 1500);
      };
      ws.onclose = onLost;
      ping = window.setInterval(() => {
        if (authorised && ws.readyState === WebSocket.OPEN) ws.send("PING");
        // Without power the board cannot say goodbye. close() alone would wait for its answer.
        if ((answersPings || receiving.current) && Date.now() - lastMessage > SILENCE_MS) lost();
      }, PING_MS);
      cleanup = () => ws.close();
    }

    let cleanup = () => {};
    open();
    return () => {
      closed = true;
      window.clearTimeout(retry);
      window.clearInterval(ping);
      cleanup();
    };
  }, [note]);

  const samples = (chosen !== null && history[chosen]) || NONE;
  const latest = samples.length > 0 ? samples[samples.length - 1] : null;
  const receiving = useRef(false);
  receiving.current = busy;

  const send = useCallback((command: string) => {
    if (socket.current?.readyState !== WebSocket.OPEN) return false;
    socket.current.send(command);
    return true;
  }, []);

  return { host: HOST, link, busy, chosen, history, latest, samples, log, send, note };
}
