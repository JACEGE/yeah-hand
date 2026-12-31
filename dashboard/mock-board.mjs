// SPDX-License-Identifier: GPL-3.0-or-later
// Imitates ServoTest with six servos (npm run mock 1: only one), to try the dashboard without hardware: npm run mock
// Then: VITE_HAND_HOST=localhost:8081 VITE_HAND_TOKEN=mock npm run dev
// "BLOCK" makes the next movement run into an obstacle.
import { WebSocketServer } from "ws";

const LIMIT_MA = 500;
const server = new WebSocketServer({ host: "127.0.0.1", port: 8081 });
const clients = new Map(); // socket -> time of the last message
const all = process.argv[2] === "1" ? [1] : [1, 2, 3, 4, 5, 6];
const places = Object.fromEntries(all.map((i) => [i, 2000 + i * 30]));
let found = [], turn = 0;
let pos = 2100, target = null, force = 10, speed = 10, id = -1, block = false, commander = null, sweep = [], ma = 0, blockedFor = 0;

const say = (text) => clients.forEach((_, ws) => ws.send(text));
const info = () => say(`Servo ${id}: position ${pos} (${Math.trunc(((pos - 2048) * 360) / 4096)} deg from the middle), 31 C, 12.1 V, force ${force} %`);
const data = () => say(`DATA id=${id} pos=${pos} mA=${Math.round(ma)} load=${Math.round(ma / 3)} C=31 V=12.1 force=${force} speed=${speed} moving=${target === null ? 0 : 1} chosen=1`);

function finish(reason) {
  target = null; sweep = []; block = false; blockedFor = 0;
  say(`Highest current ${Math.round(ma)} mA`);
  if (reason) say(reason);
  ma = 0;
  info();
  say("READY");
}

function command(text) {
  if (text === "BLOCK") { block = true; return say("READY"); }
  const step = /^([+-])(\d*)$/.exec(text);
  const choose = (n) => { if (id > 0) places[id] = pos; id = n; pos = places[n]; };
  if (text === "SCAN" || text === "INFO") {
    found = all;
    found.forEach((i) => say(`Found servo with ID ${i}`));
    if (found.length === 1) choose(1); else if (id < 0) say("More than one servo: choose with SERVO <id>");
    say(`SERVOS ${found.join(" ")}`);
  }
  if (text.startsWith("SERVO ")) { choose(Number(text.slice(6))); say(`OK, servo ${id}`); }
  if (id < 0) return say("READY");
  if (step) { target = pos + Math.trunc(((step[1] + (step[2] || 10)) * 4096) / 360); return; }
  if (text.startsWith("SWEEP ")) {
    const w = Math.trunc((Number(text.slice(6)) * 4096) / 360);
    sweep = [pos - w, pos]; target = pos + w; return;
  }
  if (text.startsWith("FORCE ")) { force = Number(text.slice(6)); say(`OK, force ${force} %`); }
  if (text.startsWith("SPEED ")) { speed = Number(text.slice(6)); say(`OK, speed ${speed} deg/s`); }
  if (text === "CENTER") { pos = 2048; say("OK, this position is now the middle"); }
  if (text === "STOP") say(`OK, torque off (${found.length} servos)`);
  if (text.startsWith("ID ")) { id = Number(text.slice(3)); say(`OK, the servo now has ID ${id}`); }
  if (text === "INFO" && id > 0) info();
  say("READY");
}

server.on("connection", (ws) => {
  ws.on("message", (raw) => {
    const text = raw.toString();
    if (!clients.has(ws)) {
      if (text !== "AUTH mock") { ws.send("ERR AUTH"); return ws.close(); }
      clients.set(ws, Date.now());
      return ws.send("OK AUTH");
    }
    clients.set(ws, Date.now());
    if (text === "PING") return ws.send("PONG");
    commander = ws;
    say(`> ${text}`);
    if (target !== null) return finish("STOPPED by you");
    command(text.toUpperCase());
  });
  ws.on("close", () => clients.delete(ws));
});

setInterval(() => {
  if (target === null) return;
  if (!(Date.now() - clients.get(commander) < 1500)) return finish("STOPPED: link lost");
  const left = target - pos;
  if (block && Math.abs(left) < 60) {
    ma += 60;
    if (ma >= LIMIT_MA) return finish("STOPPED: too much current");
    if (++blockedFor > 40) return finish("STOPPED: BLOCKED or too little force");
  } else {
    pos += Math.sign(left) * Math.min(Math.abs(left), Math.round((speed * 4096) / 360 / 20));
    ma = 90 + Math.random() * 40;
  }
  if (pos !== target) return;
  if (sweep.length) target = sweep.shift(); else finish();
}, 50);
setInterval(() => id >= 0 && target !== null && data(), 100);
setInterval(() => {
  if (target !== null || found.length === 0) return;
  const i = found[turn++ % found.length];
  if (i === id) return data();
  say(`DATA id=${i} pos=${places[i]} mA=0 load=0 C=${24 + i} V=12.1 force=${force} speed=${speed} moving=0 chosen=0`);
}, 60);
console.log("Mock board on ws://localhost:8081, token: mock");
