// Command center page: talks to gcs/server.py over one websocket.
// Text messages are JSON {type, data}; binary messages are camera pictures (JPEG).
"use strict";
const $ = (id) => document.getElementById(id);
const S = { building: null, status: null, link: null, truth: null, maps: {}, imgs: {}, people: {}, path: {}, floor: 0, pickedFloor: null,
            view: { cx: 0, cy: 0, scale: 22 }, drag: null, stack: null, frames: [] };
let ws;

// ---------- connection ----------
function connect() {
  ws = new WebSocket(`ws://${location.host}/ws`); ws.binaryType = "blob";
  ws.onmessage = (e) => (typeof e.data === "string" ? onMessage(JSON.parse(e.data)) : onPicture(e.data));
  ws.onclose = () => { log({ kind: "error", text: "Lost the command center server; retrying..." }); setTimeout(connect, 2000); };
}
const send = (o) => ws && ws.readyState === 1 && ws.send(JSON.stringify(o));
const command = (text) => send({ type: "command", text });

function onMessage(m) {
  const d = m.data;
  switch (m.type) {
    case "buildings": $("building").innerHTML = d.map((b) => `<option>${b}</option>`).join("");
      if (S.building) $("building").value = S.building.name; else { $("building").value = d.includes("val_04") ? "val_04" : d[0]; send({ type: "building", building: $("building").value }); } break;
    case "reset": S.maps = {}; S.imgs = {}; S.people = {}; S.path = {}; showPeople(); draw(); break;
    case "building": setBuilding(d); break;
    case "status": onStatus(d); break;
    case "link": S.link = d; showLink(); break;
    case "map": S.maps[d.floor] = d; const im = new Image(); im.onload = () => { S.imgs[d.floor] = im; draw(); }; im.src = "data:image/png;base64," + d.png; showSeen(); break;
    case "person": if (d.gone) delete S.people[d.id]; else S.people[d.id] = d; showPeople(); draw(); break;
    case "event": log(d); if (d.kind === "person") showPeople(); break;
    case "truth": S.truth = d; showErr(); break;
    case "stack": showStack(d); break;
  }
}

// ---------- building and floors ----------
function setBuilding(b) {
  const fresh = !S.building || S.building.name !== b.name;
  S.building = b; $("building").value = b.name;
  if (fresh) { S.view.cx = (b.footprint[0] + b.footprint[2]) / 2; S.view.cy = (b.footprint[1] + b.footprint[3]) / 2; fitView(); }
  $("tabs").innerHTML = b.levels.map((_, k) => `<button data-f="${k}">${k === 0 ? "Ground" : "Floor " + k}</button>`).join("");
  $("searchFloors").innerHTML = b.levels.map((_, k) => `<button data-f="${k}">${k === 0 ? "Ground" : k}</button>`).join("");
  document.querySelectorAll("#searchFloors button").forEach((x) => (x.onclick = () => command(`search floor ${x.dataset.f}`))); showButtons();
  document.querySelectorAll("#tabs button").forEach((x) => (x.onclick = () => { S.pickedFloor = +x.dataset.f; $("follow").checked = false; draw(); }));
  draw();
}
const shownFloor = () => (S.pickedFloor !== null ? S.pickedFloor : S.floor);

function fitView() {
  const c = $("map"), f = S.building.footprint; S.view.scale = Math.min(c.clientWidth / (f[2] - f[0] + 10), c.clientHeight / (f[3] - f[1] + 8));
}

// ---------- buttons: the same text commands as typing them ----------
// Only what makes sense now can be pressed: take off on the ground, land in the air. The floor being searched is green.
function showButtons() {
  const up = S.stack && S.stack.state === "running" && S.status, flying = up && S.status.armed, m = up && /searching floors? ([\d and]+)/.exec(S.status.mission || ""), now = m ? m[1].match(/\d+/g) : [];
  $("takeoff").disabled = !up || flying; $("land").disabled = !flying;
  document.querySelectorAll("#searchFloors button").forEach((x) => { x.disabled = !up; x.classList.toggle("on", now.includes(x.dataset.f)); });
}

// ---------- status from the drone ----------
function onStatus(d) {
  S.status = d; S.floor = d.floor; S.heardAt = Date.now();
  if (d.armed || d.alt > 0.3) {
    const p = (S.path[d.floor] = S.path[d.floor] || []), last = p[p.length - 1];
    if (!last || Math.hypot(last[0] - d.x, last[1] - d.y) > 0.15) { p.push([d.x, d.y]); if (p.length > 6000) p.shift(); }
  }
  if ($("follow").checked) { S.pickedFloor = null; S.view.cx = d.x; S.view.cy = d.y; }
  $("sMode").textContent = d.mode; $("modeBadge").textContent = d.mode; $("mission").textContent = d.mission || "";
  $("sFloor").textContent = `${d.floor} · ${d.alt.toFixed(2)} m`; $("sPos").textContent = `${d.x.toFixed(2)}, ${d.y.toFixed(2)}`;
  $("sSpeed").textContent = `${d.speed.toFixed(2)} m/s`; $("sBat").textContent = `${d.battery.toFixed(0)}%`;
  const b = $("batBar"); b.style.width = d.battery + "%"; b.style.background = d.battery < 20 ? "var(--bad)" : d.battery < 40 ? "var(--warn)" : "var(--ok)";
  $("simSpeed").textContent = d.sim_speed ? d.sim_speed.toFixed(2) + "x" : "-";
  $("keys").style.display = d.mode === "teleop" ? "" : "none";
  showSeen(); showErr(); showButtons(); draw();
}
function showSeen() { const m = S.maps[S.floor]; $("sSeen").textContent = m ? `${m.seen_m2} m²` : "-"; }
function showErr() {
  if (!S.truth || !S.status || !$("truth").checked) { $("sErr").textContent = $("truth").checked ? "-" : "hidden"; return; }
  $("sErr").textContent = `${(100 * Math.hypot(S.truth.x - S.status.x, S.truth.y - S.status.y)).toFixed(0)} cm`; draw();
}
function showLink() {
  const l = S.link, q = Math.max(0, Math.min(1, l.quality)), bar = $("linkBar");
  bar.style.width = q * 100 + "%"; bar.style.background = !l.connected ? "var(--bad)" : q < 0.35 ? "var(--warn)" : "var(--ok)";
  $("linkText").textContent = l.connected ? `${(q * 100).toFixed(0)}% · ${l.mbps.toFixed(1)} Mb/s · loss ${(l.packet_loss * 100).toFixed(0)}%` : "LOST";
  const w = l.waiting || {}; $("sRadio").textContent = l.connected ? `waiting: ${Object.entries(w).filter(([, n]) => n).map(([k, n]) => k + " " + n).join(", ") || "nothing"}` : "link lost: drone carries on";
}
function showStack(d) {
  S.stack = d; const names = { sim: "simulator", lio: "FAST-LIO2", fm: "floor mgr", px4: "to PX4", people: "people", radio: "radio", commander: "commander" };
  $("dots").innerHTML = Object.entries(d.alive).map(([k, on]) => `<span><span class="dot ${on ? "on" : ""}"></span>${names[k]}</span>`).join("") + `<span>· ${d.state}</span>`;
  $("start").disabled = d.state !== "stopped"; $("stop").disabled = d.state === "stopped"; $("building").disabled = d.state !== "stopped"; showButtons();
}

// ---------- camera ----------
let camURL = null;
function onPicture(blob) {
  const url = URL.createObjectURL(blob); $("cam").src = url; if (camURL) URL.revokeObjectURL(camURL); camURL = url;
  const t = Date.now(); S.frames.push(t); while (S.frames.length && t - S.frames[0] > 3000) S.frames.shift();
}
setInterval(() => {
  const t = Date.now(), last = S.frames[S.frames.length - 1];
  $("camLost").style.display = !last || t - last > 2500 ? "flex" : "none";
  $("camRate").textContent = S.frames.length ? `${(S.frames.length / 3).toFixed(1)} pictures/s` : "";
}, 500);

// ---------- people ----------
function showPeople() {
  const list = Object.values(S.people).sort((a, b) => a.t - b.t);
  $("peopleCount").textContent = `${list.length}`;
  $("people").innerHTML = list.map((p) => `<div class="person" data-id="${p.id}">${p.jpg ? `<img src="data:image/jpeg;base64,${p.jpg}">` : ""}
      <div><b>Person ${p.id}</b> · floor ${p.floor}<br>x ${p.x.toFixed(2)}, y ${p.y.toFixed(2)} · ${p.sightings} views · ${(100 * p.best_conf).toFixed(0)}% sure</div></div>`).join("");
  document.querySelectorAll(".person").forEach((el) => (el.onclick = () => { const p = S.people[el.dataset.id]; S.pickedFloor = p.floor; $("follow").checked = false; S.view.cx = p.x; S.view.cy = p.y; draw(); }));
}

// ---------- map ----------
function draw() {
  const c = $("map"), W = c.clientWidth, H = c.clientHeight, dpr = window.devicePixelRatio || 1;
  if (c.width !== W * dpr || c.height !== H * dpr) { c.width = W * dpr; c.height = H * dpr; }
  const g = c.getContext("2d"); g.setTransform(dpr, 0, 0, dpr, 0, 0); g.fillStyle = "#101419"; g.fillRect(0, 0, W, H);
  if (!S.building) return;
  const k = shownFloor(), v = S.view, sx = (x) => (x - v.cx) * v.scale + W / 2, sy = (y) => (v.cy - y) * v.scale + H / 2, m = v.scale;
  document.querySelectorAll("#tabs button").forEach((x) => x.classList.toggle("sel", +x.dataset.f === k));
  // grid every 5 m
  g.strokeStyle = "#1a2028"; g.lineWidth = 1; const x0 = Math.floor((v.cx - W / 2 / m) / 5) * 5, y0 = Math.floor((v.cy - H / 2 / m) / 5) * 5;
  for (let x = x0; x < v.cx + W / 2 / m; x += 5) { g.beginPath(); g.moveTo(sx(x), 0); g.lineTo(sx(x), H); g.stroke(); }
  for (let y = y0; y < v.cy + H / 2 / m; y += 5) { g.beginPath(); g.moveTo(0, sy(y)); g.lineTo(W, sy(y)); g.stroke(); }
  // the map picture of this floor
  const mp = S.maps[k], im = S.imgs[k];
  if (mp && im) { g.imageSmoothingEnabled = false; g.drawImage(im, sx(mp.x0), sy(mp.y0 + mp.h * mp.res), mp.w * mp.res * m, mp.h * mp.res * m); }
  // building outline (the operator's geofence) and start mark
  const f = S.building.footprint; g.setLineDash([6, 5]); g.strokeStyle = "#4a5566"; g.strokeRect(sx(f[0]), sy(f[3]), (f[2] - f[0]) * m, (f[3] - f[1]) * m); g.setLineDash([]);
  const st = S.building.start; g.strokeStyle = "#f5b041"; g.lineWidth = 2; g.strokeRect(sx(st[0]) - 6, sy(st[1]) - 6, 12, 12); g.fillStyle = "#f5b041"; g.font = "11px system-ui"; g.fillText("start", sx(st[0]) + 9, sy(st[1]) + 4);
  // frontiers
  if (mp && S.status && k === S.floor) { g.fillStyle = "#3fd0e0"; for (const [x, y] of mp.frontiers) { g.beginPath(); g.arc(sx(x), sy(y), 3.5, 0, 7); g.fill(); } }
  // path flown on this floor
  const p = S.path[k] || []; if (p.length > 1) { g.strokeStyle = "rgba(79,163,255,.75)"; g.lineWidth = 2; g.beginPath(); p.forEach(([x, y], i) => (i ? g.lineTo(sx(x), sy(y)) : g.moveTo(sx(x), sy(y)))); g.stroke(); }
  // real people (debug overlay)
  if ($("real").checked) for (const r of S.building.real_people) if (r.floor === k) {
    g.strokeStyle = "#3ecf8e"; g.lineWidth = 2; g.beginPath(); g.arc(sx(r.x), sy(r.y), 0.35 * m, 0, 7); g.stroke(); g.fillStyle = "#3ecf8e"; g.fillText(`${r.id} ${r.pose}`, sx(r.x) + 0.4 * m, sy(r.y) - 0.4 * m);
  }
  // people found
  for (const q of Object.values(S.people)) if (q.floor === k) {
    g.fillStyle = "#ff5c5c"; g.beginPath(); g.arc(sx(q.x), sy(q.y), Math.max(5, 0.3 * m), 0, 7); g.fill();
    g.fillStyle = "#fff"; g.font = "bold 11px system-ui"; g.fillText(`P${q.id}`, sx(q.x) + Math.max(7, 0.35 * m), sy(q.y) + 4);
  }
  // true position (debug) and the drone
  if ($("truth").checked && S.truth && S.status && S.status.floor === k) arrow(g, sx(S.truth.x), sy(S.truth.y), S.truth.yaw, "rgba(255,255,255,.9)", false, m);
  if (S.status && S.status.floor === k) arrow(g, sx(S.status.x), sy(S.status.y), S.status.yaw, stale() ? "#8a94a6" : "#4fa3ff", true, m);   // grey: last known place, no news
  // scale bar
  g.fillStyle = "#8a94a3"; g.fillRect(W - 20 - 5 * m, H - 18, 5 * m, 3); g.font = "11px system-ui"; g.fillText("5 m", W - 20 - 5 * m, H - 24);
}
function arrow(g, x, y, yaw, color, fill, m) {
  const r = Math.max(9, 0.45 * m); g.save(); g.translate(x, y); g.rotate(-yaw);
  g.beginPath(); g.moveTo(r, 0); g.lineTo(-r * 0.7, r * 0.6); g.lineTo(-r * 0.35, 0); g.lineTo(-r * 0.7, -r * 0.6); g.closePath();
  if (fill) { g.fillStyle = color; g.fill(); g.strokeStyle = "#0b0e12"; g.lineWidth = 1.5; g.stroke(); } else { g.strokeStyle = color; g.lineWidth = 2; g.setLineDash([3, 3]); g.stroke(); }
  g.restore();
}
// pan with the mouse, zoom with the wheel
const cv = $("map");
cv.onmousedown = (e) => { S.drag = [e.clientX, e.clientY, S.view.cx, S.view.cy]; $("follow").checked = false; cv.style.cursor = "grabbing"; };
window.onmouseup = () => { S.drag = null; cv.style.cursor = "grab"; };
window.onmousemove = (e) => { if (!S.drag) return; S.view.cx = S.drag[2] - (e.clientX - S.drag[0]) / S.view.scale; S.view.cy = S.drag[3] + (e.clientY - S.drag[1]) / S.view.scale; draw(); };
cv.onwheel = (e) => { e.preventDefault(); S.view.scale = Math.max(4, Math.min(160, S.view.scale * (e.deltaY < 0 ? 1.15 : 1 / 1.15))); draw(); };
window.onresize = draw;
["truth", "real", "follow"].forEach((id) => ($(id).onchange = () => { if (id === "follow" && $(id).checked) S.pickedFloor = null; showErr(); draw(); }));

// ---------- mission log ----------
function log(e) {
  const el = document.createElement("div"); el.className = "k-" + e.kind;
  const t = e.t === null || e.t === undefined ? new Date().toLocaleTimeString() : `${e.t.toFixed(0)} s`;
  el.innerHTML = `<span class="t">${t}</span>`; el.appendChild(document.createTextNode(e.text));
  const box = $("log"), atEnd = box.scrollTop + box.clientHeight >= box.scrollHeight - 20; box.appendChild(el);
  while (box.children.length > 400) box.removeChild(box.firstChild);
  if (atEnd) box.scrollTop = box.scrollHeight;
}

// ---------- controls ----------
$("send").onclick = () => { const t = $("cmd").value.trim(); if (t) { command(t); $("cmd").value = ""; if (/teleop|manual/i.test(t)) $("cmd").blur(); } };      // teleop: the keys must reach the drone, not the text box
$("cmd").onkeydown = (e) => { if (e.key === "Enter") $("send").onclick(); };
$("takeoff").onclick = () => command("take off"); $("land").onclick = () => command("land");
$("start").onclick = () => send({ type: "start", building: $("building").value });
$("stop").onclick = () => { if (confirm("Stop the simulator and all programs?")) send({ type: "stop" }); };
$("building").onchange = () => send({ type: "building", building: $("building").value });

// teleop keys: sent 10 times a second while a key is held; the drone stops by itself 0.6 s after the last one
const held = new Set(), KEYS = "wasdqerf";
const inText = () => document.activeElement && document.activeElement.tagName === "INPUT";
window.onkeydown = (e) => {
  if (inText()) return; const k = e.key.toLowerCase();
  if (k === " ") { e.preventDefault(); command("hold"); return; }
  if (KEYS.includes(k)) { held.add(k); showKeys(); }
};
window.onkeyup = (e) => { const k = e.key.toLowerCase(); if (held.delete(k)) { showKeys(); sendKeys(); } };
window.onblur = () => { held.clear(); showKeys(); };
function sendKeys() {
  const h = (a, b) => (held.has(a) ? 1 : 0) - (held.has(b) ? 1 : 0);
  send({ type: "teleop", vx: h("w", "s"), vy: h("a", "d"), vz: h("r", "f"), wz: h("q", "e") });
}
function showKeys() { document.querySelectorAll("#keys kbd").forEach((x) => x.classList.toggle("down", held.has(x.textContent.toLowerCase()))); }
setInterval(() => { if (held.size && S.status && S.status.mode === "teleop") sendKeys(); }, 100);

connect(); draw();

// ---------- no news from the drone (radio dead zone): say so instead of showing old numbers as live ----------
function stale() { return S.heardAt && Date.now() - S.heardAt > 3000; }
setInterval(() => {
  if (!S.heardAt) return;
  const n = (Date.now() - S.heardAt) / 1000, old = n > 3;
  $("sHeard").textContent = old ? `${n.toFixed(0)} s ago` : "now"; $("sHeard").style.color = old ? "var(--warn)" : "";
  $("modeBadge").textContent = old ? `${S.status.mode} · no news ${n.toFixed(0)} s (weak link)` : S.status.mode;
  $("modeBadge").style.color = old ? "var(--warn)" : "";
  if (old) draw();
}, 1000);
