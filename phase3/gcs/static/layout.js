// Panels you can arrange: press "Edit layout", drag a panel by its title bar, resize it from the blue corner,
// hide it with x and bring it back with "Show panel". The layout is kept in this browser (localStorage).
// Every place and size is in % of the board, so the layout follows the window size.
// To change the layout everyone starts with, edit DEFAULT below (x, y = top-left corner; w, h = size; all in %).
(() => {
  const DEFAULT = {
    map:     { x: 0,    y: 0,    w: 60,   h: 72 },
    camera:  { x: 60.5, y: 0,    w: 39.5, h: 39 },
    control: { x: 60.5, y: 40,   w: 39.5, h: 23 },
    people:  { x: 60.5, y: 64,   w: 39.5, h: 36 },
    status:  { x: 0,    y: 73,   w: 30,   h: 27 },
    log:     { x: 30.5, y: 73,   w: 29.5, h: 27 },
  };
  const KEY = "gcs-layout-v1", SNAP = 0.5, MIN_W = 12, MIN_H = 8;     // snap to half a percent; smallest panel 12% x 8%
  const board = document.getElementById("board"), panels = {};
  board.querySelectorAll(":scope > .panel[data-panel]").forEach((p) => (panels[p.dataset.panel] = p));
  const copy = (o) => JSON.parse(JSON.stringify(o)), snap = (v) => Math.round(v / SNAP) * SNAP, clamp = (v, a, b) => Math.max(a, Math.min(b, v));
  const title = (name) => panels[name].querySelector("h2").firstChild.textContent.trim();

  let L = load(), top = Math.max(1, ...Object.values(L).map((r) => r.z || 1));
  function load() {
    const L = copy(DEFAULT);
    try { const s = JSON.parse(localStorage.getItem(KEY) || "{}"); for (const k in L) if (s[k]) Object.assign(L[k], s[k]); } catch (e) { /* a broken saved layout: start from the default */ }
    return L;
  }
  const save = () => localStorage.setItem(KEY, JSON.stringify(L));
  const redraw = () => window.dispatchEvent(new Event("resize"));     // the map canvas redraws on resize (app.js)

  function place(name) {
    const p = panels[name], r = L[name];
    Object.assign(p.style, { left: r.x + "%", top: r.y + "%", width: r.w + "%", height: r.h + "%", display: r.hidden ? "none" : "", zIndex: r.z || "" });
  }
  function placeAll() {
    Object.keys(panels).forEach(place);
    const hidden = Object.keys(panels).filter((k) => L[k].hidden), menu = document.getElementById("showPanel");
    menu.innerHTML = `<option value="">${hidden.length ? "Show panel…" : "No hidden panels"}</option>` + hidden.map((k) => `<option value="${k}">${title(k)}</option>`).join("");
    redraw();
  }

  for (const [name, p] of Object.entries(panels)) {
    const grip = document.createElement("div"); grip.className = "grip"; grip.title = "drag to resize"; p.appendChild(grip);
    const h2 = p.querySelector("h2"), x = document.createElement("button");
    x.className = "hidebtn"; x.textContent = "×"; x.title = "hide this panel (bring it back with Show panel)";
    x.onclick = (e) => { e.stopPropagation(); L[name].hidden = true; save(); placeAll(); };
    h2.appendChild(x);
    h2.addEventListener("pointerdown", (e) => {
      if (!board.classList.contains("edit") || e.target.closest("button, input, select, label")) return;   // the map's floor tabs and toggles still work
      drag(e, name, "move");
    });
    grip.addEventListener("pointerdown", (e) => drag(e, name, "size"));
    p.addEventListener("pointerdown", () => { if (board.classList.contains("edit")) { L[name].z = ++top; p.style.zIndex = top; } }, true);   // the panel you touch comes to the front
  }

  function drag(e, name, how) {
    e.preventDefault();
    const B = board.getBoundingClientRect(), r0 = { ...L[name] }, x0 = e.clientX, y0 = e.clientY;
    const move = (ev) => {
      const dx = ((ev.clientX - x0) / B.width) * 100, dy = ((ev.clientY - y0) / B.height) * 100, r = L[name];
      if (how === "move") { r.x = snap(clamp(r0.x + dx, 0, 100 - r.w)); r.y = snap(clamp(r0.y + dy, 0, 100 - r.h)); }
      else { r.w = snap(clamp(r0.w + dx, MIN_W, 100 - r.x)); r.h = snap(clamp(r0.h + dy, MIN_H, 100 - r.y)); redraw(); }
      place(name);
    };
    const up = () => { removeEventListener("pointermove", move); removeEventListener("pointerup", up); save(); redraw(); };
    addEventListener("pointermove", move); addEventListener("pointerup", up);
  }

  const edit = document.getElementById("editLayout");
  edit.onclick = () => {
    const on = board.classList.toggle("edit");
    document.body.classList.toggle("editing", on); edit.classList.toggle("on", on); edit.textContent = on ? "Done" : "Edit layout";
  };
  document.getElementById("resetLayout").onclick = () => { L = copy(DEFAULT); top = 1; save(); placeAll(); };
  document.getElementById("showPanel").onchange = (e) => {
    const k = e.target.value; if (!k) return;
    L[k].hidden = false; L[k].z = ++top; save(); placeAll();
  };
  placeAll();
})();
