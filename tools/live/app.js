// Live dashboard: state and events from /events (Server-Sent Events), commands to /command, the 3D view from /stream.mjpg.
"use strict";

const COLORS = ["#338ced", "#e76624", "#00a888", "#d28e05", "#e24d8b", "#0aac23"];
const ARM_COLORS = { A: COLORS[0], B: COLORS[1] };
const SPEEDS = [0.25, 0.5, 1, 2, 4];
const HOLD_MS = 700; // after a change from the page, ignore the cell's echo of the old value this long
const $ = (id) => document.getElementById(id);

const app = {
  hello: null, latest: null, lastT: null, connected: false, paused: false, speed: 1, window: 30,
  defs: [], charts: {}, marks: [], stepEls: [], stepTimes: [], peaks: {}, failedOnce: {}, checkRows: {},
  paramRows: {}, faultRows: {}, touched: {}, lastStateAt: 0, lastAdvanceAt: 0, domDirty: false, broken: {},
};

function el(tag, cls, text) {
  const e = document.createElement(tag);
  if (cls) e.className = cls;
  if (text !== undefined) e.textContent = text;
  return e;
}

const pretty = (name) => String(name).replace(/_/g, " ");
const label = (name) => pretty(String(name).replace(/(_(per|mm|n|nm|pct|kg|deg|m|s))+$/i, ""));
const fmtVal = (v) => (typeof v === "boolean" ? (v ? "yes" : "no") : typeof v !== "number" || !isFinite(v) ? "–"
  : Math.abs(v) >= 100 ? v.toFixed(0) : Math.abs(v) >= 10 ? v.toFixed(1) : v.toFixed(2));

function report(what) {
  fetch("log", { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(what) }).catch(() => {});
}
window.addEventListener("error", (e) => report({ error: String(e.message), at: `${e.filename}:${e.lineno}` }));
window.addEventListener("unhandledrejection", (e) => report({ error: String(e.reason) }));

async function post(path, body) {
  try {
    const r = await fetch(path, { method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body) });
    if (!r.ok) {
      const why = (await r.json().catch(() => ({}))).error || `HTTP ${r.status}`;
      addEvent({ t: app.lastT || 0, level: "error", text: `refused: ${why}`, source: "dashboard" });
    }
  } catch (e) {
    addEvent({ t: app.lastT || 0, level: "error", text: `dashboard server unreachable: ${e}`, source: "dashboard" });
  }
}
const command = (cmd) => post("command", cmd);

// ---------- charts ----------

function findCheck(checks, names, unit) {
  for (const n of names) if (checks[n]) return checks[n];
  const lower = names.map((n) => n.toLowerCase());
  const key = Object.keys(checks).find((k) => lower.some((n) => k.toLowerCase().includes(n)) && (!unit || checks[k].unit === unit));
  return key ? checks[key] : null;
}

function thresholds(h) {
  const th = h.thresholds || {};
  const params = h.params || {};
  const pick = (word) => {
    const key = Object.keys(th).find((k) => k.includes(word));
    if (key) return th[key];
    const p = Object.keys(params).find((k) => k.includes(word) && (params[k].unit || "") === "mm");
    return p ? params[p].value : undefined;
  };
  const out = [];
  const release = pick("release"), latch = pick("latch");
  if (release !== undefined) out.push({ value: release, label: `release ${release} mm`, color: "#fbb315" });
  if (latch !== undefined && latch !== release) out.push({ value: latch, label: `latch ${latch} mm`, color: "#5fd376" });
  return out;
}

function chartDefs(h, s) {
  const checks = h.checks || {};
  const arms = Object.keys(s.arms || {});
  const defs = [];
  for (const arm of arms) {
    defs.push({
      key: `torque_${arm}`, title: `Arm ${arm} joint torque`, sub: "% of limit", unit: "%", digits: 0,
      series: s.arms[arm].torque.map((_, j) => ({ label: `J${j + 1}`, color: COLORS[j % COLORS.length] })),
      limits: [{ value: 100, label: "limit 100 %" }], yMin: 0,
      value: (st) => st.arms[arm].torque.map((x, j) => (100 * Math.abs(x)) / st.arms[arm].torque_limit[j]),
    });
  }
  const errLimits = [...new Set(arms.map((a) => (findCheck(checks, [`tcp_error_${a}`, "tracking_error", "tcp_error"], "mm") || {}).limit)
    .filter((v) => v !== undefined))];
  defs.push({
    key: "error", title: "Tip tracking error", sub: "mm", unit: "mm", digits: 2, yMin: 0,
    series: arms.map((a, i) => ({ label: `arm ${a}`, color: ARM_COLORS[a] || COLORS[i] })),
    limits: errLimits.map((v) => ({ value: v, label: `limit ${v} mm` })),
    value: (st) => arms.map((a) => st.arms[a].tcp_error_mm),
  });
  const forces = Object.keys(s.forces || {});
  defs.push({
    key: "forces", title: "Forces", sub: "N", unit: "N", digits: 1, yMin: 0,
    series: forces.map((f, i) => ({ label: label(f), color: COLORS[i % COLORS.length] })),
    limits: forces.map((f, i) => {
      const c = findCheck(checks, [f, f.replace(/_n$/, "")], "N");
      return c && { value: c.limit, label: `${label(f)} limit ${c.limit} N`, color: COLORS[i % COLORS.length] };
    }).filter(Boolean),
    value: (st) => forces.map((f) => st.forces[f]),
  });
  defs.push({
    key: "button", title: "Latch button travel", sub: "mm", unit: "mm", digits: 2, yMin: 0,
    series: [{ label: "travel", color: COLORS[2] }], thresholds: thresholds(h),
    band: { label: "latch open", color: "rgba(251,179,21,0.16)" },
    value: (st) => [st.button_travel_mm], bandOf: (st) => st.latched === false,
  });
  const socs = Object.keys(s.soc || {});
  const socColors = [COLORS[3], COLORS[2], COLORS[4], COLORS[5]];
  defs.push({
    key: "soc", title: "Battery state of charge", sub: "%", unit: "%", digits: 1, yMin: 0, yMax: 100,
    series: socs.map((b, i) => ({ label: pretty(b), color: socColors[i % socColors.length] })),
    value: (st) => socs.map((b) => st.soc[b]),
  });
  return defs;
}

function addChart(d) {
  const card = el("div", "card chart");
  const head = el("header");
  const title = el("h2", "", `${d.title} `);
  title.append(el("small", "", d.sub));
  const legend = el("div", "legend");
  if (d.series.length > 1) {
    for (const s of d.series) {
      const item = el("span");
      const sw = el("i");
      sw.style.background = s.color;
      item.append(sw, s.label);
      legend.append(item);
    }
  }
  if (d.band) {
    const item = el("span");
    const sw = el("i");
    sw.style.cssText = `background:${d.band.color.replace("0.16", "0.6")};height:10px`;
    item.append(sw, d.band.label);
    legend.append(item);
  }
  head.append(title, legend);
  const plot = el("div", "plot");
  card.append(head, plot);
  $("charts").append(card);
  app.charts[d.key] = new LiveChart(plot, d);
}

// ---------- sequence, checks, controls ----------

function buildSteps(steps) {
  const box = $("steps");
  box.textContent = "";
  app.stepEls = steps.map((name, i) => {
    const d = el("div", "step");
    d.title = name;
    d.append(el("div", "n", String(i + 1)), el("div", "name", pretty(name)), el("div", "time num", " "));
    box.append(d);
    return d;
  });
}

function renderSteps(st, failing) {
  const end = app.end, i = end && end.done ? app.stepEls.length : st.step_index;
  app.stepEls.forEach((d, k) => {
    const tm = app.stepTimes[k];
    let cls = "step", time = " ";
    if (k < i) {
      cls += " done";
      const stop = tm && (tm.end ?? (end && end.done ? end.t : undefined));
      time = stop !== undefined ? `${(stop - tm.start).toFixed(1)} s` : "done";
    } else if (k === i) {
      cls += " current" + (failing || end ? " alert" : "");
      time = tm ? `${((end ? end.t : st.t) - tm.start).toFixed(1)} s` : "";
    }
    d.className = cls;
    d.lastChild.textContent = time;
  });
}

function stepTiming(st) {
  const i = st.step_index;
  if (i === undefined || app.stepTimes[i] !== undefined) return;
  app.stepTimes[i] = { start: st.t };
  app.stepTimes.forEach((tm, k) => { if (k < i && tm && tm.end === undefined) tm.end = st.t; });
  if (app.lastT !== null) app.marks.push({ t: st.t, label: i < app.stepEls.length ? String(i + 1) : "done" });
}

function buildChecks(checks) {
  const body = $("checks");
  body.textContent = "";
  app.checkRows = {};
  for (const [name, c] of Object.entries(checks)) {
    const tr = el("tr");
    const icon = el("span", "icon", "✓");
    const first = el("td");
    first.append(icon);
    const cell = el("td", "name");
    const bar = el("span", "bar");
    const fill = el("i");
    bar.append(fill);
    cell.append(el("span", "", label(name)), bar);
    cell.title = name;
    const now = el("td", "num", "–"), peak = el("td", "num peak", "–");
    const limit = typeof c.limit === "number" ? `${c.limit} ${c.unit || ""}` : "–";
    tr.append(first, cell, now, peak, el("td", "num", limit));
    body.append(tr);
    app.checkRows[name] = { tr, icon, now, peak, fill, limit: c.limit };
  }
}

function renderChecks(st) {
  let failing = 0, earlier = 0;
  for (const [name, r] of Object.entries(app.checkRows)) {
    const c = (st.checks || {})[name];
    if (!c) continue;
    if (!c.ok) app.failedOnce[name] = true;
    const frac = typeof c.value === "number" && r.limit ? c.value / r.limit : 0;
    const cls = !c.ok ? "fail" : app.failedOnce[name] ? "was" : frac > 0.8 ? "near" : "";
    failing += !c.ok;
    earlier += cls === "was";
    r.tr.className = cls;
    r.icon.textContent = cls === "fail" ? "✕" : cls ? "!" : "✓";
    r.now.textContent = fmtVal(c.value);
    r.peak.textContent = fmtVal(app.peaks[name]);
    r.fill.style.width = `${Math.max(0, Math.min(100, frac * 100))}%`;
  }
  const sum = $("check-summary");
  sum.className = "summary " + (failing || earlier ? "bad" : "ok");
  sum.textContent = failing ? `${failing} failing` : earlier ? `${earlier} failed earlier` : "all within limits";
  return failing;
}

function niceInputStep(p) {
  return niceStep(Math.max(1e-9, p.max - p.min), 100);
}

function throttled(fn, ms) {
  let timer = null, last = null;
  const run = () => { timer = null; fn(last); };
  const call = (v) => { last = v; if (!timer) timer = setTimeout(run, ms); };
  call.flush = (v) => { last = v; clearTimeout(timer); run(); };
  return call;
}

function buildControls(h) {
  const box = $("params");
  box.textContent = "";
  app.paramRows = {};
  for (const [name, p] of Object.entries(h.params || {})) {
    const row = el("div", "param");
    const top = el("div", "row");
    const pname = el("span", "pname", label(name));
    pname.title = name;
    const step = niceInputStep(p);
    const num = Object.assign(el("input"), { type: "number", min: p.min, max: p.max, step, value: p.value });
    const reset = el("button", "reset", "↺");
    reset.title = `back to ${p.value} ${p.unit || ""}`;
    top.append(pname, num, el("span", "unit", p.unit || ""), reset);
    const range = Object.assign(el("input"), { type: "range", min: p.min, max: p.max, step, value: p.value });
    row.append(top, range, el("div", "desc", p.desc || ""));
    box.append(row);
    const clamp = (v) => Math.min(p.max, Math.max(p.min, v));
    const send = throttled((v) => command({ set: { [name]: v } }), 150);
    const touch = () => { app.touched[name] = performance.now(); };
    range.addEventListener("input", () => { touch(); num.value = range.value; send(+range.value); });
    range.addEventListener("change", () => { touch(); send.flush(+range.value); });
    num.addEventListener("change", () => {
      const v = clamp(+num.value);
      touch();
      num.value = range.value = v;
      command({ set: { [name]: v } });
    });
    num.addEventListener("focus", touch);
    reset.addEventListener("click", () => {
      touch();
      num.value = range.value = p.value;
      command({ set: { [name]: p.value } });
    });
    app.paramRows[name] = { row, num, range, def: p.value, step };
  }
  const fbox = $("faults");
  fbox.textContent = "";
  app.faultRows = {};
  for (const [name, desc] of Object.entries(h.faults || {})) {
    const row = el("div", "fault");
    const sw = el("label", "switch");
    const box2 = Object.assign(el("input"), { type: "checkbox" });
    sw.append(box2, el("span"));
    sw.title = `inject ${name}`;
    row.append(el("span", "fname", pretty(name)), sw, el("div", "desc", desc));
    fbox.append(row);
    box2.addEventListener("change", () => {
      app.touched[`fault:${name}`] = performance.now();
      row.classList.toggle("on", box2.checked);
      command({ fault: name, on: box2.checked });
    });
    app.faultRows[name] = { row, box: box2 };
  }
}

function syncControls(st) {
  const now = performance.now();
  const recent = (key) => now - (app.touched[key] || -1e9) < HOLD_MS;
  for (const [name, r] of Object.entries(app.paramRows)) {
    const v = (st.params || {})[name];
    if (v === undefined) continue;
    const active = document.activeElement === r.num || recent(name);
    if (!active && Math.abs(+r.num.value - v) > r.step / 2) r.num.value = r.range.value = v;
    r.row.classList.toggle("changed", Math.abs(v - r.def) > r.step / 2);
  }
  const on = new Set(st.faults_active || []);
  for (const [name, r] of Object.entries(app.faultRows)) {
    if (recent(`fault:${name}`)) continue;
    r.box.checked = on.has(name);
    r.row.classList.toggle("on", on.has(name));
  }
}

function buildRunControls() {
  const seg = $("speed");
  for (const s of SPEEDS) {
    const b = el("button", s === app.speed ? "on" : "", `${s}×`);
    b.addEventListener("click", () => {
      app.speed = s;
      [...seg.children].forEach((c) => c.classList.toggle("on", c === b));
      $("sim-speed").textContent = `${s}×`;
      command({ speed: s });
    });
    seg.append(b);
  }
  $("pause").addEventListener("click", () => {
    app.paused = !app.paused;
    $("pause").textContent = app.paused ? "Resume" : "Pause";
    command({ pause: app.paused });
  });
  $("restart").addEventListener("click", () => command({ restart: true }));
  for (const b of $("window").children) {
    b.addEventListener("click", () => {
      app.window = +b.dataset.w;
      [...$("window").children].forEach((c) => c.classList.toggle("on", c === b));
      Object.values(app.charts).forEach((c) => { c.dirty = true; });
    });
  }
}

// ---------- 3D view ----------

function buildView(camera) {
  const img = $("view-img"), view = $("view");
  const bar = $("cameras");
  bar.textContent = "";
  app.camera = camera.current;
  for (const p of camera.presets) {
    const b = el("button", p.key === camera.current ? "on" : "", p.label);
    b.addEventListener("click", () => {
      app.camera = p.key;
      [...bar.children].forEach((c) => c.classList.toggle("on", c === b));
      post("camera", { preset: p.key });
    });
    bar.append(b);
  }
  img.addEventListener("load", () => view.classList.remove("off"));
  img.addEventListener("error", async () => {
    view.classList.add("off");
    const info = await fetch("info").then((r) => r.json()).catch(() => null);
    $("view-msg").textContent = (info && info.camera.error) || "3D view not available yet, retrying…";
    setTimeout(() => { img.src = `stream.mjpg?${Date.now()}`; }, 3000);
  });
  img.src = "stream.mjpg";
  let drag = null, pending = [0, 0], timer = null;
  const flush = () => {
    timer = null;
    if (pending[0] || pending[1]) post("camera", { orbit: [-pending[0] * 0.3, -pending[1] * 0.25] });
    pending = [0, 0];
  };
  img.addEventListener("pointerdown", (e) => { drag = [e.clientX, e.clientY]; img.setPointerCapture(e.pointerId); });
  img.addEventListener("pointermove", (e) => {
    if (!drag) return;
    pending[0] += e.clientX - drag[0];
    pending[1] += e.clientY - drag[1];
    drag = [e.clientX, e.clientY];
    if (!timer) timer = setTimeout(flush, 50);
  });
  img.addEventListener("pointerup", () => { drag = null; });
  img.addEventListener("wheel", (e) => { e.preventDefault(); post("camera", { zoom: e.deltaY > 0 ? 1.12 : 1 / 1.12 }); }, { passive: false });
  img.addEventListener("dblclick", () => post("camera", { preset: app.camera }));
}

// ---------- stream ----------

function resetRun() {
  app.lastT = null;
  app.end = null;
  app.marks = [];
  app.stepTimes = [];
  app.peaks = {};
  app.failedOnce = {};
  Object.values(app.charts).forEach((c) => c.clear());
}

function onHello(h) {
  app.hello = h;
  resetRun();
  app.defs = [];
  app.charts = {};
  $("charts").textContent = "";
  buildSteps(h.steps || []);
  buildChecks(h.checks || {});
  buildControls(h);
}

function onState(st) {
  if (!app.hello) return;
  if (app.lastT !== null && st.t < app.lastT - 1e-6) {
    resetRun();
    $("events").prepend(el("li", "sep", "new run"));
  }
  if (!app.defs.length) {
    app.defs = chartDefs(app.hello, st);
    app.defs.forEach(addChart);
  }
  for (const d of app.defs) {
    try {
      app.charts[d.key].push(st.t, d.value(st), d.bandOf && d.bandOf(st));
    } catch (e) {
      if (!app.broken[d.key]) report({ error: `chart ${d.key}: ${e}` });
      app.broken[d.key] = true;
    }
  }
  stepTiming(st);
  for (const [name, c] of Object.entries(st.checks || {})) {
    if (typeof c.value === "number") app.peaks[name] = Math.max(app.peaks[name] ?? -Infinity, c.value);
  }
  if (st.t !== app.lastT) app.lastAdvanceAt = performance.now();
  app.lastT = st.t;
  app.latest = st;
  app.lastStateAt = performance.now();
  app.domDirty = true;
}

function addEvent(ev) {
  const text = String(ev.text || "");
  // the cell keeps streaming after the end: its events say how the run ended
  if (/^sequence done/.test(text)) app.end = { t: +ev.t, done: true };
  else if (/^safe stop/.test(text)) app.end = { t: +ev.t, done: false, text };
  app.domDirty = true;
  const list = $("events");
  const mine = ev.source === "dashboard";
  const li = el("li", `${ev.level || "info"}${mine ? " you" : ""} fresh`);
  li.append(el("span", "t num", `${(+ev.t || 0).toFixed(1)} s`), el("span", "text", String(ev.text || "").replace(/^dashboard: /, "")));
  list.prepend(li);
  while (list.children.length > 300) list.lastChild.remove();
}

function renderDom() {
  const st = app.latest, n = app.stepEls.length;
  const failing = renderChecks(st);
  renderSteps(st, failing);
  $("sim-time").textContent = `${st.t.toFixed(2)} s`;
  const where = `${Math.min(st.step_index, n - 1) + 1}/${n} · ${pretty(st.step)}`;
  const done = st.step_index >= n || (app.end && app.end.done);
  $("step-now").textContent = done ? "done" : app.end ? `stopped in ${where}` : where;
  const chip = $("latch-chip");
  chip.className = "chip " + (st.latched ? "latched" : "unlatched");
  $("latch").textContent = st.latched ? "locked" : "open";
  $("travel").textContent = `${Math.max(0, +st.button_travel_mm || 0).toFixed(2)} mm`;
  syncControls(st);
}

function status() {
  const now = performance.now();
  if (!app.connected) return ["offline", "disconnected"];
  if (!app.latest || now - app.lastStateAt > 2000) return ["offline", "no data from the cell"];
  if (app.latest.step_index >= app.stepEls.length || (app.end && app.end.done)) return ["done", "sequence done"];
  if (app.end) return ["stopped", "safe stop"];
  if (app.paused || now - app.lastAdvanceAt > 800) return ["paused", "paused"];
  const failing = Object.values(app.latest.checks || {}).filter((c) => !c.ok).length;
  if (failing) return ["holding", `${failing} check${failing > 1 ? "s" : ""} failing`];
  return ["running", "running"];
}

function frame() {
  if (app.domDirty && app.latest) {
    app.domDirty = false;
    renderDom();
  }
  const [cls, text] = status();
  const pill = $("status");
  if (pill.textContent !== text) {
    pill.className = `pill ${cls}`;
    pill.textContent = text;
  }
  if (app.lastT !== null) {
    let t0, t1;
    if (app.window > 0) {
      t1 = Math.max(app.lastT, app.window);
      t0 = t1 - app.window;
    } else {
      const firstChart = Object.values(app.charts)[0];
      t0 = firstChart && firstChart.t.length ? firstChart.t[0] : 0;
      t1 = Math.max(app.lastT, t0 + 10);
    }
    const moved = t0 !== app.drawnT0 || t1 !== app.drawnT1;
    for (const c of Object.values(app.charts)) if (c.dirty || moved) c.draw(t0, t1, app.marks);
    app.drawnT0 = t0;
    app.drawnT1 = t1;
  }
  requestAnimationFrame(frame);
}

function connect() {
  const es = new EventSource("events");
  es.onopen = () => {
    app.connected = true;
    $("events").textContent = "";
  };
  es.onerror = () => { app.connected = false; };
  es.addEventListener("hello", (e) => onHello(JSON.parse(e.data)));
  es.addEventListener("state", (e) => onState(JSON.parse(e.data)));
  es.addEventListener("event", (e) => addEvent(JSON.parse(e.data)));
}

async function start() {
  buildRunControls();
  const info = await fetch("info").then((r) => r.json()).catch(() => null);
  if (info) {
    const mock = (info.argv || []).some((a) => a.includes("live_mock"));
    $("mode").textContent = mock ? "mock" : "live";
    $("mode").classList.toggle("mock", mock);
    buildView(info.camera);
  }
  connect();
  requestAnimationFrame(frame);
}

start();
