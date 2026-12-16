// Small canvas line charts that scroll with sim time: series, limits, thresholds, shaded bands, step marks, hover readout.
"use strict";

const INK = {
  grid: "#262c34", axis: "#3d444d", text: "#9ba4ae", faint: "#6d7680", tip: "rgba(12,14,17,0.92)",
  limit: "#dc3c3d", over: "rgba(220,60,61,0.08)",
};
const MAX_SAMPLES = 24000;

function niceStep(span, ticks) {
  const raw = span / Math.max(1, ticks);
  const mag = Math.pow(10, Math.floor(Math.log10(raw)));
  const norm = raw / mag;
  return (norm <= 1 ? 1 : norm <= 2 ? 2 : norm <= 2.5 ? 2.5 : norm <= 5 ? 5 : 10) * mag;
}

function fmt(v, step) {
  const digits = step >= 1 ? 0 : step >= 0.1 ? 1 : 2;
  return v.toFixed(digits);
}

class LiveChart {
  // opts: series [{label, color}], limits [{value, label, color}], thresholds [{value, label, color}],
  // yMin, yMax (fixed ends), unit, digits, band {label, color} (a bool per sample shades the time it is true)
  constructor(host, opts) {
    this.host = host;
    this.opts = Object.assign({ limits: [], thresholds: [], digits: 1, unit: "" }, opts);
    this.canvas = document.createElement("canvas");
    host.appendChild(this.canvas);
    this.ctx = this.canvas.getContext("2d");
    this.clear();
    this.hoverX = null;
    new ResizeObserver(() => this.resize()).observe(host);
    this.canvas.addEventListener("mousemove", (e) => { this.hoverX = e.offsetX; this.dirty = true; });
    this.canvas.addEventListener("mouseleave", () => { this.hoverX = null; this.dirty = true; });
    this.resize();
  }

  clear() {
    this.t = [];
    this.ys = this.opts.series.map(() => []);
    this.band = [];
    this.dirty = true;
  }

  resize() {
    const r = this.host.getBoundingClientRect();
    const d = window.devicePixelRatio || 1;
    this.w = Math.max(1, r.width);
    this.h = Math.max(1, r.height);
    this.canvas.width = Math.round(this.w * d);
    this.canvas.height = Math.round(this.h * d);
    this.ctx.setTransform(d, 0, 0, d, 0, 0);
    this.dirty = true;
  }

  push(t, values, band) {
    this.t.push(t);
    values.forEach((v, i) => this.ys[i].push(v));
    this.band.push(!!band);
    if (this.t.length > MAX_SAMPLES) {
      const cut = MAX_SAMPLES / 4;
      this.t.splice(0, cut);
      this.ys.forEach((y) => y.splice(0, cut));
      this.band.splice(0, cut);
    }
    this.dirty = true;
  }

  first(t0) {
    let lo = 0, hi = this.t.length;
    while (lo < hi) {
      const mid = (lo + hi) >> 1;
      if (this.t[mid] < t0) lo = mid + 1; else hi = mid;
    }
    return Math.max(0, lo - 1);
  }

  yRange(i0) {
    const o = this.opts;
    let lo = Infinity, hi = -Infinity;
    for (const y of this.ys) {
      for (let i = i0; i < y.length; i++) {
        const v = y[i];
        if (v === null || !isFinite(v)) continue;
        if (v < lo) lo = v;
        if (v > hi) hi = v;
      }
    }
    for (const l of o.limits.concat(o.thresholds)) { lo = Math.min(lo, l.value); hi = Math.max(hi, l.value); }
    if (!isFinite(lo)) { lo = 0; hi = 1; }
    if (o.yMin !== undefined) lo = Math.min(o.yMin, lo);
    if (o.yMax !== undefined) hi = Math.max(o.yMax, hi);
    if (hi - lo < 1e-9) hi = lo + 1;
    if (o.yMax === undefined) hi += (hi - lo) * 0.08;
    return [lo, hi];
  }

  draw(t0, t1, marks) {
    this.dirty = false;
    const c = this.ctx, o = this.opts, w = this.w, h = this.h;
    const L = 40, R = 10, T = 8, B = 20;
    const pw = w - L - R, ph = h - T - B;
    c.clearRect(0, 0, w, h);
    if (pw < 20 || ph < 20) return;
    const i0 = this.first(t0);
    const [ylo, yhi] = this.yRange(i0);
    const X = (t) => L + ((t - t0) / (t1 - t0)) * pw;
    const Y = (v) => T + (1 - (v - ylo) / (yhi - ylo)) * ph;
    c.font = "11px system-ui, 'Segoe UI', sans-serif";
    c.textBaseline = "middle";

    // shaded bands (e.g. latch open)
    if (o.band) {
      c.fillStyle = o.band.color;
      for (let i = i0; i < this.t.length; i++) {
        if (!this.band[i]) continue;
        let j = i;
        while (j + 1 < this.t.length && this.band[j + 1]) j++;
        const x0 = Math.max(L, X(this.t[i])), x1 = Math.min(L + pw, X(this.t[Math.min(j + 1, this.t.length - 1)]));
        if (x1 > x0) c.fillRect(x0, T, x1 - x0, ph);
        i = j;
      }
    }
    // over-limit zone, when the chart has one limit
    const tops = [...new Set(o.limits.map((l) => l.value))];
    const top = tops.length === 1 ? tops[0] : Infinity;
    if (isFinite(top) && top < yhi) {
      c.fillStyle = INK.over;
      c.fillRect(L, T, pw, Math.max(0, Y(top) - T));
    }
    // grid and y labels
    const ystep = niceStep(yhi - ylo, Math.max(2, Math.floor(ph / 42)));
    c.textAlign = "right";
    for (let v = Math.ceil(ylo / ystep) * ystep; v <= yhi + 1e-9; v += ystep) {
      const y = Math.round(Y(v)) + 0.5;
      c.strokeStyle = Math.abs(v) < 1e-9 ? INK.axis : INK.grid;
      c.lineWidth = 1;
      c.beginPath(); c.moveTo(L, y); c.lineTo(L + pw, y); c.stroke();
      c.fillStyle = INK.text;
      c.fillText(fmt(v, ystep), L - 6, y);
    }
    // x labels
    const xstep = niceStep(t1 - t0, Math.max(2, Math.floor(pw / 70)));
    c.textAlign = "center";
    c.textBaseline = "top";
    for (let t = Math.ceil(t0 / xstep) * xstep; t <= t1 + 1e-9; t += xstep) {
      const x = Math.round(X(t)) + 0.5;
      c.strokeStyle = INK.grid;
      c.beginPath(); c.moveTo(x, T + ph); c.lineTo(x, T + ph + 4); c.stroke();
      c.fillStyle = INK.text;
      c.fillText(fmt(t, xstep) + " s", x, T + ph + 6);
    }
    // step marks
    c.textAlign = "left";
    for (const m of marks || []) {
      if (m.t <= t0 || m.t > t1) continue;
      const x = Math.round(X(m.t)) + 0.5;
      c.strokeStyle = INK.axis;
      c.setLineDash([2, 3]);
      c.beginPath(); c.moveTo(x, T); c.lineTo(x, T + ph); c.stroke();
      c.setLineDash([]);
      c.fillStyle = INK.faint;
      c.fillText(m.label, x + 3, T + 1);
    }
    c.save();
    c.beginPath(); c.rect(L, T, pw, ph); c.clip();
    // series
    c.lineWidth = 2;
    c.lineJoin = "round";
    o.series.forEach((s, k) => {
      const y = this.ys[k];
      c.strokeStyle = s.color;
      c.beginPath();
      let pen = false;
      for (let i = i0; i < this.t.length; i++) {
        const v = y[i];
        if (v === null || !isFinite(v)) { pen = false; continue; }
        const px = X(this.t[i]), py = Y(v);
        if (pen) c.lineTo(px, py); else c.moveTo(px, py);
        pen = true;
      }
      c.stroke();
    });
    c.restore();
    // limits and thresholds, labelled at the right end
    const labels = [];
    const line = (l, dash, color) => {
      const y = Math.round(Y(l.value)) + 0.5;
      c.strokeStyle = color;
      c.lineWidth = 1.5;
      c.setLineDash(dash);
      c.beginPath(); c.moveTo(L, y); c.lineTo(L + pw, y); c.stroke();
      c.setLineDash([]);
      labels.push({ y, text: l.label, color });
    };
    o.thresholds.forEach((l) => line(l, [3, 3], l.color || INK.text));
    o.limits.forEach((l) => line(l, [6, 4], l.color || INK.limit));
    labels.sort((a, b) => a.y - b.y);
    c.textAlign = "right";
    c.textBaseline = "bottom";
    let last = -Infinity;
    for (const lb of labels) {
      const y = Math.max(lb.y - 2, last + 13);
      last = y;
      const tw = c.measureText(lb.text).width;
      c.fillStyle = "rgba(22,26,31,0.82)";
      c.fillRect(L + pw - tw - 6, y - 13, tw + 6, 13);
      c.fillStyle = lb.color;
      c.fillText(lb.text, L + pw - 3, y);
    }
    if (this.hoverX !== null && this.hoverX > L && this.hoverX < L + pw && this.t.length) this.drawHover(X, L, T, pw, ph, t0, t1);
  }

  drawHover(X, L, T, pw, ph, t0, t1) {
    const c = this.ctx, o = this.opts;
    const t = t0 + ((this.hoverX - L) / pw) * (t1 - t0);
    let i = this.first(t);
    if (i + 1 < this.t.length && Math.abs(this.t[i + 1] - t) < Math.abs(this.t[i] - t)) i++;
    const x = Math.round(X(this.t[i])) + 0.5;
    c.strokeStyle = "rgba(236,238,241,0.45)";
    c.lineWidth = 1;
    c.beginPath(); c.moveTo(x, T); c.lineTo(x, T + ph); c.stroke();
    const rows = [[`t = ${this.t[i].toFixed(2)} s`, null]].concat(
      o.series.map((s, k) => {
        const v = this.ys[k][i];
        return [`${s.label}  ${v === null || v === undefined ? "–" : v.toFixed(o.digits)} ${o.unit}`, s.color];
      }));
    c.font = "11.5px system-ui, 'Segoe UI', sans-serif";
    const tw = Math.max(...rows.map((r) => c.measureText(r[0]).width)) + 26;
    const th = rows.length * 16 + 8;
    let bx = x + 10;
    if (bx + tw > L + pw) bx = x - 10 - tw;
    const by = T + 6;
    c.fillStyle = INK.tip;
    c.fillRect(bx, by, tw, th);
    c.textAlign = "left";
    c.textBaseline = "middle";
    rows.forEach(([text, color], r) => {
      const y = by + 12 + r * 16;
      if (color) { c.fillStyle = color; c.fillRect(bx + 8, y - 1.5, 10, 3); }
      c.fillStyle = color ? "#eceef1" : INK.text;
      c.fillText(text, bx + (color ? 22 : 8), y);
    });
  }
}

window.LiveChart = LiveChart;
