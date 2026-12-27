// The diagrams of a sounding: skew-T with wind barbs, values against the height, and the waterfall of the receiver.
import { fromOf, speedOf } from './flight.js';
import { atHeight, clean, dry, moist } from './profile.js';

const make = (tag, props = {}, ...children) => { const el = Object.assign(document.createElement(tag), props); el.append(...children); return el; };
const number = (v, digits) => (+v.toFixed(digits) || 0).toFixed(digits).replace('-', '−');
const grouped = x => String(Math.round(x)).replace(/\B(?=(\d{3})+$)/g, ' ').replace('-', '−');

// Common to all: sharp on every screen, drawn again when the size or the theme changes, a tip under the pointer
class Diagram {
  constructor(canvas) {
    this.canvas = canvas;
    this.tip = make('div', { className: 'chart-tip', hidden: true });
    canvas.parentElement.classList.add('chart-box');
    canvas.after(this.tip);
    canvas.setAttribute('role', 'img');
    canvas.addEventListener('pointermove', e => this.point(e.offsetX, e.offsetY));
    canvas.addEventListener('pointerleave', () => this.point(null, null));
    new ResizeObserver(() => this.touch()).observe(canvas);
    new MutationObserver(() => this.touch()).observe(document.documentElement, { attributeFilter: ['data-theme'] });
  }
  touch() { this.asked ||= requestAnimationFrame(() => { this.asked = 0; this.draw(); }); }
  begin() {
    const c = this.canvas, w = c.clientWidth, h = c.clientHeight;
    if (w < 60 || h < 60) return null;
    const dpr = (devicePixelRatio || 1) * c.getBoundingClientRect().width / w, css = getComputedStyle(c), g = c.getContext('2d');
    c.width = Math.round(w * dpr); c.height = Math.round(h * dpr);
    g.scale(dpr, dpr);
    g.font = `11px ${css.getPropertyValue('--viz-font') || 'sans-serif'}`;
    g.lineJoin = g.lineCap = 'round';
    return { g, w, h, ink: n => css.getPropertyValue(n).trim() };
  }
  say(lines, x, y) {
    this.tip.hidden = !lines;
    if (!lines) return;
    this.tip.replaceChildren(...lines.map((t, i) => make(i ? 'span' : 'b', { textContent: t })));
    const w = this.canvas.clientWidth, half = this.tip.offsetWidth / 2 + 4;
    this.tip.style.left = Math.min(Math.max(x, half), w - half) + 'px';
    this.tip.style.top = Math.max(0, Math.min(y, this.canvas.clientHeight - this.tip.offsetHeight)) + 'px';
  }
}

// The nearest level in a list that is sorted by the value
function nearest(list, value, x) {
  let best = null, gap = Infinity;
  for (const l of list) { const d = Math.abs(value(l) - x); if (d < gap) { gap = d; best = l; } }
  return best;
}

/* ── Skew-T, log-p ──────────────────────────────────────────────────────────────────────────── */
const BOTTOM = 1050, TOP = 100, COLD = -40, WARM = 45;
const PRESSURES = [1000, 850, 700, 500, 400, 300, 250, 200, 150, 100];
export class SkewT extends Diagram {
  set(levels, about) { this.levels = clean(levels); this.about = about; this.none = levels.length > 60 ? 'Not available without pressure and temperature' : 'No ascent data'; this.touch(); }
  point(x, y) { this.at = y; this.touch(); }

  draw() {
    const d = this.begin();
    if (!d) return;
    const { g, w, h, ink } = d, left = 38, right = w - 58, top = 10, bottom = h - 24, W = right - left, H = bottom - top, k = W / (WARM - COLD), span = Math.log(BOTTOM / TOP);
    const Y = p => bottom - Math.log(BOTTOM / p) / span * H, X = (t, p) => left + (t - COLD) * k + (bottom - Y(p));           // isotherms at 45 degrees
    const path = (points) => { const line = new Path2D(); points.forEach(([x, y], i) => i ? line.lineTo(x, y) : line.moveTo(x, y)); return line; };
    const steps = (from, to, f) => { const out = []; for (let p = from; p > to; p *= .97) out.push([X(f(p), p), Y(p)]); out.push([X(f(to), to), Y(to)]); return out; };

    g.save();
    g.beginPath(); g.rect(left, top, W, H); g.clip();
    g.lineWidth = 1;
    g.strokeStyle = ink('--viz-orange'); g.globalAlpha = .22;                                                                  // dry adiabats
    for (let t = -40; t <= 200; t += 10) g.stroke(path(steps(BOTTOM, TOP, p => dry(t, 1000, p))));
    g.strokeStyle = ink('--viz-aqua'); g.globalAlpha = .34;                                                                    // moist ones
    for (let t = -15; t <= 35; t += 5) { let last = moist(t, 1000, BOTTOM), at = BOTTOM; g.stroke(path(steps(BOTTOM, 200, p => { last = moist(last, at, p); at = p; return last; }))); }
    g.strokeStyle = ink('--viz-blue'); g.globalAlpha = .3; g.setLineDash([3, 4]);                                              // mixing ratio
    const RATIOS = [.4, 1, 2, 4, 7, 10, 16, 24], wet = (r, p) => { const v = Math.log(r * p / (621.98 + r) / 6.112); return 243.12 * v / (17.62 - v); };
    for (const r of RATIOS) g.stroke(path(steps(BOTTOM, 600, p => wet(r, p))));
    g.setLineDash([]); g.globalAlpha = 1;
    g.strokeStyle = ink('--viz-grid');
    for (let t = -120; t <= 50; t += 10) { g.lineWidth = t === 0 ? 1.6 : 1; g.strokeStyle = t === 0 ? ink('--viz-axis') : ink('--viz-grid'); g.stroke(path([[X(t, BOTTOM), bottom], [X(t, TOP), top]])); }
    g.lineWidth = 1; g.strokeStyle = ink('--viz-axis');
    for (const p of PRESSURES) g.stroke(path([[left, Y(p)], [right, Y(p)]]));
    g.fillStyle = ink('--viz-ink-2'); g.globalAlpha = .8; g.textAlign = 'center'; g.textBaseline = 'middle';
    for (const r of RATIOS) g.fillText(String(r), X(wet(r, 610), 610), Y(590));
    g.globalAlpha = 1;

    const all = (this.levels ?? []).filter(l => l.p >= TOP * .97), { parcel, tropopause } = this.about ?? {};
    if (parcel?.cape > 0) {                                                                                                   // where the lifted air is warmer
      const inside = parcel.path.filter(x => x.gain > 0 && x.p < parcel.lcl.p), air = all.filter(l => inside.length && l.p <= inside[0].p && l.p >= inside.at(-1).p);
      g.fillStyle = ink('--viz-orange'); g.globalAlpha = .16;
      if (inside.length > 1) g.fill(path([...inside.map(x => [X(x.t, x.p), Y(x.p)]), ...air.reverse().map(l => [X(l.air, l.p), Y(l.p)])]));
      g.globalAlpha = 1;
    }
    if (parcel) { g.strokeStyle = ink('--viz-ink-2'); g.lineWidth = 1.5; g.setLineDash([6, 5]); g.stroke(path(parcel.path.map(x => [X(x.t, x.p), Y(x.p)]))); g.setLineDash([]); }
    g.lineWidth = 2.4;
    g.strokeStyle = ink('--viz-hum'); g.stroke(path(all.filter(l => l.dew !== null).map(l => [X(l.dew, l.p), Y(l.p)])));
    g.strokeStyle = ink('--viz-temp'); g.stroke(path(all.map(l => [X(l.air, l.p), Y(l.p)])));
    g.restore();

    g.fillStyle = ink('--viz-ink-2'); g.textBaseline = 'middle'; g.textAlign = 'right';
    for (const p of PRESSURES) if (p !== 250 || H > 380) g.fillText(String(p), left - 6, Y(p));
    g.textAlign = 'center';
    for (let t = COLD; t <= WARM; t += 10) g.fillText(number(t, 0), X(t, BOTTOM), h - 9);
    const windy = all.filter(l => l.wind);
    let last = Infinity;
    for (const l of windy) { const y = Y(l.p); if (y > last - 24 || y < top + 6) continue; last = y; barb(g, right + 28, y, l.wind, ink('--viz-ink-2')); }
    if (tropopause && tropopause.p > TOP) { g.textAlign = 'right'; g.fillStyle = ink('--viz-ink-2'); g.fillText('Tropopause', right - 6, Y(tropopause.p) - 8); g.strokeStyle = ink('--viz-ink-2'); g.lineWidth = 1.5; g.stroke(path([[right - 62, Y(tropopause.p)], [right, Y(tropopause.p)]])); }
    if (!all.length) { g.textAlign = 'center'; g.fillText(this.none ?? 'No ascent data', left + W / 2, top + H / 2); }

    const l = this.at === null || this.at === undefined || !all.length ? null : nearest(all, x => Y(x.p), this.at);
    if (l) {
      g.strokeStyle = ink('--viz-axis'); g.lineWidth = 1; g.stroke(path([[left, Y(l.p)], [right, Y(l.p)]]));
      for (const [t, c] of [[l.air, '--viz-temp'], [l.dew, '--viz-hum']]) if (t !== null) { g.beginPath(); g.arc(X(t, l.p), Y(l.p), 4, 0, 7); g.fillStyle = ink(c); g.strokeStyle = ink('--viz-surface'); g.lineWidth = 3; g.stroke(); g.fill(); }
    }
    this.say(l && [`${number(l.p, l.p < 100 ? 1 : 0)} hPa, ${grouped(l.z)} m`, `Temperature ${number(l.air, 1)} °C`, ...(l.dew === null ? [] : [`Dew point ${number(l.dew, 1)} °C`]), ...(l.wind ? [`Wind ${Math.round(fromOf(l.wind))}° / ${number(speedOf(l.wind), 1)} m/s`] : [])],
      l && X(l.air, l.p) + (X(l.air, l.p) > w / 2 ? -110 : 110), l && Y(l.p) - 30);
    this.canvas.setAttribute('aria-label', all.length ? `Skew-T diagram from ${number(all[0].p, 0)} to ${number(all.at(-1).p, 0)} hPa` : 'Skew-T diagram, no data');
  }
}

// Wind as on weather maps: the staff points to where it comes from. Half a barb is 5 knots, a whole one 10, a flag 50
function barb(g, x, y, wind, color) {
  let knots = Math.round(speedOf(wind) * 1.943844 / 5) * 5;
  const length = 20;
  g.save(); g.translate(x, y); g.rotate(fromOf(wind) * Math.PI / 180); g.strokeStyle = g.fillStyle = color; g.lineWidth = 1.2; g.beginPath();
  if (!knots) { g.arc(0, 0, 3, 0, 7); g.stroke(); g.restore(); return; }
  g.moveTo(0, 0); g.lineTo(0, -length);
  let at = -length;
  g.stroke();
  if (knots === 5) at += 3.5;
  for (; knots >= 50; knots -= 50, at += 6) { g.beginPath(); g.moveTo(0, at); g.lineTo(8, at + 1); g.lineTo(0, at + 5); g.fill(); }
  g.beginPath();
  for (; knots >= 10; knots -= 10, at += 3.4) { g.moveTo(0, at); g.lineTo(8, at - 3); }
  if (knots) { g.moveTo(0, at); g.lineTo(4.4, at - 1.6); }
  g.stroke(); g.restore();
}

/* ── Hodograph: the tip of the wind arrow on the way up, in m/s ─────────────────────────────── */
const LAYERS = [[1000, '--viz-blue'], [3000, '--viz-orange'], [6000, '--viz-aqua'], [12000, '--viz-yellow']];                // up to this height above the ground
export class Hodograph extends Diagram {
  // seen: the levels begin at the ground. It works without a pressure, too
  set(levels, about, seen = true) {
    const all = [];
    for (const l of seen ? levels : []) if (l.wind && l.z !== null && (!all.length || l.z > all.at(-1).z)) all.push(l);
    const ground = all[0]?.z ?? 0;
    this.path = []; this.marks = []; this.about = about; this.none = levels.length > 60 && !seen ? 'Not available, launch not received' : 'No ascent data';
    for (let h = 0; h <= 12000; h += 100) {                  // the mean of 200 m. Smaller eddies would only tangle the line
      const near = [-100, -50, 0, 50, 100].map(d => atHeight(all, ground + h + (h ? d : 0))?.wind).filter(Boolean);
      if (near.length === 5) this.path.push({ h, wind: [0, 1].map(i => near.reduce((s, q) => s + q[i], 0) / 5) });
    }
    for (const h of [0, 1000, 3000, 6000, 9000, 12000]) { const l = this.path.find(x => x.h === h); if (l) this.marks.push(l); }
    this.touch();
  }
  point(x, y) { this.at = x === null ? null : [x, y]; this.touch(); }
  draw() {
    const d = this.begin();
    if (!d) return;
    const { g, w, h, ink } = d, all = this.path ?? [], right = this.about?.storm?.right, places = [[0, 0], ...all.map(l => l.wind), ...(right ? [right] : [])];
    const xs = places.map(q => q[0]), ys = places.map(q => q[1]), low = [Math.min(...xs), Math.min(...ys)], high = [Math.max(...xs), Math.max(...ys)], span = Math.max(12, (high[0] - low[0]) * h / w, high[1] - low[1]) * 1.22, k = h / span;
    const X = u => w / 2 + (u - (low[0] + high[0]) / 2) * k, Y = v => h / 2 - (v - (low[1] + high[1]) / 2) * k, step = span > 90 ? 20 : span > 24 ? 10 : 5;
    g.lineWidth = 1; g.strokeStyle = ink('--viz-grid'); g.fillStyle = ink('--viz-ink-2'); g.textBaseline = 'middle'; g.textAlign = 'center';
    for (let r = step; r < span * 1.6; r += step) { g.beginPath(); g.arc(X(0), Y(0), r * k, 0, 7); g.stroke(); }
    g.strokeStyle = ink('--viz-axis'); g.beginPath(); g.moveTo(0, Y(0)); g.lineTo(w, Y(0)); g.moveTo(X(0), 0); g.lineTo(X(0), h); g.stroke();
    const side = all.reduce((s, l) => s + l.wind[1], 0) < 0 ? -9 : 9;                                                        // on the free side of the axis
    for (let r = step; r < span * 1.6; r += step) for (const s of [1, -1]) { const x = X(s * r); if (x > 14 && x < w - 14) g.fillText(String(r), x, Math.min(h - 8, Math.max(8, Y(0) + side))); }
    if (!all.length) { g.fillText(this.none ?? 'No ascent data', w / 2, h / 2 - 24); return this.say(null); }
    g.lineWidth = 2.4;
    let from = 0;
    for (const [to, color] of LAYERS) { const part = all.filter(l => l.h >= from && l.h <= to); from = to; if (part.length < 2) continue; g.strokeStyle = ink(color); g.beginPath(); part.forEach((l, i) => i ? g.lineTo(X(l.wind[0]), Y(l.wind[1])) : g.moveTo(X(l.wind[0]), Y(l.wind[1]))); g.stroke(); }
    g.textAlign = 'left';
    for (const l of this.marks) { const x = X(l.wind[0]), y = Y(l.wind[1]); g.beginPath(); g.arc(x, y, 3.5, 0, 7); g.fillStyle = ink('--viz-ink-2'); g.strokeStyle = ink('--viz-surface'); g.lineWidth = 3; g.stroke(); g.fill(); g.fillText(l.h ? `${l.h / 1000}` : '0', x + 7, y - 7); }
    if (right) { const x = X(right[0]), y = Y(right[1]); g.strokeStyle = ink('--viz-ink-2'); g.lineWidth = 1.6; g.beginPath(); g.moveTo(x - 5, y); g.lineTo(x + 5, y); g.moveTo(x, y - 5); g.lineTo(x, y + 5); g.stroke(); g.fillStyle = ink('--viz-ink-2'); g.fillText('RM', x + 8, y + 1); }
    let l = null;
    if (this.at) { let gap = Infinity; for (const q of all) { const e = Math.hypot(X(q.wind[0]) - this.at[0], Y(q.wind[1]) - this.at[1]); if (e < gap) { gap = e; l = q; } } if (gap > 60) l = null; }
    if (l) { g.beginPath(); g.arc(X(l.wind[0]), Y(l.wind[1]), 4.5, 0, 7); g.fillStyle = ink(LAYERS.find(q => l.h <= q[0])[1]); g.strokeStyle = ink('--viz-surface'); g.lineWidth = 3; g.stroke(); g.fill(); }
    this.say(l && [`${grouped(l.h)} m above ground`, `Wind ${Math.round(fromOf(l.wind))}° / ${number(speedOf(l.wind), 1)} m/s`], l && X(l.wind[0]), l && Y(l.wind[1]) + (Y(l.wind[1]) > 60 ? -54 : 14));
    this.canvas.setAttribute('aria-label', `Hodograph up to ${all.at(-1).h / 1000} km above the ground`);
  }
}

/* ── Values against the height ──────────────────────────────────────────────────────────────── */
const columns = new Set();
export class Column extends Diagram {
  // series: [{ name, color, digits, unit, value(level), dots }], range [low, high] or none
  constructor(canvas, series, range = null) { super(canvas); this.series = series; this.range = range; columns.add(this); }
  set(levels) { this.levels = levels.filter(l => l.z !== null); this.touch(); }
  point(x, y) {                                              // the same height in all of them
    const z = y === null || !this.scale ? null : this.scale(y);
    for (const c of columns) { c.height = z; c.touch(); }
  }

  draw() {
    const d = this.begin();
    if (!d) return;
    const { g, w, h, ink } = d, all = this.levels ?? [], left = 26, right = w - 8, top = 8, bottom = h - 20;
    let low = Infinity, high = -Infinity, roof = 1000, floor = Infinity;
    for (const l of all) { roof = Math.max(roof, l.z); floor = Math.min(floor, l.z); for (const s of this.series) { const v = s.value(l); if (v !== null && v !== undefined) { low = Math.min(low, v); high = Math.max(high, v); } } }
    if (!Number.isFinite(floor)) floor = 0;
    floor = Math.min(0, floor);
    if (this.range) [low, high] = this.range;
    else {
      if (!Number.isFinite(low)) { low = 0; high = 1; }
      const step = ticks(high - low || 1);
      low = Math.floor(low / step) * step; high = Math.max(low + step, Math.ceil(high / step) * step);
    }
    const Y = z => bottom - (z - floor) / (roof - floor) * (bottom - top), X = v => left + (v - low) / (high - low) * (right - left), step = this.range ? (high - low) / 4 : ticks(high - low), km = roof > 24000 ? 5000 : roof > 9000 ? 2000 : roof > 2500 ? 1000 : 500;
    this.scale = y => floor + (bottom - y) / (bottom - top) * (roof - floor);
    g.strokeStyle = ink('--viz-grid'); g.fillStyle = ink('--viz-ink-2'); g.lineWidth = 1; g.textBaseline = 'middle'; g.beginPath();
    g.textAlign = 'right';
    for (let z = Math.ceil(floor / km) * km; z <= roof; z += km) { g.moveTo(left, Y(z)); g.lineTo(right, Y(z)); g.fillText(km < 1000 ? (z / 1000).toFixed(1) : String(z / 1000), left - 5, Y(z)); }
    g.stroke();
    g.textAlign = 'center';
    const marks = [];
    for (let v = low; v <= high + step / 2; v += step) { const text = number(v, step < 1 ? 1 : 0), wide = g.measureText(text).width / 2; marks.push([text, Math.min(X(v), w - wide - 1), wide, Math.round(v / step)]); }
    const tight = marks.some((m, i) => i && m[1] - m[2] < marks[i - 1][1] + marks[i - 1][2] + 5);                          // then only every second one
    for (const [text, x, , n] of marks) if (!tight || n % 2 === 0) g.fillText(text, x, h - 7);
    for (const s of this.series) {
      g.strokeStyle = g.fillStyle = ink(s.color); g.lineWidth = 2;
      const line = new Path2D();
      let pen = false, seen = -9;
      for (const l of all) {
        const v = s.value(l);
        if (v === null || v === undefined) { pen = false; continue; }
        if (s.dots) { if (Math.abs(Y(l.z) - seen) > 1.5) { seen = Y(l.z); line.moveTo(X(v) + 1.3, seen); line.arc(X(v), seen, 1.3, 0, 7); } continue; }
        pen ? line.lineTo(X(v), Y(l.z)) : line.moveTo(X(v), Y(l.z));
        pen = true;
      }
      s.dots ? g.fill(line) : g.stroke(line);
    }
    if (!all.length) { g.fillStyle = ink('--viz-ink-2'); g.fillText('No data', (left + right) / 2, h / 2); }

    const l = this.height === null || this.height === undefined || !all.length ? null : nearest(all, x => x.z, this.height);
    if (l) {
      g.strokeStyle = ink('--viz-axis'); g.lineWidth = 1; g.beginPath(); g.moveTo(left, Y(l.z)); g.lineTo(right, Y(l.z)); g.stroke();
      for (const s of this.series) { const v = s.value(l); if (v === null || v === undefined) continue; g.beginPath(); g.arc(X(v), Y(l.z), 4, 0, 7); g.fillStyle = ink(s.color); g.strokeStyle = ink('--viz-surface'); g.lineWidth = 3; g.stroke(); g.fill(); }
    }
    this.say(l && [`${grouped(l.z)} m`, ...this.series.map(s => { const v = s.value(l); return `${this.series.length > 1 ? s.name + ' ' : ''}${v === null || v === undefined ? '–' : `${number(v, s.digits)} ${s.unit}`}`; })], (left + right) / 2, l && (Y(l.z) > h / 2 ? Y(l.z) - 66 : Y(l.z) + 12));
    this.canvas.setAttribute('aria-label', `${this.series.map(s => s.name).join(' and ')} against the height`);
  }
}
function ticks(range) { const raw = range / 4, power = 10 ** Math.floor(Math.log10(raw)), f = raw / power; return (f < 1.5 ? 1 : f < 3.5 ? 2 : f < 7.5 ? 5 : 10) * power; }

/* ── Waterfall: the last seconds of the radio spectrum, newest on top ───────────────────────── */
const HEAT = Array.from({ length: 256 }, (_, i) => {         // one hue from dark to light
  const x = i / 255, stops = [[8, 13, 24], [36, 32, 58], [128, 46, 44], [255, 107, 44], [255, 236, 214]], at = Math.min(3.999, x * 4), n = Math.floor(at), f = at - n;
  return stops[n].map((c, k) => Math.round(c + (stops[n + 1][k] - c) * f));
});
export class Waterfall {
  constructor(canvas) { this.canvas = canvas; this.g = canvas.getContext('2d'); }
  add(power) {
    const c = this.canvas, n = power.length;
    if (c.width !== n) { c.width = n; c.height = 160; this.g.fillStyle = `rgb(${HEAT[0]})`; this.g.fillRect(0, 0, n, c.height); }
    const floor = power.slice().sort()[n >> 1], row = this.g.createImageData(n, 1);
    for (let i = 0; i < n; i++) { const [r, gr, b] = HEAT[Math.max(0, Math.min(255, Math.round((10 * Math.log10(power[i] / floor + 1e-9) + 3) / 27 * 255)))]; row.data.set([r, gr, b, 255], 4 * i); }
    this.g.drawImage(c, 0, 1);
    this.g.putImageData(row, 0, 0);
  }
}
