// Trend charts of Ground Control: one line per pane, sharp on any screen, with the value
// under the pointer. A chart with two panes shares the time axis, never the vertical one.

const KEEP = 40000, DRAWN = 1500;    // points in memory, and at most in a picture
const PAD = { top: 8, right: 48, bottom: 18, left: 2 }, GAP = 20;

const charts = new Set();
let frame = 0;
const spans = {};                    // of every page with charts
const redraw = () => { frame ||= requestAnimationFrame(() => { frame = 0; charts.forEach(c => c.dirty && c.draw()); }); };

const ago = s => s < 1.5 ? 'now' : s < 90 ? `${Math.round(s)} s ago` : s < 5400 ? `${Math.round(s / 60)} min ago` : `${(s / 3600).toFixed(1)} h ago`;
const signed = (v, digits) => (+v.toFixed(digits) || 0).toFixed(digits).replace('-', '−').replace(/^(−?)(\d{2,})(\d{3})(?!\d)/, '$1$2\u00A0$3');
const hour = (s, seconds) => new Date(s * 1000).toISOString().slice(11, seconds ? 19 : 16);

export class TrendChart {
  // panes: [{ label, unit, digits, color, span }], color is the name of a CSS variable, span the least height of the axis.
  // spark: only the line, for a small tile. page: whose choice of the time shown it follows. utc: the times are those of the
  // sonde and are written as such, otherwise as the time that has passed
  constructor(canvas, panes, { spark = false, page = 'ground', utc = false } = {}) {
    this.canvas = canvas;
    this.panes = panes;
    this.spark = spark;
    this.page = page;
    this.utc = utc;
    this.points = [];                // [time in seconds, value of pane 0, value of pane 1...]
    this.pointer = null;
    canvas.setAttribute('role', 'img');
    if (!spark) {
      this.tip = document.createElement('div');
      this.tip.className = 'chart-tip';
      this.tip.hidden = true;
      canvas.parentElement.classList.add('chart-box');
      canvas.after(this.tip);
      canvas.addEventListener('pointermove', e => { this.pointer = e.offsetX; this.touch(); });
      canvas.addEventListener('pointerleave', () => { this.pointer = null; this.touch(); });
    }
    new ResizeObserver(() => this.touch()).observe(canvas);     // also when its tab is opened
    charts.add(this);
  }

  touch() { this.dirty = true; redraw(); }

  push(time, ...values) {
    if (values.every(v => !Number.isFinite(v))) return;
    this.points.push([time, ...values.map(v => Number.isFinite(v) ? v : null)]);
    if (this.points.length > KEEP) this.points = this.points.filter((_, i) => i % 2);      // half a day: the whole session stays visible
    this.touch();
  }

  clear() { this.points = []; this.touch(); }

  // Round times between the two ends of the axis, as many as fit
  times(g, h, t0, t1, X, from, to) {
    const step = [60, 120, 300, 600, 900, 1800, 3600, 7200, 14400].find(s => X(t0 + s) - X(t0) > 62);
    g.textAlign = 'center';
    if (step) for (let t = Math.ceil(t0 / step) * step; t < t1; t += step) if (X(t) - 15 > from && X(t) + 15 < to) g.fillText(hour(t), X(t), h - 6);
  }

  draw() {
    const c = this.canvas, w = c.clientWidth, h = c.clientHeight, all = this.points;
    if (w < 20 || h < 12) return;        // its tab is closed; it is drawn once the tab opens
    this.dirty = false;
    const zoom = c.getBoundingClientRect().width / w, dpr = (devicePixelRatio || 1) * zoom;
    c.width = Math.round(w * dpr); c.height = Math.round(h * dpr);
    const g = c.getContext('2d'), css = getComputedStyle(c), ink = n => css.getPropertyValue(n).trim();
    g.scale(dpr, dpr);
    g.font = `11px ${css.getPropertyValue('--viz-font') || 'sans-serif'}`;
    g.textBaseline = 'middle';

    const span = spans[this.page] ?? 0, last = all.length ? all[all.length - 1][0] : 1, from = span ? last - span : -Infinity;
    const first = all.length && all[0][0] < from ? Math.max(0, all.findIndex(p => p[0] >= from) - 1) : 0, every = Math.ceil((all.length - first) / DRAWN);
    const pts = first || every > 1 ? all.filter((_, i) => i >= first && (i % every === 0 || i === all.length - 1)) : all;
    const pad = this.spark ? { top: 4, right: 5, bottom: 4, left: 1 } : this.panes.length > 1 ? { ...PAD, top: 17 } : PAD, gap = GAP;
    const paneH = (h - pad.top - pad.bottom - gap * (this.panes.length - 1)) / this.panes.length;
    const right = w - pad.right, t1 = last, t0 = pts.length > 1 ? Math.max(pts[0][0], from) : t1 - 1, X = t => pad.left + (t - t0) / (t1 - t0) * (right - pad.left);
    const near = this.pointer === null || !pts.length ? null
      : pts.reduce((a, p) => Math.abs(X(p[0]) - this.pointer) < Math.abs(X(a[0]) - this.pointer) ? p : a);

    this.panes.forEach((pane, i) => {
      const top = pad.top + i * (paneH + gap), values = pts.map(p => p[i + 1]).filter(v => v !== null);
      let lo = Infinity, hi = -Infinity;
      for (const v of values) { if (v < lo) lo = v; if (v > hi) hi = v; }
      if (!values.length) { lo = 0; hi = 1; }
      const least = pane.span ?? 4 * 10 ** -pane.digits;        // do not blow up the noise of the last digit
      if (hi - lo < least) { const mid = (hi + lo) / 2; lo = lo >= 0 ? Math.max(0, mid - least / 2) : mid - least / 2; hi = lo + least; }
      const Y = v => top + paneH - (v - lo) / (hi - lo) * paneH, color = ink(pane.color);

      if (!this.spark) {
        g.strokeStyle = ink('--viz-grid'); g.lineWidth = 1 / dpr; g.beginPath();
        for (const f of [0, .5, 1]) { const y = top + paneH * f; g.moveTo(pad.left, y); g.lineTo(right, y); }
        g.stroke();
        g.fillStyle = ink('--viz-ink-2'); g.textAlign = 'left';
        if (values.length) for (const v of [hi, lo]) g.fillText(signed(v, pane.digits), right + 7, Y(v));
        if (this.panes.length > 1) g.fillText(`${pane.label}, ${pane.unit}`, pad.left, top - 8);
      }
      if (!pts.length) return;

      g.save();
      g.beginPath(); g.rect(pad.left - 2, 0, right - pad.left + 8, h); g.clip();
      const line = new Path2D();
      let pen = false, end = null, begin = null;
      for (const p of pts) {
        const v = p[i + 1];
        if (v === null) { pen = false; continue; }
        pen ? line.lineTo(X(p[0]), Y(v)) : line.moveTo(X(p[0]), Y(v));
        pen = true; end = p; begin ??= p;
      }
      if (end && end !== begin && this.panes.length === 1) {          // a breath of colour under a single line
        const area = new Path2D(line), shade = g.createLinearGradient(0, top, 0, top + paneH);
        area.lineTo(X(end[0]), top + paneH); area.lineTo(X(begin[0]), top + paneH);
        shade.addColorStop(0, color); shade.addColorStop(1, 'transparent');
        g.globalAlpha = .13; g.fillStyle = shade; g.fill(area); g.globalAlpha = 1;
      }
      g.strokeStyle = color; g.lineWidth = this.spark ? 1.75 : 2; g.lineJoin = g.lineCap = 'round'; g.stroke(line);
      g.restore();
      const mark = near && near[i + 1] !== null ? near : end;
      if (mark) {
        g.beginPath(); g.arc(X(mark[0]), Y(mark[i + 1]), this.spark ? 2.6 : 4, 0, 7);
        g.fillStyle = color;
        if (!this.spark) { g.strokeStyle = ink('--viz-surface'); g.lineWidth = 4; g.stroke(); }
        g.fill();
      }
    });

    const now = pts.length && pts[pts.length - 1];
    c.setAttribute('aria-label', this.panes.map((p, i) =>
      `${p.label}: ${now && now[i + 1] !== null ? `${signed(now[i + 1], p.digits)} ${p.unit}` : 'no data yet'}`).join('. '));
    if (this.spark) return;

    g.fillStyle = ink('--viz-ink-2');
    if (pts.length > 1) {
      const ends = this.utc ? [hour(t0, t1 - t0 < 600), hour(t1, t1 - t0 < 600) + ' UTC'] : [ago(t1 - t0), 'now'];
      g.textAlign = 'left'; g.fillText(ends[0], pad.left, h - 6);
      g.textAlign = 'right'; g.fillText(ends[1], right, h - 6);
      if (this.utc) this.times(g, h, t0, t1, X, pad.left + g.measureText(ends[0]).width + 8, right - g.measureText(ends[1]).width - 8);
    } else { g.textAlign = 'center'; g.fillText('No data yet', (pad.left + right) / 2, h / 2); }

    this.tip.hidden = !near;
    if (near) {
      const x = X(near[0]);
      g.strokeStyle = ink('--viz-axis'); g.lineWidth = 1 / dpr;
      g.beginPath(); g.moveTo(x, pad.top); g.lineTo(x, h - pad.bottom); g.stroke();
      const rows = this.panes.map((p, i) => near[i + 1] === null ? '–' : `${signed(near[i + 1], p.digits)} ${p.unit}`);
      this.tip.replaceChildren(...rows.map(r => Object.assign(document.createElement('b'), { textContent: r })),
        Object.assign(document.createElement('span'), { textContent: this.utc ? hour(near[0], true) + ' UTC' : ago(t1 - near[0]) }));
      this.tip.style.left = Math.min(Math.max(x, 40), right - 30) + 'px';
    }
  }
}

// How many of the last seconds the charts of a page show, 0 = everything
export function showLast(seconds, page = 'ground') { spans[page] = seconds; charts.forEach(c => c.touch()); }

new MutationObserver(() => charts.forEach(c => c.touch()))
  .observe(document.documentElement, { attributeFilter: ['data-theme'] });
