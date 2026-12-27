// When the sonde transmits: one minute of time slots and the waterfall a receiver would show.
// The order and the timing are those of the firmware's scheduler (schedulerLoop, sch_nextSlot).

export const MODES = {
  // seconds: how long one transmission takes with the default settings, measured in the simulator
  pip:     { name: 'Pip', color: '--viz-yellow', seconds: .5, period: 15 },
  horusV3: { name: 'Horus V3', color: '--viz-blue', seconds: 4.1, period: 15 },
  horusV2: { name: 'Horus V2', color: '--viz-green', seconds: 2.9, period: 15 },
  aprs:    { name: 'APRS', color: '--viz-orange', seconds: 1.45, period: 30 },
  rtty:    { name: 'RTTY', color: '--viz-violet', seconds: 6.1, period: 15 },
  morse:   { name: 'Morse', color: '--viz-aqua', seconds: 33, period: 15 },
  sounding: { name: 'NFW Sounding', color: '--viz-magenta', seconds: .37, period: 1 },
};
const ORDER = Object.keys(MODES);
const calm = matchMedia('(prefers-reduced-motion: reduce)');

// What one sonde sends between two times (seconds of the hour): [{ mode, start, end, slot }]
export function schedule(modes, from, to) {
  const { sounding, ...others } = modes, sent = slots(others, from, to);
  if (!sounding) return sent;
  // It has no slots: one frame after the other, unless another mode begins within 1.7 s (soundingHandler)
  const frames = [], all = slots(others, from, to + 60);
  for (let t = from; t < to; t += sounding.period) {
    const other = all.find(s => s.end > t);
    if (other && other.start < t + 1.69) { t = Math.ceil((other.end + .2) * 10) / 10 - sounding.period; continue; }
    frames.push({ mode: 'sounding', start: t, end: t + MODES.sounding.seconds });
  }
  return [...sent, ...frames];
}
function slots(modes, from, to) {
  const list = ORDER.filter(m => modes[m]).map(m => ({ mode: m, ...modes[m], length: modes[m].seconds ?? MODES[m].seconds, last: -1e9 }));
  if (!list.length) return [];
  const sent = [];
  let t = from - 180;
  const fast = list.filter(m => m.mode !== 'pip' && m.period < 5);
  if (fast.length) {                    // simple fast mode: one after the other, no clock
    const wait = Math.max(...fast.map(m => m.period));
    while (t < to) { for (const m of list) { sent.push({ mode: m.mode, start: t, end: t += m.length }); } t += wait + .8; }
    return sent.filter(s => s.end > from);
  }
  const next = (now, m) => (Math.floor((now - m.offset) / m.period) + 1) * m.period + m.offset;
  const due = list.filter(m => m.period > 0);
  if (!due.length) return [];
  for (const m of due) m.slot = next(t, m);
  while (t < to) {
    const ready = due.filter(m => m.slot <= t && t - m.last >= m.period / 2);
    if (!ready.length) { t = Math.min(...due.map(m => Math.max(m.slot, m.last + m.period / 2))); continue; }
    const m = ready.reduce((a, b) => b.slot < a.slot ? b : a);
    m.last = t;
    sent.push({ mode: m.mode, start: t, end: t + m.length, slot: m.slot });
    t += m.length;
    m.slot = next(t, m);
  }
  return sent.filter(s => s.end > from);
}

const MORSE = { 0: '-----', 1: '.----', 2: '..---', 3: '...--', 4: '....-', 5: '.....', 6: '-....', 7: '--...', 8: '---..', 9: '----.', N: '-.', C: '-.-.', A: '.-', L: '.-..' };
const keying = [...'N0CALL 5214 1893 12450'].flatMap(c => c === ' ' ? [0, 0, 0, 0] : [...[...MORSE[c]].flatMap(d => d === '-' ? [1, 1, 1, 0] : [1, 0]), 0, 0]);
const noise = i => { const x = Math.sin(i * 127.1) * 43758.5453; return x - Math.floor(x); };

// ── The waterfall ──
// The signal is made as the sonde makes it and then goes through an FFT, like in a receiver, so the
// widths are the real ones. APRS is drawn with round tones: the weak side lines of the square ones made it look too wide. Levels and colours as in the screenshots of the manual.

// Hz above the nominal frequency t seconds into a transmission, null = carrier off. The radio chip
// moves in steps of 270 Hz: 4FSK uses steps 1 to 4, RTTY 1 and 3, APRS 0 and 10.
function frequency(mode, t) {
  switch (mode) {
    case 'pip': return Math.floor(t * 10) % 2 ? null : 0;
    case 'morse': return keying[Math.floor(t / .04) % keying.length] ? 0 : null;
    case 'horusV2': case 'horusV3': {          // 100 baud. The preamble goes through the four tones in turn
      const n = Math.floor(t * 100);
      return 270 * (1 + (n < 32 ? n % 4 : Math.floor(noise(n) * 4)));
    }
    case 'rtty': {                             // 100 baud: start bit, 7 bits, 2 stop bits
      const n = Math.floor((t - .11) * 100), i = n % 10;
      return n < 0 || i > 7 || (i > 0 && noise(n) > .5) ? 810 : 270;
    }
    case 'sounding': {                         // 4800 baud, GFSK: the filter rounds the edges
      const at = t * 4800, n = Math.floor(at), bit = i => i < 320 ? i % 2 * 2 - 1 : noise(i) > .5 ? 1 : -1, x = at - n - .5;
      const edge = .5 + .5 * Math.sin(Math.PI * Math.max(-.5, Math.min(.5, Math.abs(x) - .5)));
      return 1625 * (bit(n) * (1 - edge) + bit(x < 0 ? n - 1 : n + 1) * edge);
    }
    case 'aprs': {                             // 1200 baud: a bit is one period of 1200 Hz or two of 2400 Hz, 100 flags first
      const at = t * 1200, n = Math.floor(at), low = n < 800 ? n % 8 < 7 : noise(n) > .5;
      return 1350 * (1 + Math.sin(2 * Math.PI * at * (low ? 1 : 2)));
    }
  }
  return null;
}

const N = 1024, RATE = 32000, SPAN = 16000, MIDDLE = 675;    // points of the FFT, samples per second, Hz shown per frequency and their middle
const AXIS = 26;                                               // px, the strip with the frequencies above the waterfall
const TURN = Array.from({ length: N }, (_, i) => 2 * Math.PI * i / N), COS = TURN.map(Math.cos), SIN = TURN.map(Math.sin), WINDOW = COS.map(c => (1 - c) / N);
const re = new Float64Array(N), im = new Float64Array(N);

function fft() {
  for (let i = 1, j = 0; i < N; i++) {
    let bit = N >> 1;
    for (; j & bit; bit >>= 1) j ^= bit;
    j ^= bit;
    if (i < j) { [re[i], re[j]] = [re[j], re[i]]; [im[i], im[j]] = [im[j], im[i]]; }
  }
  for (let half = 1; half < N; half *= 2) for (let i = 0; i < N; i += 2 * half) for (let k = 0; k < half; k++) {
    const w = k * N / 2 / half, a = i + k, b = a + half, x = re[b] * COS[w] + im[b] * SIN[w], y = im[b] * COS[w] - re[b] * SIN[w];
    re[b] = re[a] - x; im[b] = im[a] - y; re[a] += x; im[a] += y;
  }
}

// Power in each of the N steps of 31 Hz (the negative ones in the upper half), 1 = an unmodulated carrier
export function spectrum(mode, t, length) {
  let phase = 0, hz = 0, level = null;
  for (let i = 0; i < N; i++) {
    const at = t + i / RATE, f = at < 0 || at >= length ? null : frequency(mode, at), on = f === null ? 0 : 1;
    if (on) hz = f - MIDDLE;
    level = level === null ? on : level + (on - level) * .01;                       // the transmitter needs a few ms to come up
    phase += 2 * Math.PI * hz / RATE + .06 * (Math.random() + Math.random() - 1);                    // and its oscillator is not perfect
    re[i] = level * WINDOW[i] * Math.cos(phase); im[i] = level * WINDOW[i] * Math.sin(phase);
  }
  fft();
  return Float64Array.from(re, (x, i) => x * x + im[i] * im[i]);
}

const GRADIENT = ['000020', '000030', '000050', '000091', '1e90ff', 'ffffff', 'ffff00', 'fe6d16', 'ff0000', 'c60000'].map(c => [0, 2, 4].map(i => parseInt(c.slice(i, i + 2), 16)));
const COLORS = Array.from({ length: 256 }, (_, i) => {
  const x = i / 255 * 12, n = Math.min(GRADIENT.length - 2, Math.floor(x)), k = Math.min(1, x - n);
  return GRADIENT[n].map((v, j) => Math.round(v + (GRADIENT[n + 1][j] - v) * k));
});
const color = power => COLORS[Math.max(0, Math.min(176, Math.round((.73 + 10 * Math.log10(power) / 90) * 255)))];
const hiss = () => -Math.log((1 - Math.random()) * (1 - Math.random()) * (1 - Math.random())) / 3 * 1.55e-5;

export class RadioView {
  // sondes(): [{ name, modes: { horusV3: { period, offset, mhz, seconds? }, ... } }]
  constructor(host, sondes, { waterfall = true, fallHeight = 212 } = {}) {
    this.sondes = sondes;
    this.lines = document.createElement('canvas');
    this.lines.setAttribute('role', 'img');
    const grid = document.createElement('div');
    grid.className = 'r-grid';
    grid.append(this.lines);
    if (waterfall) {
      const box = document.createElement('div');
      box.className = 'r-fall';
      this.fall = document.createElement('canvas');
      this.fall.style.height = fallHeight + 'px';
      this.fall.setAttribute('role', 'img');
      this.fall.setAttribute('aria-label', 'Waterfall display of the transmissions, newest on top');
      box.append(this.fall);
      grid.append(box);
      this.data = document.createElement('canvas');
    }
    this.foot = document.createElement('div');
    this.foot.className = 'r-foot';
    this.foot.textContent = '\u00a0';
    this.lines.style.height = this.height() + 'px';       // from the start, so that the page does not jump
    host.append(grid, this.foot);
    new IntersectionObserver(([e]) => { this.visible = e.isIntersecting; this.wake(); }).observe(host);
    new MutationObserver(() => this.wake()).observe(document.documentElement, { attributeFilter: ['data-theme'] });
    new ResizeObserver(() => this.wake()).observe(host);
  }

  wake() {
    if (this.busy || !this.visible) return;
    this.busy = true;
    requestAnimationFrame(() => this.draw());
  }

  rows() { return this.sondes().flatMap((s, i) => ORDER.filter(m => s.modes[m]).map(m => ({ s, m, i }))); }
  height() { return 28 + 34 * this.rows().length; }

  clock() { return Date.now() + (this.skip || 0); }        // the time of the sonde, in ms
  now() { const d = new Date(this.clock()); return d.getUTCMinutes() * 60 + d.getUTCSeconds() + d.getUTCMilliseconds() / 1000; }

  draw() {
    this.busy = false;
    if (!this.visible || document.hidden) { if (this.visible) setTimeout(() => this.wake(), 500); return; }
    const now = this.now(), minute = Math.floor(now / 60) * 60, key = JSON.stringify(this.sondes()) + minute;
    if (key !== this.key) {
      this.key = key;
      this.sent = this.sondes().map(s => ({ ...s, list: schedule(s.modes, minute - 60, minute + 120) }));
    }
    this.drawLines(now, minute);
    if (this.fall) this.drawFall(now);
    // a picture every 40 ms is enough; without motion one per second
    setTimeout(() => this.wake(), calm.matches ? 1000 : 40);
  }

  drawLines(now, minute) {
    const c = this.lines, w = c.clientWidth, css = getComputedStyle(c), ink = n => css.getPropertyValue(n).trim();
    const rows = this.rows().map(({ m, i }) => ({ s: this.sent[i], m }));
    if (!w) return;
    const small = w < 520, left = small ? rows.some(r => r.m === 'sounding') ? 100 : 84 : this.sent.length > 1 ? 178 : 104, rowH = 34, top = 24, h = this.height(), dpr = devicePixelRatio || 1;
    if (c.width !== Math.round(w * dpr) || c.height !== Math.round(h * dpr)) { c.width = Math.round(w * dpr); c.height = Math.round(h * dpr); c.style.height = h + 'px'; }
    const g = c.getContext('2d'), X = t => left + (t - minute) / 60 * (w - left - 10);
    g.setTransform(dpr, 0, 0, dpr, 0, 0); g.clearRect(0, 0, w, h);
    g.font = '500 13px Inter, sans-serif'; g.textBaseline = 'middle';

    g.strokeStyle = ink('--viz-grid'); g.fillStyle = ink('--viz-ink-2'); g.lineWidth = 1; g.textAlign = 'center';
    for (let s = 0; s <= 60; s += small ? 15 : 5) {
      const x = Math.round(X(minute + s)) + .5;
      g.beginPath(); g.moveTo(x, top - 4); g.lineTo(x, h); g.stroke();
      if (s % 15 === 0) g.fillText(':' + String(s % 60).padStart(2, '0'), x, 9);
    }
    g.textAlign = 'left';
    rows.forEach(({ s, m }, i) => {
      const y = top + i * rowH + rowH / 2;
      g.fillStyle = ink('--text-strong');
      g.fillText((this.sent.length > 1 && !small ? s.name + ', ' : '') + MODES[m].name, 0, y);
      g.fillStyle = ink(MODES[m].color);
      for (const p of s.list) {
        if (p.mode !== m || p.start > minute + 60 || p.end < minute) continue;
        const a = Math.max(left, X(p.start)), b = Math.min(w - 10, X(p.end));
        g.globalAlpha = p.end < now ? .45 : 1;
        g.beginPath(); g.roundRect(a, y - 10, Math.max(3, b - a), 20, 4); g.fill();
      }
      g.globalAlpha = 1;
    });
    const x = X(now);
    g.fillStyle = ink('--signal'); g.fillRect(x - 1, top - 8, 2, h - top + 8);
    g.beginPath(); g.moveTo(x - 6, top - 14); g.lineTo(x + 6, top - 14); g.lineTo(x, top - 5); g.fill();
    c.setAttribute('aria-label', 'Transmissions in one minute: ' + rows.map(({ s, m }) => `${MODES[m].name} ${m === 'sounding' ? `every ${s.modes.sounding.period === 1 ? 'second' : s.modes.sounding.period + ' seconds'} between the others` : 'at ' + s.list.filter(p => p.mode === m && p.start >= minute).map(p => 'second ' + Math.round(p.start - minute)).join(', ')}`).join('. '));

    const only = this.sent.every(s => ORDER.every(m => m === 'sounding' || !s.modes[m]));                // the foot would flicker with a frame every second
    const onAir = this.sent.flatMap(s => s.list.filter(p => p.mode !== 'sounding' && p.start <= now && now < p.end).map(p => ({ s, p })));
    const nextOne = this.sent.flatMap(s => s.list.filter(p => p.mode !== 'sounding' && p.start > now).slice(0, 1).map(p => ({ s, p }))).sort((a, b) => a.p.start - b.p.start)[0];
    const label = ({ s, p }) => (this.sent.length > 1 ? s.name + ', ' : '') + MODES[p.mode].name;
    const text = onAir.length ? ['Transmitting: ', onAir.map(label).join(' and ')] : nextOne ? ['Next: ', `${label(nextOne)} in ${Math.ceil(nextOne.p.start - now)} s`] : only && this.sent.some(s => s.modes.sounding) ? ['Transmitting: ', `${MODES.sounding.name}, one frame ${this.sent[0].modes.sounding?.period === 10 ? 'every 10 s' : 'per second'}`] : ['', 'No mode enabled'];
    const clock = new Date(this.clock()).toISOString().slice(11, 19) + ' UTC', line = text.join('') + clock;
    if (line !== this.said) {
      this.said = line;
      const b = t => Object.assign(document.createElement('b'), { textContent: t });
      const a = document.createElement('span'), z = document.createElement('span');
      a.append(text[0], b(text[1])); z.append(b(clock));
      this.foot.replaceChildren(a, z);
    }
  }

  // The last 20 seconds. Each frequency gets its own column.
  drawFall(now) {
    const c = this.fall, w = c.clientWidth, h = c.clientHeight, dpr = Math.min(2, devicePixelRatio || 1), W = Math.round(w * dpr / 1.5), H = Math.round((h - AXIS) * dpr / 1.5);
    if (W <= 0 || H <= 0) return;                           // the guide has just been closed
    const channels = [...new Map(this.sent.flatMap(s => ORDER.filter(m => s.modes[m]).map(m => [s.modes[m].mhz, m]))).keys()].sort((a, b) => a - b);
    const key = channels.join() + W + H, step = 20 / H, d = this.data, g = d.getContext('2d', { willReadFrequently: true });
    if (key !== this.fallKey) { this.fallKey = key; d.width = W; d.height = H; this.row = Math.floor(now / step) - H; }
    const rows = Math.floor(now / step) - this.row;
    if (rows < 0 || rows > H) this.row = Math.floor(now / step) - H;
    const n = Math.min(calm.matches ? H : 40, Math.floor(now / step) - this.row);      // the first picture comes in a few parts
    if (n > 0) {
      if (n < H) g.drawImage(d, 0, 0, W, H - n, 0, n, W, H - n);
      const image = g.createImageData(W, n), px = image.data, col = W / Math.max(1, channels.length), line = new Float64Array(W);
      for (let r = 0; r < n; r++) {
        const t = (this.row + n - r) * step;
        for (let x = 0; x < W; x++) line[x] = hiss();
        for (const s of this.sent) for (const p of s.list) {
          if (t + step < p.start || t >= p.end) continue;
          const left = channels.indexOf(s.modes[p.mode].mhz) * col;
          for (let k = 0; k < 2; k++) {                       // two looks at the signal per line
            const power = spectrum(p.mode, t + k * step / 2 - p.start, p.end - p.start), share = p.mode === 'sounding' || p.mode === 'aprs' ? .1 : .5;   // as strong as the others, their faint edges would look like twice the bandwidth
            for (let x = Math.ceil(left); x < Math.min(W, left + col); x++) {
              const bin = f => Math.floor((f * SPAN - SPAN / 2) * N / RATE), to = Math.max(bin((x + 1 - left) / col), bin((x - left) / col) + 1);
              let best = 0;
              for (let i = bin((x - left) / col); i < to; i++) best = Math.max(best, power[(i + N) % N]);
              line[x] += best * share;
            }
          }
        }
        for (let x = 0; x < W; x++) px.set(color(line[x]), (r * W + x) * 4), px[(r * W + x) * 4 + 3] = 255;
      }
      g.putImageData(image, 0, 0);
      this.row += n;
    }
    if (c.width !== Math.round(w * dpr) || c.height !== Math.round(h * dpr)) { c.width = Math.round(w * dpr); c.height = Math.round(h * dpr); }
    const o = c.getContext('2d');
    o.setTransform(dpr, 0, 0, dpr, 0, 0);
    o.fillStyle = '#050a1c'; o.fillRect(0, 0, w, AXIS);
    o.imageSmoothingEnabled = false; o.drawImage(d, 0, AXIS, w, h - AXIS);
    o.font = '600 13px "IBM Plex Mono", monospace'; o.textAlign = 'center'; o.textBaseline = 'middle';
    channels.forEach((mhz, i) => {
      const x = (i + .5 - MIDDLE / SPAN) * w / channels.length;                 // the signals lie above the nominal frequency
      o.fillStyle = '#e8f0fa'; o.fillText(mhz.toFixed(3) + (w / channels.length > 110 ? ' MHz' : ''), x, 11.5); o.fillRect(Math.round(x), AXIS - 6, 1, 6);
      if (i) { o.fillStyle = 'rgba(232,240,250,.3)'; o.fillRect(Math.round(i * w / channels.length), 0, 1, h); }
    });
    const five = 5000 / SPAN * w / channels.length;          // the scale
    o.fillStyle = 'rgba(4,9,24,.82)'; o.beginPath(); o.roundRect(8, h - 38, five + 12, 30, 6); o.fill();
    o.strokeStyle = o.fillStyle = '#e8f0fa'; o.lineWidth = 1.5;
    o.beginPath(); o.moveTo(14, h - 18); o.lineTo(14, h - 13); o.lineTo(14 + five, h - 13); o.lineTo(14 + five, h - 18); o.stroke();
    o.font = '600 12px "IBM Plex Mono", monospace'; o.fillText('5 kHz', 14 + five / 2, h - 26);
  }
}

// The demo of the home page and of the guide: modes and a second sonde to switch on and off
export function demo(host, { on = ['horusV3', 'aprs', 'sounding'], offer = ['horusV3', 'aprs', 'sounding', 'rtty', 'pip'], second = true } = {}) {
  const active = new Set(on), mhz = { horusV3: 437.6, aprs: 432.5, rtty: 434.6, pip: 432.7, horusV2: 437.6, morse: 434.6, sounding: 437.7 };
  const pick = document.createElement('div');
  pick.className = 'r-pick';
  const button = (id, name, color) => {
    const b = Object.assign(document.createElement('button'), { type: 'button', textContent: name });
    b.style.setProperty('--c', `var(${color})`);
    b.setAttribute('aria-pressed', active.has(id));
    b.onclick = () => { active.has(id) ? active.delete(id) : active.add(id); b.setAttribute('aria-pressed', active.has(id)); };
    pick.append(b);
    return b;
  };
  offer.forEach(id => button(id, MODES[id].name, MODES[id].color));
  if (second) button('second', 'A second sonde, 7 s later', '--viz-axis');
  host.append(pick);
  const modes = offset => Object.fromEntries(offer.filter(id => active.has(id)).map(id => [id, { period: MODES[id].period, offset, mhz: mhz[id] + (id === 'sounding' && offset ? .02 : 0) }]));
  const view = new RadioView(host, () => active.has('second') ? [{ name: 'Sonde 1', modes: modes(0) }, { name: 'Sonde 2', modes: modes(7) }] : [{ name: 'Sonde', modes: modes(0) }]);
  return Object.assign(view, { active, pick });
}
