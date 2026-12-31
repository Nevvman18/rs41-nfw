// The radio signal of the NFW Sounding Protocol: from the samples of an RTL-SDR stick to frames.
//
// The stick is tuned 60 kHz below the sonde and delivers 240 000 samples per second. The signal is shifted to
// the middle and thinned out to 120 000, which leaves room for a stick that is off by up to 45 kHz (100 ppm).
// A spectrum of the last quarter of a second shows where something transmits. There the known beginning of a frame is
// looked for, which gives the time to a fraction of a bit and the frequency to a few hertz.
// Each bit is then judged together with up to four on each side: the signal is compared with all sequences they
// could have been. That finds frames in noise in which an FM demodulator hears nothing any more.

import { BAUD, BITS, Memory, SYNC, decode } from './frame.js';

export const RATE = 240000, BELOW = 60000;                  // samples per second, tuned this far below the sonde
export const WIDE = RATE / 2;
const SYMBOL = WIDE / BAUD, DEVIATION = 3 * 625 * 26 / 30;      // the crystal of the sonde has 26 MHz, not 30
export const FFT = 1024;
const RING = 1 << 19, BIN = WIDE / FFT, FFTS = 6;
export const BLOCK = FFT * FFTS;                            // samples between two looks at the spectrum
const REACH = Math.round(47000 / BIN);                      // bins on each side in which a sonde is looked for
const HEAD = 8 * SYNC.length;                               // bits

/* ── Filters ────────────────────────────────────────────────────────────────────────────────── */
function lowPass(taps, cutoff) {                            // cutoff as a part of the sample rate, Blackman window
  const h = Float32Array.from({ length: taps }, (_, i) => {
    const t = i - (taps - 1) / 2, x = 2 * Math.PI * i / (taps - 1);
    return (t ? Math.sin(2 * Math.PI * cutoff * t) / (Math.PI * t) : 2 * cutoff) * (.42 - .5 * Math.cos(x) + .08 * Math.cos(2 * x));
  }), sum = h.reduce((a, b) => a + b);
  return h.map(x => x / sum);
}
const HALF = lowPass(59, .25), CHANNEL = lowPass(161, 4800 / WIDE);

/* ── The signal of one bit, which depends on its neighbours ─────────────────────────────────────
   GFSK: the frequency goes from one bit to the next like a step through a Gaussian filter (BT = 0.5).
   WAVE[8 * i + c] is the phase at sample i of 5, TURN[c] at the end; c = bit before, bit, bit after */
const SAMPLES = 5, STEP = SYMBOL / SAMPLES;
const WAVE = new Float32Array(8 * SAMPLES), TURN = new Float32Array(8);
{
  const fine = 200, share = t => {                          // of the bit in the middle, t in bits from its centre
    const erf = x => { const s = Math.sign(x), u = 1 / (1 + .3275911 * (x = Math.abs(x))); return s * (1 - ((((1.061405429 * u - 1.453152027) * u + 1.421413741) * u - .284496736) * u + .254829592) * u * Math.exp(-x * x)); };
    const k = 2 * Math.PI * .5 / Math.sqrt(2 * Math.LN2);
    return (erf(k * (t + .5)) - erf(k * (t - .5))) / 2;
  };
  for (let c = 0; c < 8; c++) {
    let phase = 0;
    for (let i = 0; i < fine; i++) {
      const t = (i + .5) / fine - .5, shares = [share(t + 1), share(t), share(t - 1)], sum = shares[0] + shares[1] + shares[2];
      if (i % (fine / SAMPLES) === fine / SAMPLES / 2) WAVE[8 * ((i / (fine / SAMPLES)) | 0) + c] = phase;
      phase += 2 * Math.PI * DEVIATION / BAUD / fine * shares.reduce((a, s, n) => a + (c >> (2 - n) & 1 ? s : -s), 0) / sum;
    }
    TURN[c] = phase;
  }
}
const bitsOf = bytes => bytes.flatMap(b => [7, 6, 5, 4, 3, 2, 1, 0].map(i => b >> i & 1));
const HEAD_BITS = bitsOf(SYNC), HEAD_RE = new Float32Array(HEAD * SAMPLES), HEAD_IM = new Float32Array(HEAD * SAMPLES);
for (let k = 0, phase = 0; k < HEAD; k++) {                 // the beginning of every frame
  const c = (HEAD_BITS[k - 1] ?? 0) << 2 | HEAD_BITS[k] << 1 | (HEAD_BITS[k + 1] ?? 0);
  for (let i = 0; i < SAMPLES; i++) { HEAD_RE[k * SAMPLES + i] = Math.cos(phase + WAVE[8 * i + c]); HEAD_IM[k * SAMPLES + i] = Math.sin(phase + WAVE[8 * i + c]); }
  phase += TURN[c];
}

/* ── Fourier transform ──────────────────────────────────────────────────────────────────────── */
const COS = Float32Array.from({ length: FFT / 2 }, (_, i) => Math.cos(2 * Math.PI * i / FFT)), SIN = Float32Array.from({ length: FFT / 2 }, (_, i) => -Math.sin(2 * Math.PI * i / FFT));
export const HANN = Float32Array.from({ length: FFT }, (_, i) => .5 - .5 * Math.cos(2 * Math.PI * i / FFT));
export const REVERSED = Uint16Array.from({ length: FFT }, (_, i) => { let r = 0; for (let b = 1; b < FFT; b <<= 1) r = r << 1 | (i & b ? 1 : 0); return r; });
export function transform(re, im) {                                // in place, the input in REVERSED order
  for (let size = 2; size <= FFT; size <<= 1) {
    const half = size >> 1, step = FFT / size;
    for (let from = 0; from < FFT; from += size) for (let i = 0; i < half; i++) {
      const c = COS[i * step], s = SIN[i * step], a = from + i, b = a + half, x = re[b] * c - im[b] * s, y = re[b] * s + im[b] * c;
      re[b] = re[a] - x; im[b] = im[a] - y; re[a] += x; im[a] += y;
    }
  }
}
const middle = values => values.slice().sort()[values.length >> 1];

export class Demodulator {
  // tell(what, details): 'frame' { data, wrong, offset, snr, late } and 'spectrum' { power }
  constructor(tell, frequency = 437.7e6) {
    this.tell = tell;
    this.frequency = frequency;
    this.re = new Float32Array(RING); this.im = new Float32Array(RING);    // the last 4 s
    this.count = 0;                                                       // samples written to it so far
    this.tail = new Float32Array(2 * (HALF.length - 1)); this.turn = 0;
    this.power = new Float32Array(FFT); this.blocks = [];                  // spectra of the last blocks
    this.fftRe = new Float32Array(FFT); this.fftIm = new Float32Array(FFT);
    this.heard = [];                                                      // where frames came from in the last minute, when, and what they said: { offset, at, memory }
    this.taken = [];                                                      // beginning and frequency of the frames in the last second
    this.tries = 4; this.spare = 4;                                       // how often it may still look at something new, and how often closely
    this.behind = 0;                                                      // s, told by whoever brings the samples
  }

  // The samples of the stick: I, Q, I, Q... from 0 to 255
  push(bytes) {
    const n = bytes.length >> 1, keep = HALF.length - 1, x = new Float32Array(2 * (n + keep)), centre = keep >> 1;
    x.set(this.tail);
    for (let i = 0, o = 2 * keep, turn = this.turn; i < n; i++, o += 2, turn++) {
      const a = bytes[2 * i] - 127.5, b = bytes[2 * i + 1] - 127.5;
      switch (turn & 3) {                                   // 60 kHz down
        case 0: x[o] = a; x[o + 1] = b; break;
        case 1: x[o] = b; x[o + 1] = -a; break;
        case 2: x[o] = -a; x[o + 1] = -b; break;
        case 3: x[o] = -b; x[o + 1] = a;
      }
    }
    // Every second sample, starting with the parity that the last call left
    for (let i = this.turn & 1; i < n; i += 2) {
      let re = x[2 * (i + centre)] * HALF[centre], im = x[2 * (i + centre) + 1] * HALF[centre];
      for (let k = 1; k <= centre; k += 2) {                // the even ones are 0
        const h = HALF[centre + k], a = 2 * (i + centre + k), b = 2 * (i + centre - k);
        re += h * (x[a] + x[b]); im += h * (x[a + 1] + x[b + 1]);
      }
      const at = this.count++ & RING - 1;
      this.re[at] = re; this.im[at] = im;
      if (!(this.count % FFT)) this.spectrum();
    }
    this.turn = this.turn + n & 3;
    this.tail = x.slice(2 * n);
  }

  spectrum() {
    const { fftRe, fftIm, power, count } = this;
    for (let i = 0; i < FFT; i++) { const at = count - FFT + i & RING - 1, to = REVERSED[i]; fftRe[to] = this.re[at] * HANN[i]; fftIm[to] = this.im[at] * HANN[i]; }
    transform(fftRe, fftIm);
    for (let i = 0; i < FFT; i++) { const k = i + FFT / 2 & FFT - 1; power[k] += fftRe[i] ** 2 + fftIm[i] ** 2; }        // from the lowest frequency
    if (count % BLOCK) return;
    this.blocks.push(power.slice()); power.fill(0);
    this.tell('spectrum', { power: this.blocks.at(-1).slice(FFT / 2 - REACH, FFT / 2 + REACH + 1) });
    if (this.blocks.length < 8) return;
    this.blocks.shift();
    // A frame takes 6 blocks. Those that began in the oldest of the 8 are complete now, and fill these five
    this.search(count - 8 * BLOCK, this.candidates(this.blocks.slice(1, 6)));
  }

  // Where is more power than usual in a band as wide as the signal? The strongest places, in Hz from the middle
  candidates(blocks) {
    const w = 35, from = FFT / 2 - REACH - w, n = 2 * (REACH + w) + 1, sum = new Float32Array(n), band = new Float32Array(2 * REACH + 1);
    for (const b of blocks) for (let i = 0; i < n; i++) sum[i] += b[from + i];
    // Single lines are carriers, or come from the stick itself: down to the level of what is on both sides of them
    const total = new Float64Array(n + 1), mean = (a, b) => (total[Math.min(n, b + 1)] - total[Math.max(0, a)]) / Math.max(1, Math.min(n, b + 1) - Math.max(0, a));
    for (let i = 0; i < n; i++) total[i + 1] = total[i] + sum[i];
    for (let i = 0; i < n; i++) { const around = Math.max(mean(i - 10, i - 4), mean(i + 4, i + 10)); if (sum[i] > 5 * around) sum[i] = around; }
    let s = 0;
    for (let i = 0; i < n; i++) { s += sum[i]; if (i > 2 * w) s -= sum[i - 2 * w - 1]; if (i >= 2 * w) band[i - 2 * w] = s; }
    const floor = middle(band), found = [], left = band.slice();
    this.heard = this.heard.filter(h => this.count - h.at < 60 * WIDE);
    // As long as frames arrive, one more place is enough
    const most = this.heard.some(h => this.count - h.at < 3 * WIDE) ? 1 : 3;
    let edges = 0;
    this.floor = floor; this.band = band;
    while (found.length < most) {
      let at = 0;
      for (let i = 1; i < left.length; i++) if (left[i] > left[at]) at = i;
      if (left[at] < 1.25 * floor) break;
      let weight = 0, place = 0;
      for (let i = Math.max(0, at - 12); i <= Math.min(n - 1, at + 2 * w + 12); i++) { const x = Math.max(0, sum[i] - floor / (2 * w + 1)); weight += x; place += x * i; }
      const offset = (place / weight - w - REACH) * BIN;
      // Next to a strong signal there are only its own edges
      if (!found.some(f => Math.abs(f.offset - offset) < 12000 && left[at] < f.power / 30)) found.push({ offset, power: left[at] });
      else if (++edges > 5) break;
      left.fill(0, Math.max(0, at - 2 * w), at + 2 * w + 1);
    }
    const offsets = found.map(f => f.offset);
    for (const h of this.heard) if (!offsets.some(f => Math.abs(f - h.offset) < 500)) offsets.push(h.offset);
    return offsets;
  }

  // The signal around a frequency at the given places of the ring, 5 samples per bit
  channel(offset, start, step, n, re, im) {
    const w = -2 * Math.PI * offset / WIDE, centre = CHANNEL.length >> 1;
    for (let i = 0; i < n; i++) {
      const at = Math.round(start + i * step);
      let a = CHANNEL[centre] * this.re[at & RING - 1], b = CHANNEL[centre] * this.im[at & RING - 1];
      for (let k = 1; k <= centre; k++) {                   // the filter is turned to the frequency, not the signal
        const h = CHANNEL[centre + k], c = h * this.cos[k], s = h * this.sin[k], p = at + k & RING - 1, q = at - k & RING - 1;
        const pr = this.re[p], pi = this.im[p], qr = this.re[q], qi = this.im[q];
        a += c * (pr + qr) - s * (pi - qi);
        b += c * (pi + qi) + s * (pr - qr);
      }
      const phase = w * (at - start), c = Math.cos(phase), s = Math.sin(phase);
      re[i] = a * c - b * s; im[i] = a * s + b * c;
    }
  }
  tune(offset) {
    const w = -2 * Math.PI * offset / WIDE;
    this.cos = Float32Array.from({ length: CHANNEL.length }, (_, k) => Math.cos(w * k)); this.sin = Float32Array.from({ length: CHANNEL.length }, (_, k) => Math.sin(w * k));
  }

  search(from, offsets) {
    const starts = Math.ceil(BLOCK / STEP), n = starts + HEAD * SAMPLES + 4, re = new Float32Array(n), im = new Float32Array(n), hits = [];
    for (const offset of offsets) {
      this.tune(offset);
      this.channel(offset, from + STEP / 2, STEP, n, re, im);
      let best = { score: 0 };
      for (let s = 0; s < starts; s += 2) { const r = match(re, im, s, BAUD / 32, 8); if (r.score > best.score) best = { ...r, s }; }
      if (best.score < .2) continue;
      hits.push({ score: best.score, offset: offset + best.offset, start: from + best.s * STEP });
    }
    // First where the last frames came from. Of the rest at most ten in a second, the best ones: a strong signal nearby, like
    // another mode of the same sonde, makes dozens of false beginnings, and the receiver would be late, more so every minute
    for (const h of hits) h.known = this.heard.some(k => Math.abs(k.offset - h.offset) < 500);
    hits.sort((a, b) => b.known - a.known || b.score - a.score);
    this.tries = Math.min(4, this.tries + BLOCK / WIDE * 10); this.spare = Math.min(4, this.spare + BLOCK / WIDE * 4);
    this.taken = this.taken.filter(t => t.start > from - WIDE);
    for (const hit of hits) if (!this.taken.some(t => Math.abs(t.start - hit.start) < BITS * SYMBOL * .95 && Math.abs(t.offset - hit.offset) < 6000) && (hit.known || this.behind < .5 && this.tries >= 1 && this.tries--)) this.receive(hit);
  }

  receive({ offset, start, known }) {
    // Closer: the beginning to a tenth of a bit, the frequency to a few hertz
    const n = HEAD * SAMPLES, re = new Float32Array(n), im = new Float32Array(n);
    let best = { score: 0 };
    this.tune(offset);
    for (let shift = -12; shift <= 12; shift += 3) {
      this.channel(offset, start + shift + STEP / 2, STEP, n, re, im);
      const r = match(re, im, 0, BAUD / 96, 2);
      if (r.score > best.score) best = { ...r, shift };
    }
    offset += best.offset + best.rest; start += best.shift;

    // The same crystal of the stick makes both errors: a frequency that is off tells how long a bit really is
    const symbol = SYMBOL * (1 - offset / this.frequency), all = BITS * SAMPLES, sRe = new Float32Array(all), sIm = new Float32Array(all);
    this.tune(offset);
    this.channel(offset, start + STEP / 2, symbol / SAMPLES, all, sRe, sIm);
    const errors = new Float32Array(2), first = judge(sRe, sIm, 5);
    const memory = this.heard.find(h => Math.abs(h.offset - offset) < 1000)?.memory ?? new Memory(), guesses = memory.guess(start / WIDE);
    let frame = decode(first);
    // The close look finds the weakest frames and takes ten times as long. So only for something that looks like data
    if (!frame && (known || this.spare >= 1) && this.behind < .5 && random(first)) {
      if (!known) this.spare--;
      frame = decode(judge(sRe, sIm, 9, errors), guesses) ?? (Math.hypot(...errors) > 15 ? decode(judge(...straighten(sRe, sIm, errors), 9), guesses) : null);
    }
    if (!frame) return;
    this.taken.push({ start, offset });
    memory.learn(frame.data, start / WIDE);
    this.heard = [{ offset, at: this.count, memory }, ...this.heard.filter(h => Math.abs(h.offset - offset) > 1000)].slice(0, 3);
    const bin = Math.round(offset / BIN) + REACH, ratio = Math.max(...this.band.slice(Math.max(0, bin - 5), bin + 6)) / this.floor - 1;
    this.tell('frame', { ...frame, offset, snr: 10 * Math.log10(Math.max(ratio, .01) * 71 * BIN / BAUD), late: (this.count - start) / WIDE + this.behind });
  }
}

// How well does the beginning of a frame fit at sample s? Compares ten pieces of it, each on its own, with
// frequencies up to reach steps away. 1 = perfect, noise gives about 0.1
const PIECES = 10, PIECE = HEAD / PIECES;
const bitRe = new Float32Array(HEAD), bitIm = new Float32Array(HEAD), sumRe = new Float32Array(PIECES), sumIm = new Float32Array(PIECES);
function match(re, im, s, step, reach) {
  let energy = 1e-9;
  for (let k = 0, o = 0; k < HEAD; k++) {
    let a = 0, b = 0;
    for (let i = 0; i < SAMPLES; i++, o++) {
      const x = re[s + o], y = im[s + o], c = HEAD_RE[o], d = HEAD_IM[o];
      a += x * c + y * d; b += y * c - x * d; energy += x * x + y * y;
    }
    bitRe[k] = a; bitIm[k] = b;
  }
  let score = 0, offset = 0, rest = 0;
  for (let f = -reach; f <= reach; f++) {
    const w = -2 * Math.PI * f * step / BAUD, c = Math.cos(w), d = Math.sin(w);
    let total = 0;
    for (let p = 0; p < PIECES; p++) {
      let a = 0, b = 0;                                     // Horner: sum of z * turn^k
      for (let k = (p + 1) * PIECE - 1; k >= p * PIECE; k--) { const t = a * c - b * d + bitRe[k]; b = a * d + b * c + bitIm[k]; a = t; }
      total += a * a + b * b; sumRe[p] = a; sumIm[p] = b;
    }
    if (total <= score) continue;
    score = total; offset = f * step;
    let x = 0, y = 0;                                       // the turn from piece to piece is what is left of the frequency
    for (let p = 1; p < PIECES; p++) { x += sumRe[p] * sumRe[p - 1] + sumIm[p] * sumIm[p - 1]; y += sumIm[p] * sumRe[p - 1] - sumRe[p] * sumIm[p - 1]; }
    const turn = Math.atan2(y, x) - 2 * Math.PI * offset * PIECE / BAUD;
    rest = Math.atan2(Math.sin(turn), Math.cos(turn)) / (2 * Math.PI * PIECE / BAUD);
  }
  return { score: score / (energy * PIECE * SAMPLES), offset, rest };
}

// Every bit after the sync word: > 0 for 1, < 0 for 0, the farther the surer. For each group of bits, the best
// sequence with a 1 in the middle against the best with a 0. Nine bits find more in the noise than five, but
// take sixteen times as long
function judge(re, im, GROUP, errors) {
  const cRe = new Float32Array(8 * BITS), cIm = new Float32Array(8 * BITS), soft = new Float32Array(BITS - HEAD);
  for (let c = 0; c < 8; c++) {
    const cos = [], sin = [];
    for (let i = 0; i < SAMPLES; i++) { cos.push(Math.cos(WAVE[8 * i + c])); sin.push(Math.sin(WAVE[8 * i + c])); }
    for (let k = 0; k < BITS; k++) {
      let a = 0, b = 0;
      for (let i = 0; i < SAMPLES; i++) { const x = re[k * SAMPLES + i], y = im[k * SAMPLES + i]; a += x * cos[i] + y * sin[i]; b += y * cos[i] - x * sin[i]; }
      cRe[8 * k + c] = a; cIm[8 * k + c] = b;
    }
  }
  const turnRe = TURN.map(Math.cos), turnIm = TURN.map(x => -Math.sin(x));
  // Backwards through the group: the sum over the rest of the bits, turned by the phase of this one
  // On the way the phase between both halves of each group tells how far off the frequency is, at the beginning
  // and at the end of the frame
  const halfRe = [0, 0], halfIm = [0, 0], HALF_GROUP = GROUP >> 1;
  const levels = Array.from({ length: GROUP + 1 }, (_, i) => [new Float32Array(4 << i), new Float32Array(4 << i)]);
  for (let bit = HEAD; bit < BITS; bit++) {
    const first = bit - (GROUP >> 1), last = Math.min(BITS - 1, first + GROUP - 1), size = last - first + 1;
    levels[0][0].fill(0); levels[0][1].fill(0);
    // levels[n] holds, for all values of the last n + 2 bits, the sum over the last n
    for (let n = 1; n <= size; n++) {
      const k = last - n + 1, [pr, pi] = levels[n - 1], [qr, qi] = levels[n], count = 4 << n, mask = (count >> 1) - 1;
      for (let v = 0; v < count; v++) {
        const c = v >> n - 1, r = pr[v & mask], i = pi[v & mask], o = 8 * k + c;
        qr[v] = cRe[o] + r * turnRe[c] - i * turnIm[c];
        qi[v] = cIm[o] + r * turnIm[c] + i * turnRe[c];
      }
    }
    const [qr, qi] = levels[size], place = last - bit + 1;
    let one = 0, zero = 0, first1 = 0, first0 = 0;
    for (let v = 0; v < qr.length; v++) { const m = qr[v] * qr[v] + qi[v] * qi[v]; if (v >> place & 1) { if (m > one) { one = m; first1 = v; } } else if (m > zero) { zero = m; first0 = v; } }
    if (errors && size === GROUP) {
      // The best sequence: the sum over its last bits, turned to the beginning, against the sum over the others
      const v = one > zero ? first1 : first0, [hr, hi] = levels[HALF_GROUP], u = v & (4 << HALF_GROUP) - 1;
      let r = hr[u], i = hi[u];
      for (let n = HALF_GROUP + 1; n <= GROUP; n++) { const c = v >> n - 1 & 7, t = r * turnRe[c] - i * turnIm[c]; i = r * turnIm[c] + i * turnRe[c]; r = t; }
      const a = qr[v] - r, b = qi[v] - i, side = bit < (HEAD + BITS) / 2 ? 0 : 1;
      halfRe[side] += r * a + i * b; halfIm[side] += i * a - r * b;
    }
    soft[bit - HEAD] = Math.sqrt(one) - Math.sqrt(zero);
  }
  if (errors) for (const side of [0, 1]) errors[side] = Math.atan2(halfIm[side], halfRe[side]) / Math.PI * BAUD / GROUP;      // Hz, the halves are half a group apart
  return soft;
}

// The data are scrambled: they change from one bit to the next in half of all cases. A carrier or a slow tone does not
function random(soft) {
  let turns = 0;
  for (let k = 1; k < soft.length; k++) turns += soft[k] > 0 !== soft[k - 1] > 0;
  return Math.abs(turns / soft.length - .5) < .07;
}

// Turns a frame straight whose frequency changes along the way: errors in Hz in the middle of its halves
function straighten(re, im, [begin, end]) {
  const n = re.length, slope = (end - begin) / (n / 2), a = new Float32Array(n), b = new Float32Array(n);
  for (let i = 0; i < n; i++) {
    const x = i - n / 4, w = -2 * Math.PI * (begin * x + slope * x * x / 2) / (BAUD * SAMPLES), c = Math.cos(w), d = Math.sin(w);
    a[i] = re[i] * c - im[i] * d; b[i] = re[i] * d + im[i] * c;
  }
  return [a, b];
}
