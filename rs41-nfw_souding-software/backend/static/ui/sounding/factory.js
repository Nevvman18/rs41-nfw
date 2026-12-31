// The signal of an RS41 that still has the firmware of the factory. Only one part of it is used: every frame carries
// 16 of the 816 bytes with the calibration of the sonde. They are complete after 51 frames, one per second.
//
// The frame, 4800 bit/s GFSK, the lowest bit of a byte first, scrambled with MASK:
//   0 header (8)   8 check bytes (2 x 24)   56 kind of the frame: 0x0F = 320 bytes, 0xF0 = 518
//   57 blocks: type, length, data, CRC-16. The first one, 0x79, is the status: number of the frame (2), serial
//      number (8), battery (1), ..., 23 number of the part (1), the part (16)
// The status block is the same in all versions. Older sondes send the GNSS measurements in the blocks 0x7C, 0x7D and
// 0x7B, newer ones in 0x82 and 0x83, so the lengths differ. The blocks are therefore followed from one to the next.
// Layout after the work of Zilog80 (github.com/rs1729/RS).

import { genuine } from '../subframe.js';
import { BLOCK, Demodulator, FFT, HANN, RATE, REVERSED, transform, WIDE } from './demod.js';
import { BAUD, crc16, repair } from './frame.js';

const HEADER = [0x86, 0x35, 0xF4, 0x40, 0x93, 0xDF, 0x1A, 0x60], CHECK = 24, FIRST = 56, SHORT = 320, LONG = 518;
const MASK = [0x96, 0x83, 0x3E, 0x51, 0xB1, 0x49, 0x08, 0x98, 0x32, 0x05, 0x59, 0x0E, 0xF9, 0x44, 0xC6, 0x26, 0x21, 0x60, 0xC2, 0xEA, 0x79, 0x5D, 0x6D, 0xA1, 0x54, 0x69, 0x47, 0x0C, 0xDC, 0xE8, 0x5C, 0xF1,
  0xF7, 0x76, 0x82, 0x7F, 0x07, 0x99, 0xA2, 0x2C, 0x93, 0x7C, 0x30, 0x63, 0xF5, 0x10, 0x2E, 0x61, 0xD0, 0xBC, 0xB4, 0xB6, 0x06, 0xAA, 0xF4, 0x23, 0x78, 0x6E, 0x3B, 0xAE, 0xBF, 0x7B, 0x4C, 0xC1];
const ones = x => { let n = 0; for (; x; x &= x - 1) n++; return n; };

/* ── From bits to the parts of the calibration ──────────────────────────────────────────────── */
// Corrects the frame in place. It has two interleaved codewords of 255 bytes. Returns the number of wrong bytes, -1 = too many
function correct(frame, length, trust) {
  let wrong = 0;
  for (const half of [0, 1]) {
    const places = Array.from({ length: 255 }, (_, i) => i < CHECK ? 8 + CHECK * half + i : FIRST + 2 * (i - CHECK) + half).reverse(), known = p => p < length;
    const word = Uint8Array.from(places, p => known(p) ? frame[p] : 0), doubtful = [...word.keys()].filter(i => known(places[i])).sort((a, b) => trust[places[a]] - trust[places[b]]);
    let fixed = -1, bytes;
    for (let n = 0; n <= 16 && fixed < 0; n += 4) {
      fixed = repair(bytes = word.slice(), doubtful.slice(0, n), CHECK);
      if (fixed >= 0 && places.some((p, i) => !known(p) && bytes[i])) fixed = -1;                       // nothing can be wrong where nothing was sent
    }
    if (fixed < 0) { wrong = -1; continue; }
    if (wrong >= 0) wrong += fixed;
    places.forEach((p, i) => { if (known(p)) frame[p] = bytes[i]; });
  }
  return wrong;
}

function blockAt(frame, at) {
  const size = frame[at + 1], end = at + 2 + size;
  return end + 2 <= frame.length && crc16(frame.subarray(at + 2, end)) === (frame[end] | frame[end + 1] << 8) ? frame.subarray(at + 2, end) : null;
}
// soft: a number for each bit from the beginning of the header, > 0 for 1, the farther from 0 the more certain.
// Returns { number, serial, battery, part, data, gnss, wrong } or null
export function decodeFactory(soft) {
  const bytes = soft.length >> 3, frame = new Uint8Array(LONG), trust = new Float32Array(LONG);
  for (let i = 0; i < Math.min(bytes, LONG); i++) {
    let x = 0, least = Infinity;
    for (let b = 0; b < 8; b++) { const s = soft[8 * i + b]; x |= (s > 0) << b; least = Math.min(least, Math.abs(s)); }
    frame[i] = x ^ MASK[i & 63]; trust[i] = least;
  }
  const lengths = ones(frame[FIRST] ^ 0x0F) <= ones(frame[FIRST] ^ 0xF0) ? [SHORT, LONG] : [LONG, SHORT];
  for (const length of lengths) {
    if (length > bytes) continue;
    const fixed = frame.slice(0, length), wrong = correct(fixed, length, trust), status = fixed[57] === 0x79 && fixed[58] === 40 ? blockAt(fixed, 57) : null;
    if (!status || status[23] > 50) continue;
    const serial = String.fromCharCode(...status.subarray(2, 10));
    if (!/^[A-Z]\d{7}$/.test(serial)) continue;
    let gnss = null;
    for (let at = 57 + 44; at + 4 <= length; at += fixed[at + 1] + 4) {
      if (!blockAt(fixed, at)) break;
      if ([0x7C, 0x7D, 0x7B].includes(fixed[at])) gnss = 'old'; else if (fixed[at] === 0x82 || fixed[at] === 0x83) gnss = 'new'; else if (fixed[at] === 0x80) gnss = 'encrypted';
    }
    return { number: status[0] | status[1] << 8, serial, battery: status[10] / 10, part: status[23], data: status.slice(24, 40), gnss, wrong };
  }
  return null;
}

export const PARTS = 51;
// Collects the calibration of one sonde
export class Collection {
  constructor(serial) { this.serial = serial; this.parts = Array(PARTS).fill(null); }
  add({ part, data }) { this.parts[part] = data; }           // the newest one counts: a few bytes may change
  has(part) { return !!this.parts[part]; }
  get count() { return this.parts.filter(Boolean).length; }
  // The 816 bytes as soon as they are complete and their checksum is right, otherwise null
  get subframe() {
    if (this.count < PARTS) return null;
    const bytes = new Uint8Array(16 * PARTS);
    this.parts.forEach((p, i) => bytes.set(p, 16 * i));
    return genuine(bytes) ? bytes : null;
  }
}

/* ── From the samples to bits ───────────────────────────────────────────────────────────────── */
// The sonde lies next to the receiver, so an ordinary FM demodulator is enough. How the samples are taken and where
// something transmits is the same as in Demodulator, which calls search() 20 times per second
const PER_BIT = 5, STEP = WIDE / BAUD / PER_BIT, PIECE = 64;
const HEADER_BITS = Float32Array.from({ length: 64 }, (_, i) => (HEADER[i >> 3] ^ MASK[i >> 3]) >> (i & 7) & 1 ? 1 : -1), MEAN = HEADER_BITS.reduce((a, b) => a + b) / 64;

export class FactoryDemodulator extends Demodulator {
  constructor(tell, frequency) { super(tell, frequency); this.begun = []; }

  // The frequency, in rad per sample, between n + 1 samples from start on
  fm(offset, start, n) {
    const re = new Float32Array(n + 1), im = new Float32Array(n + 1), f = new Float32Array(n);
    this.channel(offset, start - STEP / 2, STEP, n + 1, re, im);
    for (let i = 0; i < n; i++) f[i] = Math.atan2(im[i + 1] * re[i] - re[i + 1] * im[i], re[i + 1] * re[i] + im[i + 1] * im[i]);
    return f;
  }

  search(from, offsets) {
    const starts = Math.ceil(BLOCK / STEP), n = starts + 64 * PER_BIT;
    this.begun = this.begun.filter(b => b.start > this.count - 3 * WIDE);
    for (const offset of offsets) {
      this.tune(offset);
      const f = this.fm(offset, from, n), sums = new Float32Array(n - PER_BIT + 1);
      for (let i = 0; i < sums.length; i++) for (let k = 0; k < PER_BIT; k++) sums[i] += f[i + k];
      let best = { score: .7 };
      for (let s = 0; s < starts; s++) {
        let sum = 0, square = 0, cross = 0;
        for (let k = 0; k < 64; k++) { const x = sums[s + k * PER_BIT]; sum += x; square += x * x; cross += x * HEADER_BITS[k]; }
        const slope = (cross - sum * MEAN) / (64 * (1 - MEAN * MEAN)), score = slope * Math.sqrt(64 * (1 - MEAN * MEAN)) / Math.sqrt(Math.max(1e-9, square - sum * sum / 64));
        if (Math.abs(score) > best.score) best = { score: Math.abs(score), s, sign: Math.sign(score), off: sum / 64 - slope * MEAN };
      }
      if (best.s === undefined) continue;
      const start = from + best.s * STEP, place = offset + best.off * BAUD / (2 * Math.PI);
      if (!this.begun.some(b => Math.abs(b.start - start) < 2 * WIDE / BAUD && Math.abs(b.offset - place) < 3000)) this.begun.push({ start, offset: place, sign: best.sign });
    }
    for (const b of this.begun) if (!b.done && this.count > b.start + (8 * LONG + 16) * WIDE / BAUD) { b.done = true; this.receive(b); }
  }

  receive({ offset, start, sign }) {
    const soft = new Float32Array(8 * LONG), bit = WIDE / BAUD;
    this.tune(offset);
    // Piece by piece, and after each one a look whether the bits come a little earlier or later
    for (let at = 0, shift = 0; at < soft.length; at += PIECE) {
      const n = Math.min(PIECE, soft.length - at), f = this.fm(offset, start + at * bit + shift - STEP, n * PER_BIT + 2), size = [0, 0, 0];
      for (let k = 0; k < n; k++) for (let e = 0; e < 3; e++) {
        let sum = 0;
        for (let i = 0; i < PER_BIT; i++) sum += f[k * PER_BIT + e + i];
        size[e] += Math.abs(sum);
        if (e === 1) soft[at + k] = sign * sum;
      }
      const curve = 2 * size[1] - size[0] - size[2];
      if (curve > 0) shift += .5 * STEP * Math.max(-1, Math.min(1, (size[2] - size[0]) / (2 * curve)));
    }
    const frame = decodeFactory(soft);
    if (!frame) return;
    this.heard = [{ offset, at: this.count }, ...this.heard.filter(h => Math.abs(h.offset - offset) > 1000)].slice(0, 3);
    this.tell('factory', { ...frame, offset });
  }
}

/* ── Where does a sonde transmit? ───────────────────────────────────────────────────────────── */
export const SPAN = 200000;                                  // Hz that one look covers
// The spectrum of everything that the stick hears at one frequency, over n pieces of samples
export class Look {
  constructor(tell, centre, n) { this.tell = tell; this.centre = centre; this.left = n; this.power = new Float32Array(FFT); this.re = new Float32Array(FFT); this.im = new Float32Array(FFT); }
  push(bytes) {
    if (this.left < 1) return;
    for (let from = 0; from + 2 * FFT <= bytes.length; from += 2 * FFT) {
      for (let i = 0; i < FFT; i++) { const to = REVERSED[i]; this.re[to] = (bytes[from + 2 * i] - 127.5) * HANN[i]; this.im[to] = (bytes[from + 2 * i + 1] - 127.5) * HANN[i]; }
      transform(this.re, this.im);
      for (let i = 0; i < FFT; i++) this.power[i + FFT / 2 & FFT - 1] += this.re[i] ** 2 + this.im[i] ** 2;
    }
    if (!--this.left) this.tell('look', { centre: this.centre, power: this.power });
  }
}
// The strongest signals in all looks, the best one first: [{ frequency, ratio }], ratio = times the noise
export function signals(looks, most = 6) {
  const bin = RATE / FFT, w = 10, found = [];                // 5 kHz, as wide as the signal of a sonde
  for (const { centre, power } of looks) {
    const band = new Float32Array(FFT), edge = Math.round(SPAN / 2 / bin) + 4;
    for (let i = FFT / 2 - edge; i <= FFT / 2 + edge; i++) for (let k = -w; k <= w; k++) if (Math.abs(i + k - FFT / 2) > 3) band[i] += power[i + k];       // the middle is an error of the stick itself
    const heard = Array.from(band.subarray(FFT / 2 - edge, FFT / 2 + edge + 1)).sort((a, b) => a - b), noise = Math.max(1e-9, heard[heard.length >> 2]);
    for (;;) {
      let at = 0;
      for (let i = 1; i < FFT; i++) if (band[i] > band[at]) at = i;
      if (band[at] < 3 * noise) break;
      let sum = 0, place = 0;
      for (let i = at - 2 * w; i <= at + 2 * w; i++) if (Math.abs(i - FFT / 2) > 3) { const x = Math.max(0, power[i] - noise / (2 * w + 1)); sum += x; place += x * i; }
      found.push({ frequency: centre + (place / Math.max(sum, 1e-9) - FFT / 2) * bin, ratio: band[at] / noise, strength: band[at] });
      band.fill(0, Math.max(0, at - 4 * w), at + 4 * w + 1);
    }
  }
  found.sort((a, b) => b.strength - a.strength);
  return found.filter((f, i) => !found.slice(0, i).some(g => Math.abs(f.frequency - g.frequency) < 12000)).slice(0, most);
}
