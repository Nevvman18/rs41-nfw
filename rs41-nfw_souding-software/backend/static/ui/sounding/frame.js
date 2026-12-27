// Frames of the NFW Sounding Protocol: from the bits of the receiver to numbers. The format is described in
// sounding.h of the firmware, the data at soundingData() there.

export const SYNC = [0xAA, 0xAA, 0xAA, 0xAA, 0xC0, 0xEC, 0x40, 0xDB, 0xE7, 0x5D];
export const DATA = 111, CODE = 64, CODED = DATA + CODE, BAUD = 4800;
export const BITS = 8 * (SYNC.length + CODED);

/* ── Reed-Solomon code ────────────────────────────────────────────────────────────────────────
   Finds up to 32 wrong bytes. Bytes that the receiver was unsure about can be given up beforehand
   (erasures): they count only half, so up to 64 of them can be restored. */
const POWER = new Uint8Array(510), LOG = new Uint8Array(256);
for (let i = 0, x = 1; i < 255; i++, x = x << 1 ^ (x & 0x80 ? 0x11D : 0)) { POWER[i] = POWER[i + 255] = x; LOG[x] = i; }
const times = (a, b) => a && b ? POWER[LOG[a] + LOG[b]] : 0;
const over = (a, b) => a ? POWER[LOG[a] + 255 - LOG[b]] : 0;

// Corrects the 175 bytes in place. Returns how many were wrong, -1 = too many
export function repair(bytes, unsure = []) {
  const syndromes = new Uint8Array(CODE);
  let clean = true;
  for (let j = 0; j < CODE; j++) {
    let s = 0;
    for (let i = 0; i < CODED; i++) s = times(s, POWER[j]) ^ bytes[i];
    syndromes[j] = s;
    clean &&= !s;
  }
  if (clean) return 0;

  // Berlekamp and Massey, starting with the positions that are known already
  let locator = new Uint8Array(CODE + 1), other, length = unsure.length;
  locator[0] = 1;
  unsure.forEach((at, n) => { for (let i = n + 1; i; i--) locator[i] ^= times(locator[i - 1], POWER[CODED - 1 - at]); });
  other = locator.slice();
  for (let r = unsure.length + 1; r <= CODE; r++) {
    let gap = 0;
    for (let i = 0; i < r; i++) gap ^= times(locator[i], syndromes[r - 1 - i]);
    const shifted = new Uint8Array(CODE + 1);
    shifted.set(other.subarray(0, CODE), 1);
    if (gap) {
      const next = locator.map((x, i) => x ^ times(gap, shifted[i]));
      if (2 * length <= r + unsure.length - 1) { length = r + unsure.length - length; other = locator.map(x => over(x, gap)); }
      else other = shifted;
      locator = next;
    } else other = shifted;
  }
  let degree = CODE;
  while (!locator[degree]) degree--;
  if (degree > CODE) return -1;

  const value = new Uint8Array(CODE);                        // the evaluator of Forney
  for (let i = 0; i < CODE; i++) for (let k = 0; k <= Math.min(i, degree); k++) value[i] ^= times(syndromes[i - k], locator[k]);
  const found = [];
  for (let at = 0; at < CODED; at++) {
    const inverse = (255 - (CODED - 1 - at)) % 255;
    let sum = 0, slope = 0, top = 0;
    for (let i = 0, e = 0; i <= degree; i++, e = (e + inverse) % 255) { const x = times(locator[i], POWER[e]); sum ^= x; if (i & 1) slope ^= x; }
    if (sum) continue;
    if (!slope) return -1;
    for (let i = CODE - 1; i >= 0; i--) top = times(top, POWER[inverse]) ^ value[i];
    found.push([at, over(top, slope)]);                      // slope is x L'(x), so the power of the position is in it already
  }
  if (found.length !== degree) return -1;
  let wrong = 0;
  for (const [at, x] of found) { if (x) wrong++; bytes[at] ^= x; }
  return wrong;
}

export function crc16(bytes) {
  let crc = 0xFFFF;
  for (const b of bytes) { crc ^= b << 8; for (let i = 0; i < 8; i++) crc = (crc & 0x8000 ? crc << 1 ^ 0x1021 : crc << 1) & 0xFFFF; }
  return crc;
}
export const genuine = data => data.length === DATA && crc16(data.subarray(0, DATA - 2)) === (data[DATA - 2] | data[DATA - 1] << 8);

const NOISE = new Uint8Array(CODED);
for (let i = 0, n = 0x1FF; i < CODED; i++) { NOISE[i] = n & 255; for (let b = 0; b < 8; b++) n = n >> 1 | ((n ^ n >> 5) & 1) << 8; }

// The 1400 bits after the sync word, each > 0 for 1 and < 0 for 0, the farther from 0 the more certain.
// Returns { data, wrong } or null. Gives up more and more of the doubtful bytes until the rest fits
export function decode(soft) {
  const hard = new Uint8Array(CODED), trust = new Float32Array(CODED);
  for (let i = 0; i < CODED; i++) {
    let byte = 0, least = Infinity;
    for (let b = 0; b < 8; b++) { const x = soft[8 * i + b]; byte = byte << 1 | (x > 0); least = Math.min(least, Math.abs(x)); }
    hard[i] = byte ^ NOISE[i];
    trust[i] = least;
  }
  const doubtful = [...trust.keys()].sort((a, b) => trust[a] - trust[b]);
  for (let n = 0; n <= 52; n += 4) {
    const bytes = hard.slice(), wrong = repair(bytes, doubtful.slice(0, n));
    if (wrong >= 0 && genuine(bytes.subarray(0, DATA))) return { data: bytes.slice(0, DATA), wrong };
  }
  return null;
}

/* ── What the data mean ─────────────────────────────────────────────────────────────────────── */
export const STATES = ['boom', 'check', 'rpm411', 'battery', 'ozone', 'settings', 'saved', 'jammed', 'flew', 'burst', 'landed', 'station', 'fox', 'silent', 'measured', 'private'];

// null = not known or not there, in every value
export function read(data) {
  if (!genuine(data) || data[0] !== 1) return null;
  const v = new DataView(data.buffer, data.byteOffset, data.length), u8 = i => data[i], i8 = i => v.getInt8(i), u16 = i => v.getUint16(i, true), i16 = i => v.getInt16(i, true),
    u24 = i => u16(i) | data[i + 2] << 16, i32 = i => v.getInt32(i, true), u32 = i => v.getUint32(i, true), known = (x, none, scale) => x === none ? null : x / scale;
  const states = u16(17), day = u16(20), ms = u32(22), lat = i32(28), lon = i32(32), ozone = u16(84);
  const placed = !!(lat || lon), date = day ? Date.UTC(2024 + (day >> 9), (day >> 5 & 15) - 1, day & 31) : null;
  return {
    id: u32(1), number: u16(5), call: String.fromCharCode(...data.subarray(7, 17)).split('\0')[0].replace(/[^ -~]/g, '?'),
    state: Object.fromEntries(STATES.map((name, i) => [name, !!(states >> i & 1)])), stage: u8(83),
    // The position and when it was true: UTC in ms, and how old it was when the frame began
    time: date !== null && ms < 86400000 ? date + ms : null, age: known(u16(26), 65535, 1000),
    fix: u8(19) & 7, usable: !!(u8(19) & 8), deceived: !!(u8(19) & 16),
    lat: placed ? lat / 1e7 : null, lon: placed ? lon / 1e7 : null, altitude: placed ? (u24(36) << 8 >> 8) / 100 : null,
    speed: u16(39) / 100, heading: u16(41) / 100, climb: i16(43) / 100,
    satellites: u8(45), systems: [...data.subarray(46, 50)], dop: u8(50) / 10, accuracy: { place: u8(51) / 10, altitude: u8(52) / 10, speed: u8(53) / 50 }, jamming: u8(54),
    air: known(i16(55), 0x7FFF, 100), humidity: known(u16(57), 0xFFFF, 100), pressure: u24(59) / 1000 || null, measured: !!(states >> 14 & 1),
    boomAge: known(u8(62), 255, 20), sensor: known(i16(63), 0x7FFF, 100), sensorHumidity: known(u16(65), 0xFFFF, 100),
    raw: { air: u24(67) / 1000, sensor: u24(70) / 1000, humidity: u16(73) / 400, pressure: u24(75) / 1000 || null },
    module: known(i8(78), 127, 1), heater: u8(79), battery: u16(80) / 1000, inside: i8(82),
    ozone: ozone === 0xFFFF ? null : { pressure: ozone / 1000, current: u16(86) / 10000, pump: i16(88) / 100, battery: u8(90) / 10, pumpCurrent: u8(91) * 2 },
    part: u8(92), parts: u8(93), piece: data.slice(94, DATA - 2),
  };
}

// Puts together what a phone would read from the sonde: its settings, transmissions and build. Every frame
// brings 15 bytes of it. Returns all of them once they are there, and again whenever they changed
export class About {
  constructor() { this.start = null; this.pieces = []; }
  add({ number, part, parts, piece }) {
    if (part >= parts) return null;
    const start = number - part & 0xFFFF;
    if (this.start !== start) { this.start = start; this.pieces = Array(parts).fill(null); }     // a new set begins
    if (this.pieces.length !== parts) return null;
    this.pieces[part] = piece;
    if (this.pieces.includes(null)) return null;
    const all = new Uint8Array(piece.length * parts);
    this.pieces.forEach((p, i) => all.set(p, piece.length * i));
    return all;
  }
}
