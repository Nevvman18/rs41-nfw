// What was received from one sonde: the frames as they came, what they say, and the sounding made of them.
import { About, DATA, genuine, read } from './frame.js';
import { lengthOf, solve, swinging } from './wind.js';

/* ── Meteorology ────────────────────────────────────────────────────────────────────────────── */
const DEGREES = 180 / Math.PI;
export const saturation = t => 6.112 * Math.exp(17.62 * t / (243.12 + t));                             // hPa over water, WMO
export function dewPoint(t, rh) {
  if (t === null || !(rh > 0)) return null;
  const g = Math.log(rh / 100) + 17.62 * t / (243.12 + t);
  return 243.12 * g / (17.62 - g);
}
export const mixing = (e, p) => 621.98 * e / (p - e);                                                  // g/kg
// What meteorology calls height: metres corrected for the gravity of the place (WMO-No. 8)
export function geopotential(z, lat) {
  const s = Math.sin(lat / DEGREES) ** 2, gravity = 9.780325 * (1 + .00193185 * s) / Math.sqrt(1 - .00669435 * s), radius = 6378137 / (1.006803 - .006706 * s);
  return gravity / 9.80665 * radius * z / (radius + z);
}
export const speedOf = ([u, v]) => Math.hypot(u, v);
export const fromOf = ([u, v]) => { const d = Math.atan2(-u, -v) * DEGREES; return d < 0 ? d + 360 : d; };        // the direction the wind comes from

export class Flight {
  constructor(id) {
    this.id = id;
    this.frames = [];                    // { at, data, snr, wrong, offset }
    this.points = [];                    // one for every frame
    this.about = null; this.pieces = new About();
    this.call = ''; this.changed = 0;
    this.seen = new Map();               // number of a frame: when it began
  }

  // at = when the frame began, by the clock of the receiver. Returns null for a frame that is there already.
  // shifted: the times of the earlier points were corrected
  add({ at, data, snr = null, wrong = null, offset = null }) {
    const d = read(data), last = this.points.at(-1);
    if (!d) return null;
    // The clock of the GPS satellites is better than that of the computer. Without it: the one, corrected by what the other showed
    const known = d.time !== null && d.age !== null && !d.deceived, began = known ? d.time + d.age * 1000 : at + (this.ahead ?? 0), t = began - (d.boomAge ?? 0) * 1000;
    if (Math.abs(began - (this.seen.get(d.number) ?? -Infinity)) < 60000) return null;
    this.seen.set(d.number, began);
    this.frames.push({ at, data, snr, wrong, offset });
    const about = this.pieces.add(d);
    if (about) { this.about = about; this.started ??= began - (about[5] | about[6] << 8) * 60000; }      // when it was switched on, from its minutes of operation
    if (!d.inner && last?.d.inner && (d.number - last.d.inner.frame & 0xFFFF) < 4) d.inner = last.d.inner;                  // sent with every fourth frame only
    // The heater of the reference area works in bursts, so what counts is its mean over a minute
    if (d.inner?.frame === d.number) { this.bursts = [...(this.bursts ?? []).filter(([t]) => Math.abs(began - t) < 60000), [began, d.inner.reference]]; d.inner.heating = this.bursts.reduce((sum, b) => sum + b[1], 0) / this.bursts.length; }
    this.call = d.call;
    if (known) {
      if (this.ahead === undefined) { for (const x of this.points) { x.began += began - at; x.t += began - at; } if (this.started) this.started += began - at; this.shifted = this.points.length > 0; }
      this.ahead = began - at;
    }
    const point = {
      at, began, t, d, snr, wrong, offset,
      dew: dewPoint(d.air, d.humidity),
      // Height at the moment of the measurement, not at that of the GPS solution
      z: d.altitude === null ? null : d.altitude + (d.time !== null && Math.abs(t - d.time) < 20000 ? d.climb * (t - d.time) / 1000 : 0),
      moved: d.altitude === null ? null : [d.speed * Math.sin(d.heading / DEGREES), d.speed * Math.cos(d.heading / DEGREES)],      // of the sonde, m/s to the east and to the north
      fresh: d.time !== null && d.time !== last?.d.time,
    };
    this.points.push(point);
    this.changed++;
    return point;
  }

  get last() { return this.points.at(-1) ?? null; }

  // How many frames the sonde has sent between the first and the last that arrived
  get sent() {
    const p = this.points;
    this.counted ??= 0; this.total ??= 0;
    for (; this.counted < p.length; this.counted++) {
      const a = p[this.counted - 1]?.d.number, b = p[this.counted].d.number;
      this.total += a === undefined ? 1 : b > a ? b - a : a > 64000 && b < 1500 ? b - a + 65536 : b;      // else it was switched off and on, and counts from 1 again
    }
    return this.total;
  }

  // Release, burst and landing as places in the list of points, null = did not happen or was not received.
  // seen: there are frames from before the release. Otherwise it is only the first frame in the air
  phases() {
    if (this.known === this.changed) return this.phase;
    this.known = this.changed;
    const p = this.points, flew = p.findIndex(x => x.d.state.flew), burst = p.findIndex(x => x.d.state.burst), landed = p.findIndex(x => x.d.state.landed);
    let release = null;
    if (flew >= 0) {
      // The sonde takes a while to be sure. Go back to where it was still on the ground
      release = flew;
      const heights = (from, to) => p.slice(0, flew + 1).filter(x => x.z !== null && p[flew].t - x.t <= from && p[flew].t - x.t >= to).map(x => x.z).sort((a, b) => a - b);
      const before = heights(180000, 30000), ground = before.length ? before[before.length >> 1] : heights(Infinity, 0)[0] ?? 0;
      while (release > 0 && !(p[release].z !== null && p[release].z < ground + 5)) release--;
      if (p[release].z === null || p[release].z > ground + 5) release = flew;
    }
    let top = null;
    if (release !== null) for (let i = release; i < p.length; i++) if (p[i].z !== null && (top === null || p[i].z > p[top].z)) top = i;
    return this.phase = { seen: flew > 0, release, top: burst >= 0 || landed >= 0 ? top : null, landed: landed >= 0 ? landed : null, highest: top };
  }

  // The length of the string between balloon and sonde in m: entered by the user, else found from the swinging. That shows
  // clearly only above the dense air, before 12 km the balloon wanders too much by itself. known = false: assumed
  get suspension() {
    if (this.string) return { length: this.string, entered: true, known: true };
    const { release, top, highest } = this.phases(), to = top ?? highest;
    if (release !== null && Math.abs(to - (this.swungAt ?? -999)) >= 100) {
      this.swungAt = to;
      const found = swinging(movement(this.points.slice(release, to + 1).filter(x => x.z > 12000)));
      this.swing = found && found.pieces >= 3 && found.clear > 2 ? found : null;
    }
    return this.swing ? { length: lengthOf(this.swing.period), period: this.swing.period, known: true } : { length: 30, known: false };
  }

  // The ascent, or the descent: levels with { index, t, z, lat, lon, p, air, rh, dew, wind }. The wind at a height is what the
  // balloon met there, and it was there before the sonde: see wind.js
  levels(down = false) {
    const { release, top, landed, highest } = this.phases();
    if (release === null || down && top === null) return [];
    const from = down ? top : release, to = down ? landed ?? this.points.length - 1 : top ?? highest, part = this.points.slice(from, to + 1);
    const { length } = this.suspension, moved = movement(part), met = [];
    if (moved.length > 20) for (const w of solve(moved, length, { falling: down, full: true }).wind) if (!met.length || (down ? w.z < met.at(-1).z : w.z > met.at(-1).z)) met.push(w);
    for (const w of met) w.z += length;
    if (down) met.reverse();
    const wind = z => {
      if (z === null || !met.length) return null;
      if (z <= met[0].z) return z > met[0].z - 2 * length - 50 ? [met[0].u, met[0].v] : null;     // the balloon starts one length above the ground
      let a = 0, b = met.length - 1;
      if (z >= met[b].z) return z < met[b].z + 200 ? [met[b].u, met[b].v] : null;
      while (b - a > 1) { const m = a + b >> 1; if (met[m].z <= z) a = m; else b = m; }
      const x = (z - met[a].z) / (met[b].z - met[a].z);
      return met[b].z - met[a].z > 1000 ? null : [met[a].u + (met[b].u - met[a].u) * x, met[a].v + (met[b].v - met[a].v) * x];
    };
    return part.map((x, i) => ({ index: from + i, t: x.t, z: x.z, lat: x.d.lat, lon: x.d.lon, p: x.d.pressure, air: x.d.air, rh: x.d.humidity, dew: x.dew, wind: wind(x.z), climb: x.d.altitude === null ? null : x.d.climb, ozone: x.d.ozone?.pressure ?? null }));
  }
}
// What GPS says about the movement, once for every position that can be trusted
function movement(points) {
  const out = [];
  for (const x of points) if (x.moved && x.fresh && x.d.usable && !x.d.deceived) { const t = x.d.time / 1000; if (!out.length || t > out.at(-1).t) out.push({ t, z: x.d.altitude, u: x.moved[0], v: x.moved[1] }); }
  return out;
}

/* ── The file ───────────────────────────────────────────────────────────────────────────────────
   Everything that came, frame by frame. It can be opened again, here or with any program that reads JSON:
   data is the 111 bytes of a frame, described at soundingData() in the firmware. */
const pack = bytes => btoa(String.fromCharCode(...bytes));
const unpack = text => Uint8Array.from(atob(text), c => c.charCodeAt(0));
const rounded = (x, digits) => x === null || !Number.isFinite(x) ? null : +x.toFixed(digits);

export const toRow = f => [Math.round(f.at), rounded(f.snr, 1), f.wrong, rounded(f.offset, 0), pack(f.data)];
export function toFile(flights) {
  const frames = flights.flatMap(f => f.frames).sort((a, b) => a.at - b.at);
  return JSON.stringify({ format: 'nfw-sounding', version: 1, columns: ['received (ms since 1970, UTC)', 'signal to noise (dB)', 'corrected bytes', 'frequency error (Hz)', 'data'] }).slice(0, -1)
    + ',"frames":[\n' + frames.map(f => JSON.stringify(toRow(f))).join(',\n') + '\n]}\n';
}

// Frames of a file, throws with a text for the user
export function fromFile(text) {
  let file;
  try { file = JSON.parse(text); } catch { throw new Error('This is not a sounding: the file cannot be read.'); }
  if (file?.format !== 'nfw-sounding' || !Array.isArray(file.frames)) throw new Error('This is not a sounding of the NFW protocol.');
  if (file.version !== 1) throw new Error('This file was saved by a newer version of the page.');
  const frames = fromRows(file.frames);
  if (!frames.length) throw new Error('There is not a single good frame in this file.');
  return frames;
}
export function fromRows(rows) {
  const frames = [];
  for (const row of rows) {
    if (!Array.isArray(row) || typeof row[4] !== 'string' || !Number.isFinite(row[0])) continue;
    let data;
    try { data = unpack(row[4]); } catch { continue; }
    const number = x => Number.isFinite(x) ? x : null;
    if (data.length === DATA && genuine(data)) frames.push({ at: row[0], snr: number(row[1]), wrong: number(row[2]), offset: number(row[3]), data });
  }
  return frames;
}
