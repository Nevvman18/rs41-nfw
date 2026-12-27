// What a meteorologist reads from a sounding: parameters and indices of the levels made in flight.js.
// The definitions are those of MetPy, and the results were compared with it
import { mixing, saturation, speedOf } from './flight.js';

const KELVIN = 273.15, RD = 287.05, CP = 1005.7, G = 9.80665, KAPPA = RD / CP, LV = 2.501e6, EPS = .62198;
const ratio = (t, p) => mixing(saturation(t), p) / 1000;                                 // of saturated air, kg/kg
const virtual = (t, w) => (t + KELVIN) * (1 + w / EPS) / (1 + w);

// Levels with a falling pressure and everything that is needed, at least 0.1 % apart
export function clean(levels) {
  const out = [];
  for (const l of levels) if (l.p > 0 && l.air !== null && l.z !== null && (!out.length || l.p < out.at(-1).p * .999)) out.push(l);
  return out;
}

// Temperature of rising saturated air (pseudoadiabatic), from one pressure to another in small steps
export function moist(t, from, to) {
  const slope = (t, p) => { const k = t + KELVIN, w = ratio(t, p); return (RD * k + LV * w) / (CP + LV * LV * w * EPS / (RD * k * k)); };      // dT / d ln p
  const n = Math.max(1, Math.ceil(Math.abs(Math.log(to / from)) / .02)), h = Math.log(to / from) / n;
  for (let i = 0, x = Math.log(from); i < n; i++, x += h) {
    const a = slope(t, Math.exp(x)), b = slope(t + h / 2 * a, Math.exp(x + h / 2)), c = slope(t + h / 2 * b, Math.exp(x + h / 2)), d = slope(t + h * c, Math.exp(x + h));
    t += h / 6 * (a + 2 * b + 2 * c + d);
  }
  return t;
}
export const dry = (t, from, to) => (t + KELVIN) * (to / from) ** KAPPA - KELVIN;

// Where air lifted from this level begins to form a cloud (Bolton 1980)
export function condensation({ air, dew, p }) {
  const t = air + KELVIN, d = dew + KELVIN, at = 1 / (1 / (d - 56) + Math.log(t / d) / 800) + 56;
  return { t: at - KELVIN, p: p * (at / t) ** (1 / KAPPA) };
}

// A parcel of air lifted from its level { air, dew, p } through the levels above: its temperature on the way, and the
// energy it gains (CAPE) or needs (CIN), J/kg
export function parcel(levels, from = levels[0]) {
  if (!from || from.dew === null) return null;
  const lcl = condensation(from), w = mixing(saturation(from.dew), from.p) / 1000, path = [];
  let last = lcl.t, at = lcl.p;
  for (const l of levels) {
    if (l.p > from.p) continue;
    if (l.p < 100) break;
    let t, inside;
    if (l.p >= lcl.p) { t = dry(from.air, from.p, l.p); inside = virtual(t, w); }
    else { t = last = moist(last, at, l.p); at = l.p; inside = virtual(t, ratio(t, l.p)); }
    const around = virtual(l.air, l.dew === null ? 0 : mixing(saturation(l.dew), l.p) / 1000);
    path.push({ p: l.p, z: l.z, t, gain: inside - around });
  }
  lcl.z = heightAt(levels, lcl.p);
  // The layers in which the parcel is warmer or colder than the air around it
  const areas = [];
  for (let i = 1; i < path.length; i++) {
    const a = path[i - 1], b = path[i], sign = Math.sign(a.gain + b.gain), energy = RD * (a.gain + b.gain) / 2 * Math.log(a.p / b.p);
    if (areas.at(-1)?.sign === sign) { areas.at(-1).energy += energy; areas.at(-1).to = b; } else areas.push({ sign, energy, from: a, to: b });
  }
  // The free ascent begins under the area with the most energy above the cloud base
  const free = areas.filter(a => a.sign > 0 && a.to.p < lcl.p && a.energy > 1).sort((a, b) => b.energy - a.energy)[0];
  const start = { p: from.p, z: from.z, air: from.air, dew: from.dew }, lifted = at500(path, levels);
  if (!free) return { start, lcl, path, cape: 0, cin: null, lfc: null, el: null, lifted };
  const upTo = areas.slice(0, areas.indexOf(free));
  return {
    start, lifted, lcl, path, cape: areas.filter(a => a.sign > 0 && a.to.p < lcl.p).reduce((s, a) => s + a.energy, 0), cin: upTo.filter(a => a.sign < 0).reduce((s, a) => s + a.energy, 0),
    lfc: free.from.p < lcl.p ? free.from : lcl, el: free.to,
  };
}

// Nothing is said about a layer of more than 1 km without data, and nothing that needs it
const HOLE = 1000;
const closed = (levels, upTo) => { for (let i = 1; i < levels.length && levels[i - 1].z < upTo; i++) if (levels[i].z - levels[i - 1].z > HOLE) return false; return true; };

const between = (a, b, x) => a + (b - a) * x;
const line = (a, b, x) => a === null || b === null || a === undefined || b === undefined ? null : between(a, b, x);
// Everything at a pressure, between the levels above and below it, straight in the logarithm of the pressure
export function atPressure(levels, p) {
  if (!levels.length || p > levels[0].p || p < levels.at(-1).p) return null;
  let a = 0, b = levels.length - 1;
  while (b - a > 1) { const m = a + b >> 1; if (levels[m].p >= p) a = m; else b = m; }
  const l = levels[a], h = levels[b], x = Math.log(l.p / p) / Math.log(l.p / h.p);
  if (h.z - l.z > HOLE) return null;
  return { p, z: between(l.z, h.z, x), air: between(l.air, h.air, x), dew: line(l.dew, h.dew, x), rh: line(l.rh, h.rh, x), wind: l.wind && h.wind ? [between(l.wind[0], h.wind[0], x), between(l.wind[1], h.wind[1], x)] : null };
}
const heightAt = (levels, p) => atPressure(levels, p)?.z ?? null;
// ... and at a height
export function atHeight(levels, z) {
  if (!levels.length || z < levels[0].z || z > levels.at(-1).z) return null;
  const i = levels.findIndex(l => l.z >= z), h = levels[i], l = levels[Math.max(0, i - 1)], x = i ? (z - l.z) / (h.z - l.z || 1) : 0;
  if (h.z - l.z > HOLE) return null;
  return { z, p: l.p * (h.p / l.p) ** x, air: between(l.air, h.air, x), wind: l.wind && h.wind ? [between(l.wind[0], h.wind[0], x), between(l.wind[1], h.wind[1], x)] : null };
}
// How much warmer the air at 500 hPa is than the parcel there (lifted index)
function at500(path, levels) {
  const air = atPressure(levels, 500)?.air, i = path.findIndex(x => x.p <= 500);
  if (air === undefined || i < 1) return null;
  const a = path[i - 1], b = path[i];
  return air - between(a.t, b.t, Math.log(a.p / 500) / Math.log(a.p / b.p));
}
// The lowest height at which something falls below a value
function crossing(levels, value, of = l => l.air) {
  for (let i = 1; i < levels.length; i++) {
    const a = levels[i - 1], b = levels[i], x = of(a), y = of(b);
    if (x === null || y === null || x === y) continue;
    if ((x - value) * (y - value) <= 0) return b.z - a.z > HOLE ? null : between(a.z, b.z, (value - x) / (y - x));
  }
  return null;
}
export const potential = (t, p) => (t + KELVIN) * (1000 / p) ** KAPPA;                                 // K
export function equivalent({ air, dew, p }) {                                                           // K, Bolton 1980
  const at = condensation({ air, dew, p }).t + KELVIN, w = mixing(saturation(dew), p) / 1000, e = saturation(dew);
  return (air + KELVIN) * (1000 / (p - e)) ** KAPPA * ((air + KELVIN) / at) ** (.28 * w) * Math.exp((3036 / at - 1.78) * w * (1 + .448 * w));
}
// Wet bulb: lifted to the condensation level and brought back along the moist adiabat (Normand)
const wetBulb = l => { if (l.dew === null) return null; const c = condensation(l); return moist(c.t, c.p, l.p); };

// The mean of the lowest 100 hPa as a parcel at the ground, and the level with the highest equivalent potential temperature of the lowest 300
function mixed(levels, depth = 100) {
  const g = levels[0]; let th = 0, w = 0, sum = 0;
  if (levels.at(-1).p > g.p - depth) return null;
  const layer = [...levels.filter(l => l.p > g.p - depth), atPressure(levels, g.p - depth)].filter(l => l.dew !== null);
  if (layer.length < 2 || g.dew === null) return null;
  for (let i = 1; i < layer.length; i++) { const a = layer[i - 1], b = layer[i], d = a.p - b.p, q = l => mixing(saturation(l.dew), l.p); th += (potential(a.air, a.p) + potential(b.air, b.p)) / 2 * d; w += (q(a) + q(b)) / 2 * d; sum += d; }
  th /= sum; w /= sum;
  const e = w * g.p / (621.98 + w), v = Math.log(e / 6.112);
  return { p: g.p, z: g.z, air: th * (g.p / 1000) ** KAPPA - KELVIN, dew: 243.12 * v / (17.62 - v) };
}
function unstable(levels, depth = 300) {
  let best = null, most = -Infinity;
  for (const l of levels) { if (l.p < levels[0].p - depth) break; if (l.dew === null) continue; const e = equivalent(l); if (e > most) { most = e; best = l; } }
  return best;
}

/* ── Wind in layers above the ground ───────────────────────────────────────────────────────── */
const minus = (a, b) => [a[0] - b[0], a[1] - b[1]];
// Mean of the wind in a layer, weighted with the pressure as Bunkers does it
function meanWind(levels, from, to) {
  const g = levels[0].z, a = atHeight(levels, g + from), b = atHeight(levels, g + to);
  if (!a?.wind || !b?.wind || !closed(levels, g + to)) return null;
  const part = [a, ...levels.filter(l => l.wind && l.z > g + from && l.z < g + to), b];
  let u = 0, v = 0, sum = 0;
  for (let i = 1; i < part.length; i++) { const x = part[i - 1], y = part[i], d = x.p - y.p; u += (x.wind[0] + y.wind[0]) / 2 * d; v += (x.wind[1] + y.wind[1]) / 2 * d; sum += d; }
  return [u / sum, v / sum];
}
function shear(levels, depth) { const g = levels[0], a = g.wind, b = atHeight(levels, g.z + depth)?.wind; return a && b ? minus(b, a) : null; }
// Movement of a storm that turns to the right (Bunkers 2000), and the helicity of the wind relative to it, m2/s2
function storm(levels) {
  const mean = meanWind(levels, 0, 6000), low = meanWind(levels, 0, 500), high = meanWind(levels, 5500, 6000);
  if (!mean || !low || !high) return null;
  const s = minus(high, low), n = speedOf(s);
  if (!n) return null;
  const right = [mean[0] + 7.5 * s[1] / n, mean[1] - 7.5 * s[0] / n], left = [mean[0] - 7.5 * s[1] / n, mean[1] + 7.5 * s[0] / n];
  return { mean, right, left };
}
function helicity(levels, depth, c) {
  const g = levels[0].z, top = atHeight(levels, g + depth);
  if (!c || !top?.wind || !closed(levels, g + depth)) return null;
  const part = [...levels.filter(l => l.wind && l.z < g + depth), top];
  let sum = 0;
  for (let i = 1; i < part.length; i++) { const a = minus(part[i - 1].wind, c), b = minus(part[i].wind, c); sum += b[0] * a[1] - a[0] * b[1]; }
  return sum;
}

/* ── Inversions: layers in which it gets warmer with the height, by 1 K or more, below the tropopause ─────────────── */
function inversions(levels, roof) {
  const hole = levels.findIndex((l, i) => i && l.z - levels[i - 1].z > HOLE);
  if (hole > 0) return [...inversions(levels.slice(0, hole), roof), ...inversions(levels.slice(hole), roof)];
  if (levels.length < 2) return [];
  const step = 25, grid = [], from = levels[0].z;
  for (let z = from, i = 0; z <= Math.min(roof, levels.at(-1).z); z += step) { while (i < levels.length - 2 && levels[i + 1].z < z) i++; const a = levels[i], b = levels[i + 1]; grid.push(between(a.air, b.air, Math.min(1, Math.max(0, (z - a.z) / (b.z - a.z || 1))))); }
  const out = [];
  for (let i = 0; i < grid.length - 1;) {
    if (grid[i + 1] <= grid[i]) { i++; continue; }
    let top = i + 1;                                         // a small step back does not end the layer
    for (let k = i + 1; k < grid.length && grid[k] > grid[top] - .4 && k - top <= 6; k++) if (grid[k] > grid[top]) top = k;
    if (grid[top] - grid[i] >= 1) out.push({ base: from + i * step, top: from + top * step, base_t: grid[i], top_t: grid[top] });
    i = top;
  }
  return out;
}

// Tropopause as the WMO defines it: from there on, and in the 2 km above on average, it gets colder by no more than 2 K per km
function tropopause(levels) {
  const step = 100, grid = [];
  for (let i = 0, z = Math.ceil(levels[0].z / step) * step; i < levels.length - 1; z += step) {
    while (i < levels.length - 1 && levels[i + 1].z < z) i++;
    if (i >= levels.length - 1) break;
    const a = levels[i], b = levels[i + 1], x = (z - a.z) / (b.z - a.z || 1);
    grid.push({ z, t: between(a.air, b.air, x), p: between(a.p, b.p, x), hole: b.z - a.z > HOLE });
  }
  const mean = i => { let s = 0, n = 0; for (let k = Math.max(0, i - 2); k <= Math.min(grid.length - 1, i + 2); k++, n++) s += grid[k].t; return s / n; };
  const t = grid.map((_, i) => mean(i));
  for (let i = 0; i + 20 < grid.length; i++) {
    if (grid[i].p > 500 || (t[i] - t[i + 3]) / .3 > 2) continue;
    let steady = true;
    for (let k = 1; k <= 20 && steady; k++) steady = (t[i] - t[i + k]) / (k * step / 1000) <= 2;
    if (steady) return grid.slice(i, i + 21).some(g => g.hole) ? null : { ...grid[i], t: t[i] };
  }
  return null;
}

const STANDARD = [1000, 925, 850, 700, 500, 400, 300, 250, 200, 150, 100, 70, 50, 30, 20, 10, 7, 5];
// Everything that the page says about the ascent. null = cannot be said. seen: the levels begin at the ground
export function indices(levels, seen = true) {
  const l = clean(levels);
  if (l.length < 5) return null;
  let water = 0;
  const q = x => { const w = mixing(saturation(x.dew), x.p) / 1000; return w / (1 + w); };
  for (let i = 1; i < l.length; i++) if (l[i].dew !== null && l[i - 1].dew !== null) water += (q(l[i]) + q(l[i - 1])) / 2 * (l[i - 1].p - l[i].p) * 100 / G;
  const windy = l.filter(x => x.wind), fastest = windy.length ? windy.reduce((a, b) => speedOf(b.wind) > speedOf(a.wind) ? b : a) : null, tropo = l.at(-1).p < 300 ? tropopause(l) : null;
  const [p85, p70, p50] = [850, 700, 500].map(p => atPressure(l, p)), all = p85 && p70 && p50, damp = all && p85.dew !== null && p70.dew !== null, ground = l[0].z;
  const lapse = (a, b) => a && b ? (a.air - b.air) / (b.z - a.z) * 1000 : null;
  const totals = damp ? p85.air + p85.dew - 2 * p50.air : null;
  let sweat = null;
  if (damp && p85.wind && p50.wind) {
    const f8 = speedOf(p85.wind) * 1.943844, f5 = speedOf(p50.wind) * 1.943844, from = w => (Math.atan2(-w[0], -w[1]) * 180 / Math.PI + 360) % 360, d8 = from(p85.wind), d5 = from(p50.wind);
    const turned = d8 >= 130 && d8 <= 250 && d5 >= 210 && d5 <= 310 && d5 > d8 && f8 >= 15 && f5 >= 15 ? 125 * (Math.sin((d5 - d8) * Math.PI / 180) + .2) : 0;
    sweat = 12 * Math.max(0, p85.dew) + 20 * Math.max(0, totals - 49) + 2 * f8 + f5 + turned;
  }
  const most = unstable(l), mean = mixed(l), moves = seen ? storm(l) : null, above = z => atHeight(l, ground + z);
  // The energies need the whole way up to 100 hPa
  const roof = l.find(x => x.p < 100)?.z ?? Infinity, lift = from => { const q = seen ? parcel(l, from) : null; return !q || closed(l, roof) ? q : { ...q, cape: null, cin: null, lfc: null, el: null }; };
  // The height of 1000 hPa is under the ground when the pressure there is lower
  const bottom = heightAt(l, 1000) ?? ground - RD * virtual(l[0].air, 0) / G * Math.log(1000 / l[0].p);
  return {
    ground: l[0], top: l.at(-1), fastest, tropopause: tropo, water: water && seen && closed(l, l.find(x => x.p < 300)?.z ?? Infinity) ? water : null,
    freezing: l[0].air > 0 ? crossing(l, 0) : null, wetZero: l[0].dew !== null && wetBulb(l[0]) > 0 ? crossing(l.filter(x => x.p > 300), 0, wetBulb) : null,
    minus10: l[0].air > -10 ? crossing(l, -10) : null, minus20: l[0].air > -20 ? crossing(l, -20) : null,
    parcel: lift(l[0]), mixed: mean && lift(mean), unstable: most && lift(most),
    showalter: all && p85.dew !== null ? p50.air - moist(condensation(p85).t, condensation(p85).p, 500) : null,
    k: damp ? p85.air - p50.air + p85.dew - (p70.air - p70.dew) : null, totals, vertical: all ? p85.air - p50.air : null, cross: damp ? p85.dew - p50.air : null, sweat,
    lapse: { low: seen ? lapse(l[0], above(3000)) : null, middle: lapse(p70, p50), deep: lapse(p85, p50) },
    thickness: p50 && l[0].p > 925 && closed(l, p50.z) ? p50.z - bottom : null,
    shear: Object.fromEntries([500, 1000, 3000, 6000].map(z => [z, seen ? shear(l, z) : null])), storm: moves, helicity: { 1000: helicity(l, 1000, moves?.right), 3000: helicity(l, 3000, moves?.right) },
    inversions: inversions(l, tropo?.z ?? 12000), standard: STANDARD.map(p => atPressure(l, p)).filter(Boolean),
  };
}
