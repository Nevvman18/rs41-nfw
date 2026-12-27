// The wind from the movement of the sonde. The sonde is not carried by the wind itself: it hangs on a string under a
// balloon, swings like a pendulum, and the balloon needs a moment to follow a change of the wind. This describes the
// three of them as one linear system for each horizontal component
//
//   wind      w' = noise                                  what is looked for, at the height of the balloon
//   balloon   b' = (w - b) / tau + noise                  tau: how fast the drag takes the balloon along
//   sonde     p' = a,  a' = g / L (b - p) - k (a - b')    p: the velocity that GPS measures, L: length of the string,
//                                                         k: drag of the sonde, which calms the swinging in dense air
//
// and looks for the wind that explains the measured velocities best, with a Kalman filter forwards and the smoother of
// Bryson and Frazier backwards. Gaps between the frames need nothing special. The length of the string shows in the
// period of the swinging: of all lengths, the one with the highest likelihood is taken.

const G = 9.80665;
// From the spectra of 36 flights with the RS41: how strongly the wind changes on the way up or down and how much the
// balloon moves by itself (m2/s3), the variance of what does not fit into this picture (m2/s2), and the drag of the
// sonde (1/s). rate = metres of height per second
const STILL = 1.3;                    // tau of a balloon in s: mass with the air it drags along, times rate, over its free lift
export const nature = (z, rate, falling) => ({
  wind: .03 * Math.max(1, rate), balloon: falling || z > 16000 ? .5 : z < 10000 ? 3 : 3 - (z - 10000) / 2400, speed: .05, drag: .03 + .35 * Math.exp(-z / 8000),
  tau: falling ? Math.min(8, Math.max(.4, rate / G)) : STILL,                                       // under a parachute drag and weight are equal
});

// exp(A dt) and the noise that comes in during dt, 4 x 4 in rows (Van Loan 1978, by a series with halving of the step)
function step(dt, tau, stiff, drag, qw, qb) {
  const n = Math.max(0, Math.ceil(Math.log2(dt / .25))), h = dt / 2 ** n;
  const A = [0, 0, 0, 0, 1 / tau, -1 / tau, 0, 0, 0, 0, 0, 1, drag / tau, stiff - drag / tau, -stiff, -drag];
  let F = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1], term = F, D = F, dterm = F;
  for (let i = 1; i <= 7; i++) { term = times(term, A).map(x => x * h / i); F = F.map((x, k) => x + term[k]); }
  // Noise: the integral of exp(A s) N exp(A s)' by the rule of Simpson, exact enough for steps this short
  const N = [qw, 0, 0, 0, 0, qb, 0, qb * drag, 0, 0, 0, 0, 0, qb * drag, 0, qb * drag * drag];
  let H = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]; term = H;
  for (let i = 1; i <= 7; i++) { term = times(term, A).map(x => x * h / 2 / i); H = H.map((x, k) => x + term[k]); }
  const mid = around(H, N), end = around(F, N);
  let Q = N.map((x, k) => (x + 4 * mid[k] + end[k]) * h / 6);
  for (let i = 0; i < n; i++) { const more = around(F, Q); Q = Q.map((x, k) => x + more[k]); F = times(F, F); }
  return { F, Q };
}
function times(a, b) { const out = new Array(16); for (let i = 0; i < 16; i += 4) for (let k = 0; k < 4; k++) out[i + k] = a[i] * b[k] + a[i + 1] * b[4 + k] + a[i + 2] * b[8 + k] + a[i + 3] * b[12 + k]; return out; }
const turned = a => [a[0], a[4], a[8], a[12], a[1], a[5], a[9], a[13], a[2], a[6], a[10], a[14], a[3], a[7], a[11], a[15]];
const around = (f, p) => times(times(f, p), turned(f));      // f p f'

// list: { t in s, z in m, u, v }, rising t. Returns the likelihood, and with full = true the wind at every t
export function solve(list, length, { falling = false, full = false, assume = nature } = {}) {
  const n = list.length, stiff = G / length, cache = new Map(), kept = full ? new Array(n) : null;
  let x = [list[0].u, list[0].u, list[0].u, 0], y = [list[0].v, list[0].v, list[0].v, 0], P = [25, 0, 0, 0, 0, 9, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1], score = 0;
  for (let i = 0, from = 0, to = 0; i < n; i++) {
    const m = list[i], bin = Math.round(m.z / 500);
    while (list[from].t < m.t - 15) from++;
    while (to < n - 1 && list[to].t < m.t + 15) to++;
    const pace = Math.round(4 * Math.log2(Math.max(1, Math.abs(list[to].z - list[from].z) / Math.max(5, list[to].t - list[from].t)))), now = assume(bin * 500, 2 ** (pace / 4), falling), r = now.speed;
    let F = null;
    if (i) {
      const dt = Math.round((m.t - list[i - 1].t) * 50) / 50 || .02, key = `${dt} ${bin} ${pace}`;
      let s = cache.get(key);
      if (!s) cache.set(key, s = step(dt, now.tau, stiff, now.drag, now.wind, now.balloon));
      F = s.F;
      const f = F, X = x, Y = y;
      x = [0, 4, 8, 12].map(k => f[k] * X[0] + f[k + 1] * X[1] + f[k + 2] * X[2] + f[k + 3] * X[3]);
      y = [0, 4, 8, 12].map(k => f[k] * Y[0] + f[k + 1] * Y[1] + f[k + 2] * Y[2] + f[k + 3] * Y[3]);
      P = around(f, P); for (let k = 0; k < 16; k++) P[k] += s.Q[k];
    }
    const S = P[10] + r, K = [P[2] / S, P[6] / S, P[10] / S, P[14] / S], eu = m.u - x[2], ev = m.v - y[2];
    if (i > 5) score -= Math.log(S) + (eu * eu + ev * ev) / 2 / S;
    x = x.map((a, k) => a + K[k] * eu); y = y.map((a, k) => a + K[k] * ev);
    const row = P.slice(8, 12);
    P = P.map((a, k) => a - K[k >> 2] * row[k & 3]);
    if (full) kept[i] = { F, K, S, eu, ev, x, y, P };
  }
  if (!full) return { score };

  const wind = new Array(n);
  let lu = [0, 0, 0, 0], lv = [0, 0, 0, 0], M = new Array(16).fill(0);
  for (let i = n - 1; i >= 0; i--) {
    const { F, K, S, eu, ev, x, y, P } = kept[i];
    const change = l => P[0] * l[0] + P[1] * l[1] + P[2] * l[2] + P[3] * l[3], p = P.slice(0, 4);
    let spread = P[0]; for (let a = 0; a < 4; a++) for (let b = 0; b < 4; b++) spread -= p[a] * M[4 * a + b] * p[b];
    wind[i] = { t: list[i].t, z: list[i].z, u: x[0] - change(lu), v: y[0] - change(lv), sd: Math.sqrt(Math.max(0, spread)) };
    if (!i) break;
    const back = (l, e) => { const o = l.slice(); o[2] = l[2] - (K[0] * l[0] + K[1] * l[1] + K[2] * l[2] + K[3] * l[3]) - e / S; return [0, 1, 2, 3].map(k => F[k] * o[0] + F[4 + k] * o[1] + F[8 + k] * o[2] + F[12 + k] * o[3]); };
    lu = back(lu, eu); lv = back(lv, ev);
    const C = [1, 0, -K[0], 0, 0, 1, -K[1], 0, 0, 0, 1 - K[2], 0, 0, 0, -K[3], 1], T = turned(C);
    M = times(times(T, M), C); M[10] += 1 / S;
    M = times(times(turned(F), M), F);
  }
  return { score, wind };
}

// The period of the swinging: the highest top in the spectrum between 3.5 and 25 s, of the changes from one second to
// the next. The changes and not the velocities, because then the slow part of the wind does not cover it, and neither do
// the gaps in which other modes transmit. Every four minutes count the same. clear = how far the top rises above the rest
const LONG = 240, FREQUENCIES = Array.from({ length: 100 }, (_, i) => 1 / 25 * (25 / 3.5) ** (i / 99));
export function swinging(list) {
  const jumps = [], sum = new Float64Array(FREQUENCIES.length);
  for (let i = 1; i < list.length; i++) { const a = list[i - 1], b = list[i], dt = b.t - a.t; if (dt > .5 && dt < 1.6) jumps.push([(a.t + b.t) / 2, (b.u - a.u) / dt, (b.v - a.v) / dt]); }
  let pieces = 0;
  for (let i = 0, from = jumps[0]?.[0] ?? 0; i < jumps.length; from += LONG / 2) {
    while (i < jumps.length && jumps[i][0] < from) i++;
    let end = i; while (end < jumps.length && jumps[end][0] < from + LONG) end++;
    const n = end - i;
    if (n < LONG / 4 || jumps[end - 1][0] - jumps[i][0] < LONG * .8) continue;
    const power = new Float64Array(FREQUENCIES.length), part = jumps.slice(i, end).map(([t, u, v]) => { const w = .5 - .5 * Math.cos(2 * Math.PI * (t - from) / LONG); return [t, w * u, w * v]; });
    FREQUENCIES.forEach((f, q) => {
      let a = 0, b = 0, c = 0, d = 0;
      for (const [t, u, v] of part) { const co = Math.cos(2 * Math.PI * f * t), si = Math.sin(2 * Math.PI * f * t); a += u * co; b += u * si; c += v * co; d += v * si; }
      power[q] = a * a + b * b + c * c + d * d;
    });
    const all = power.reduce((a, b) => a + b, 0);
    if (!all) continue;
    power.forEach((x, q) => { sum[q] += x / all; });
    pieces++;
  }
  if (!pieces) return null;
  const smooth = Array.from(sum, (_, q) => { let s = 0, n = 0; for (let k = -3; k <= 3; k++) if (sum[q + k] !== undefined) { const w = 4 - Math.abs(k); s += w * sum[q + k]; n += w; } return s / n; });
  const top = smooth.indexOf(Math.max(...smooth)), middle = smooth.slice().sort((a, b) => a - b)[smooth.length >> 1];
  let a = 0, b = 0;
  for (let q = Math.max(0, top - 6); q <= Math.min(smooth.length - 1, top + 6); q++) { const w = Math.max(0, smooth[q] - smooth[top] / 2); a += w * FREQUENCIES[q]; b += w; }
  return { period: b / a, clear: smooth[top] / middle, pieces };
}
export const lengthOf = period => G * (period / 2 / Math.PI) ** 2;
