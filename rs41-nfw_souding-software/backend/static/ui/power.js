// The power budget of an RSM4x4: what its parts take, and how long two Energizer L91 cells last. The sonde does not
// measure its current. These are bench figures at 3 V, the heaters in proportion to their power.
import { MODES } from './radio.js';

const make = (tag, props = {}, ...children) => { const el = Object.assign(document.createElement(tag), props); el.append(...children); return el; };
const SPACE = ' ', number = (x, digits = 0) => x.toFixed(digits).replace(/\B(?=(\d{3})+$)/g, SPACE);
const TRANSMITTER = [35, 37, 39, 42, 47, 53, 62, 75];        // mA by power level: 4 and 7 were measured, the others are estimated from these two
// The humidity sensor has two heaters, measured during its check at 3 V. Up to 51 % only the weaker one is on, above that
// the other one is added. Their resistance rises with the temperature. h: %, t: °C of the sensor, not measured below 24 °C
function sensorHeating(h, t) {
  const warmer = Math.max(0, Number.isFinite(t) ? t : 24) - 24;
  return 205 / (1 + .0007 * warmer) * Math.min(1, h / 51) + 292 / (1 + .0054 * warmer) * Math.max(0, (h - 51) / 49);
}

// heater, reference: %; sensor: °C of the humidity sensor; gps: 0 off, 1 full power, 2 adaptive; saving: is the receiver in a power save mode;
// modes: [{ mode: key of MODES, power: level, period: s }]. Returns { parts: [name, mA, colour], total, sounding }
export function budget({ heater = 0, sensor = null, reference = 0, gps = 2, saving = false, module = false, boom = true, modes = [] }) {
  const radio = { sounding: 0, other: 0 };
  for (const { mode, power, period } of modes) radio[mode === 'sounding' ? 'sounding' : 'other'] += (TRANSMITTER[power] ?? 75) * Math.min(1, (MODES[mode]?.seconds ?? 1) / (period || 1));
  const parts = [
    ['Electronics and sensor boom', boom ? 53 : 48, 'blue'], ['Humidity sensor heating', sensorHeating(heater, sensor), 'orange'], ['Reference area heating', 1.8 * reference, 'aqua'],
    ['GNSS receiver', gps === 0 ? 0 : gps === 1 ? 45 : saving ? 25 : 32, 'yellow'], ['NFW Sounding Protocol', radio.sounding, 'magenta'], ['Pressure sensor RPM411', module ? 23 : 0, 'green'], ['Other radio modes', Math.min(75, radio.other), 'violet'],
  ].filter(p => p[1] >= .5);
  return { parts, total: parts.reduce((sum, p) => sum + p[1], 0), sounding: modes.find(m => m.mode === 'sounding') };
}

/* ── Energizer L91 ────────────────────────────────────────────────────────────────────────────
   Read from the curves in the "Cylindrical Primary Lithium" handbook of Energizer (form 12004-A): capacity by
   temperature (fig. 2), voltage during the discharge with 100 mA at 21 °C (fig. 11) and by temperature (fig. 3). */
const COLD = [-40, -30, -20, -10, 0, 20, 40, 60];
const CAPACITY = { 50: [3100, 3370, 3460, 3500, 3540, 3600, 3510, 3400], 250: [1600, 2900, 3300, 3450, 3540, 3600, 3510, 3400] };      // mAh
const SAG = [.145, .125, .095, .075, .055, 0, 0, 0];              // V less than at 21 °C
const USED = [0, .14, .28, .42, .56, .7, .85, .9, .94, .97, 1], VOLTS = [1.515, 1.51, 1.495, 1.47, 1.445, 1.405, 1.35, 1.3, 1.2, 1.05, .8];
const RESISTANCE = .27;                                      // ohms of one cell, from both discharge curves
function between(x, xs, ys) {
  if (!(x > xs[0])) return ys[0];
  for (let i = 1; i < xs.length; i++) if (x <= xs[i]) return ys[i - 1] + (ys[i] - ys[i - 1]) * (x - xs[i - 1]) / (xs[i] - xs[i - 1]);
  return ys.at(-1);
}
const capacity = (t, mA) => { const low = between(t, COLD, CAPACITY[50]), high = between(t, COLD, CAPACITY[250]); return low + (high - low) * Math.max(0, Math.min(1, (mA - 50) / 200)); };
const drop = (t, mA) => between(t, COLD, SAG) + RESISTANCE * (mA - 100) / 1000;
// The converters of the sonde need the same power at any voltage, and lose a little more at a low one: 6 % at 1.7 V, measured
const drawn = (mA, volts) => mA * 3 / volts * (1 + .047 * (3 - volts));
// h with the rest of both cells
export function hours(mA, t = 20, used = 0) {
  let sum = 0;                                               // h for each mAh
  for (let i = 0; i < 20; i++) sum += 1 / drawn(mA, 2 * Math.max(.8, between(used + (1 - used) * (i + .5) / 20, USED, VOLTS) - drop(t, mA))) / 20;
  return (1 - used) * capacity(t, mA) * sum;
}

const inverse = cell => { const i = VOLTS.findIndex(v => v < cell); return i < 0 ? 1 : i === 0 ? 0 : USED[i - 1] + (USED[i] - USED[i - 1]) * (VOLTS[i - 1] - cell) / (VOLTS[i - 1] - VOLTS[i]); };
const MIDDLE = USED.slice(1).map((u, i) => (u + USED[i]) / 2), slope = used => between(used, MIDDLE, MIDDLE.map((_, i) => (VOLTS[i] - VOLTS[i + 1]) / (USED[i + 1] - USED[i])));      // V for all of the charge, without steps

// Follows the cells through a flight: counts what they gave, and looks at how their voltage changes. The contacts, the
// voltmeter of the sonde and the cells themselves make up to 0.25 V per cell of difference from the curves, which is more
// than the voltage falls until 85 % are used. The difference is therefore learnt in the first 90 minutes and hardly
// changes afterwards. Only the steep fall at the end, or a voltage far too low for the curves, corrects the count.
// started: when the sonde was switched on, in the time of add(). What it took before the first data is estimated from the first ten minutes
export class Supply {
  constructor() { this.charge = this.counted = this.before = 0; this.at = this.first = this.mean = this.now = this.cell = this.offset = this.started = null; }
  add(at, mA, volts, t) {                                    // s, mA at 3 V, V, °C near the cells
    const passed = this.at === null ? 0 : at - this.at;
    this.at = at; this.first ??= at;
    if (!(passed >= 0 && passed < 3600)) return;                 // without reception the sonde goes on as before
    const now = drawn(mA, Math.max(1.6, volts || 3)), ease = (before, x, s) => before === null ? x : before + (x - before) * (1 - Math.exp(-passed / s));
    this.mean = ease(this.mean, mA, 600);
    this.now = ease(this.now, now, 60);
    if (Number.isFinite(t)) this.t = ease(this.t ?? null, t, 60);
    this.charge += now * passed / 3600; this.counted += now * passed / 3600 / capacity(this.t ?? 20, now);
    if (this.started !== null && (!this.before || at - this.first < 600)) this.before = Math.max(0, this.first - this.started) / 3600 * drawn(this.mean, Math.max(1.6, volts || 3));
    if (!(volts > 1)) return;
    this.cell = ease(this.cell, volts / 2 + drop(this.t ?? 20, this.now), 300);
    const difference = this.cell - between(this.used(), USED, VOLTS), most = .003 * passed / 3600;
    this.offset = at - this.first < 5400 ? difference : this.offset + Math.max(-most, Math.min(most, difference - this.offset));
    this.offset = Math.max(-.25, Math.min(.05, this.offset));
  }
  used() { return Math.min(1, this.counted + this.before / capacity(this.t ?? 20, this.mean)); }              // by the count alone
  // { charge: mAh, used: 0 to 1, hours, low }, or null. low: { used, hours } if the cells were not new. It is there only when
  // the voltage is so far below the curve that this is possible. The voltage alone cannot tell old cells from bad contacts
  state() {
    if (this.mean === null) return null;
    const counted = this.used();
    let used = counted;
    if (this.cell !== null) {
      const at = inverse(this.cell - this.offset), sure = 1 / (.1 + .25 * counted) ** 2, seen = 1 / (.03 / slope(at)) ** 2;
      used = (counted * sure + at * seen) / (sure + seen);
    }
    const left = u => hours(this.mean, this.t ?? 20, u), worst = this.cell === null ? 0 : inverse(this.cell);
    const low = this.at - this.first > 1200 && this.offset < -.08 && worst > used + .15 ? { used: worst, hours: left(worst) } : null;
    return { charge: this.charge + this.before, used, hours: left(used), low };
  }
}
const lasting = h => h >= 10 ? `about ${number(h)}${SPACE}h` : h >= 1 ? `about ${number(h, 1)}${SPACE}h` : h > .15 ? `about ${number(60 * h)}${SPACE}min` : 'ending soon';

export function drawBudget(el, power, supply, volts) {
  const state = supply.state(), fact = (name, value) => make('div', {}, make('dt', { textContent: name }), make('dd', { textContent: value })), protocol = power.sounding;
  const colour = c => { const i = make('i'); i.style.background = `var(--viz-${c})`; return i; };
  el.replaceChildren(
    make('div', { className: 'sd-power-head' }, make('p', {}, make('b', { textContent: number(power.total) }), `${SPACE}mA`), make('dl', { className: 'so-facts' },
      fact('Operating time left', state ? lasting(state.hours) : '–'), fact('Charge left', state ? `${number(100 * (1 - state.used))}${SPACE}%` : '–'), fact('Used so far', state ? `${number(state.charge)}${SPACE}mAh` : '–'), fact('Battery voltage', volts > .5 ? `${number(volts, 2)}${SPACE}V` : '–'))),
    make('div', { className: 'sd-power-bar', ariaHidden: 'true' }, ...power.parts.map(([name, mA, c]) => { const i = colour(c); i.title = `${name}: ${number(mA)} mA`; i.style.flexGrow = mA; return i; })),
    make('ul', { className: 'sd-power-list' }, ...power.parts.map(([name, mA, c]) => make('li', {}, colour(c), make('span', { textContent: name }), make('b', { textContent: `${number(mA)}${SPACE}mA` })))),
    make('p', { className: 'gc-note', textContent: 'The operating time and the charge assume that the cells were new when the radiosonde was switched on.' }),
    ...(state?.low ? [make('p', { className: 'note bad mt-2', textContent: `The voltage is lower than expected for new cells. If they were already used, only ${number(100 * (1 - state.low.used))}${SPACE}% of the charge may be left${state.low.hours > .15 ? `, enough for ${lasting(state.low.hours)}` : ''}.` })] : []),
    ...(protocol ? [make('p', { className: 'gc-note', textContent: `The NFW Sounding Protocol transmits ${number(100 * MODES.sounding.seconds / protocol.period)}${SPACE}% of the time and takes ${TRANSMITTER[protocol.power] ?? 75}${SPACE}mA during a frame.${protocol.period > 1 ? '' : ' A lower transmit power extends the operating time.'}` })] : []));
}
export const ABOUT = 'The current is an estimate from bench measurements of the RSM4x4 at 3 V and from the present power of the heaters. The radiosonde does not measure it.\nThe operating time and the charge assume two Energizer L91 lithium cells that were new when the radiosonde was switched on. For used cells and for other types, such as alkaline or rechargeable ones, both are wrong. They are calculated from the consumption since then, the temperature and the discharge curves of the manufacturer, and corrected when the measured voltage begins to fall as it does at the end.\nTwo new cells have about 3.6 V without a load. In the radiosonde they fall to between 2.6 and 3.1 V in the first hour, depending on the load, the temperature and the contacts, and then stay near this voltage for hours. The voltage therefore does not show whether the cells are new or a quarter used. It becomes accurate only towards the end. If you start with used cells, the real values are lower. When the voltage is much lower than expected for new cells, the page also shows how little may be left.';
