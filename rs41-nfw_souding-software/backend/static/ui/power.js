// The power budget of an RSM4x4: what its parts take, and how long two Energizer L91 cells last. The sonde does not
// measure its current. These are the bench figures of the Firmware Builder at 3 V, the heaters in proportion to
// their power: 22 mA at 10 % on the humidity sensor, 180 mA at full power on the reference area.
import { MODES } from './radio.js';

const make = (tag, props = {}, ...children) => { const el = Object.assign(document.createElement(tag), props); el.append(...children); return el; };
const SPACE = ' ', number = (x, digits = 0) => x.toFixed(digits).replace(/\B(?=(\d{3})+$)/g, SPACE);
const TRANSMITTER = [18, 19, 20, 23, 28, 35, 50, 75];        // mA by power level, from the datasheet of the Si4032

// heater, reference: %; gps: 0 off, 1 full power, 2 adaptive; saving: is the receiver in a power save mode;
// modes: [{ mode: key of MODES, power: level, period: s }]. Returns { parts: [name, mA, colour], total, sounding }
export function budget({ heater = 0, reference = 0, gps = 2, saving = false, module = false, boom = true, modes = [] }) {
  const radio = { sounding: 0, other: 0 };
  for (const { mode, power, period } of modes) radio[mode === 'sounding' ? 'sounding' : 'other'] += (TRANSMITTER[power] ?? 75) * Math.min(1, (MODES[mode]?.seconds ?? 1) / (period || 1));
  const parts = [
    ['Electronics and sensor boom', boom ? 53 : 48, 'blue'], ['Humidity sensor heating', 2.2 * heater, 'orange'], ['Reference area heating', 1.8 * reference, 'aqua'],
    ['GNSS receiver', gps === 0 ? 0 : gps === 1 ? 45 : saving ? 25 : 32, 'yellow'], ['NFW Sounding Protocol', radio.sounding, 'magenta'], ['Pressure sensor RPM411', module ? 23 : 0, 'green'], ['Other radio modes', Math.min(75, radio.other), 'violet'],
  ].filter(p => p[1] >= .5);
  return { parts, total: parts.reduce((sum, p) => sum + p[1], 0), sounding: modes.find(m => m.mode === 'sounding') };
}

/* ── Energizer L91 ────────────────────────────────────────────────────────────────────────────
   Read from the curves in the "Cylindrical Primary Lithium" handbook of Energizer (form 12004-A): capacity by
   temperature (fig. 2), voltage during the discharge with 100 mA at 21 °C (fig. 11) and by temperature (fig. 3). */
const COLD = [-40, -30, -20, -10, 0, 20, 40, 60];
const CAPACITY = { 50: [3100, 3370, 3460, 3500, 3540, 3600, 3510, 3400], 250: [1600, 2900, 3300, 3450, 3540, 3600, 3510, 3400] };      // mAh
const SAG = [.145, .125, .095, .075, .055, 0, 0, 0];         // V less than at 21 °C
const USED = [0, .14, .28, .42, .56, .7, .85, .9, .94, .97, 1], VOLTS = [1.515, 1.51, 1.495, 1.47, 1.445, 1.405, 1.35, 1.3, 1.2, 1.05, .8];
const RESISTANCE = .27;                                      // ohms of one cell, from both discharge curves
function between(x, xs, ys) {
  if (!(x > xs[0])) return ys[0];
  for (let i = 1; i < xs.length; i++) if (x <= xs[i]) return ys[i - 1] + (ys[i] - ys[i - 1]) * (x - xs[i - 1]) / (xs[i] - xs[i - 1]);
  return ys.at(-1);
}
const capacity = (t, mA) => { const low = between(t, COLD, CAPACITY[50]), high = between(t, COLD, CAPACITY[250]); return low + (high - low) * Math.max(0, Math.min(1, (mA - 50) / 200)); };
const drop = (t, mA) => between(t, COLD, SAG) + RESISTANCE * (mA - 100) / 1000;
// h with the rest of both cells. The converters of the sonde take the same power at any voltage, so the current rises
export function hours(mA, t = 20, used = 0) {
  let sum = 0;
  for (let i = 0; i < 20; i++) sum += 2 * Math.max(.8, between(used + (1 - used) * (i + .5) / 20, USED, VOLTS) - drop(t, mA)) / 3 / 20;
  return (1 - used) * capacity(t, mA) * sum / mA;
}

// Follows the cells through a flight: counts what they gave, and looks at what their voltage says about it. The voltage
// is almost the same until 85 % are used, so it counts for little at first and decides at the end
export class Supply {
  constructor() { this.charge = this.counted = 0; this.at = this.mean = this.volts = null; }
  add(at, mA, volts, t) {                                    // s, mA at 3 V, V, °C near the cells
    const passed = this.at === null ? 0 : at - this.at;
    this.at = at;
    if (!(passed >= 0 && passed < 120)) return;
    const now = mA * 3 / Math.max(1.6, volts || 3), ease = (before, x, s) => before === null ? x : before + (x - before) * (1 - Math.exp(-passed / s));
    this.mean = ease(this.mean, mA, 600);
    if (volts > 1) this.volts = ease(this.volts, volts, 60);
    if (Number.isFinite(t)) this.t = ease(this.t ?? null, t, 60);
    this.charge += now * passed / 3600; this.counted += now * passed / 3600 / capacity(this.t ?? 20, now);
  }
  // { charge: mAh, used: 0 to 1, hours }, or null
  state() {
    if (this.mean === null) return null;
    const t = this.t ?? 20, counted = Math.min(1, this.counted);
    let used = counted;
    if (this.volts) {
      const cell = this.volts / 2 + drop(t, this.mean), i = Math.max(1, VOLTS.findIndex(v => v < cell)), at = cell <= .8 ? 1 : cell >= VOLTS[0] ? 0 : USED[i - 1] + (USED[i] - USED[i - 1]) * (VOLTS[i - 1] - cell) / (VOLTS[i - 1] - VOLTS[i]);
      const slope = cell <= .8 ? 13 : (VOLTS[i - 1] - VOLTS[i]) / (USED[i] - USED[i - 1]), sure = 1 / (.05 + .25 * counted) ** 2, seen = 1 / (.03 / slope) ** 2;
      used = (counted * sure + at * seen) / (sure + seen);
    }
    return { charge: this.charge, used, hours: hours(this.mean, t, used) };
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
    ...(protocol ? [make('p', { className: 'gc-note', textContent: `The NFW Sounding Protocol transmits ${number(100 * MODES.sounding.seconds / protocol.period)}${SPACE}% of the time and takes ${TRANSMITTER[protocol.power] ?? 75}${SPACE}mA during a frame.${protocol.period > 1 ? '' : ' A lower transmit power extends the operating time.'}` })] : []));
}
export const ABOUT = 'The current is an estimate from bench measurements of the RSM4x4 at 3 V and from the present power of the heaters. The radiosonde does not measure it.\nThe operating time assumes two Energizer L91 lithium cells, new at the start, with the present consumption and temperature. It is calculated from the discharge curves of the manufacturer and corrected with the measured voltage. The voltage of these cells hardly changes until about 85 % is used, so the correction is accurate only towards the end.';
