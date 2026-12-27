// Sounding: receives sondes that use the NFW Sounding Protocol with an RTL-SDR stick on the USB port and makes a
// meteorological sounding of what they send. Frames come from four sources and end up in the same place, receive():
// the stick, a saved file, a copy on the server and the simulated flight. index.html holds the page.

import { showLast, TrendChart } from './charts.js';
import { help } from './help.js';
import { TrackMap } from './map.js';
import { Player } from './player.js';
import { ABOUT, budget, drawBudget, Supply } from './power.js';
import { build, decode, faultsOf, isHot, settings, thermometer, transmissions } from './sonde.js';
import { Following, kept, Recording, shaped, spaced } from './sounding/session.js';
import { Column, Hodograph, SkewT, Waterfall } from './sounding/diagrams.js';
import { toBufr, toCsv, toKml, toSharppy } from './sounding/export.js';
import { Flight, fromFile, fromOf, geopotential, mixing, saturation, speedOf, toFile } from './sounding/flight.js';
import { crc16, DATA } from './sounding/frame.js';
import { indices, potential } from './sounding/profile.js';
import { station, Upload } from './sounding/sondehub.js';

const $ = id => document.getElementById('sd-' + id);
const root = document.getElementById('app-sounding');
const make = (tag, props = {}, ...children) => { const el = Object.assign(document.createElement(tag), props); el.append(...children); return el; };
const icon = name => { const s = document.createElementNS('http://www.w3.org/2000/svg', 'svg'), u = document.createElementNS(s.namespaceURI, 'use'); s.setAttribute('class', 'ico'); s.setAttribute('aria-hidden', 'true'); u.setAttribute('href', '#i-' + name); s.append(u); return s; };
const write = (el, text) => { if (el.textContent !== text) el.textContent = text; };
const calm = matchMedia('(prefers-reduced-motion: reduce)');

const DASH = '–', SPACE = ' ';
const decimal = (x, digits) => (+x.toFixed(digits) || 0).toFixed(digits).replace('-', '−');
const grouped = x => String(Math.round(x)).replace(/\B(?=(\d{3})+$)/g, SPACE).replace('-', '−');
const unit = (x, digits, name) => x === null || x === undefined || !Number.isFinite(x) ? DASH : (digits ? decimal(x, digits) : grouped(x)) + (name ? SPACE + name : '');
const clock = (t, seconds = true) => new Date(t).toISOString().slice(11, seconds ? 19 : 16);
const lasted = ms => { const m = Math.round(ms / 60000); return m < 60 ? `${m}${SPACE}min` : `${Math.floor(m / 60)}${SPACE}h ${m % 60}${SPACE}min`; };
const lamp = $('lamp'), hero = $('hero');

/* ── What was received ──────────────────────────────────────────────────────────────────────── */
const flights = new Map();           // by the number of the sonde
let shown = null, chosen = false;    // the flight on the page, and whether the user picked it
let unsaved = 0;                     // frames that exist nowhere else
let simulated = false, opened = false;                   // opened: from a file, or from the server
let heardAt = 0;                     // when the last frame came in, by the clock of this computer
let string = null;                   // length of the string as entered by the user, m
const backup = new Recording(() => soon());                // this browser receives, and writes a session
const session = new Following(                           // it reads along in another one
  frames => { heardAt = Date.now() - session.idle * 1000; frames.forEach(f => receive({ ...f, id: idOf(f.data) })); },
  () => soon(),
  () => { leaveSession(); soon(); note('The session was deleted from the server. The frames received so far remain open in this browser.'); });

function receive(frame, quietly = false) {
  const flight = flights.get(frame.id) ?? new Flight(frame.id), point = flight.add(frame);
  if (!point) return;
  if (!flights.has(frame.id)) { flight.string = string; flights.set(frame.id, flight); drawChoice(); }
  if (quietly) return;
  if (!shown || shown !== flight && !chosen && frame.at - shown.last.at > 60000) show(flight);
  else if (shown === flight) flight.shifted ? show(flight) : chart(point);
  flight.shifted = false;
  soon();
  return point;
}

function show(flight) {
  shown = flight;
  Object.values(charts).forEach(c => c.clear()); supply = new Supply();
  flight?.points.forEach(chart);
  drawChoice(); aboutShown = null; diagramsAt = 0;
  soon();
}

// Adds what comes from a file or from the server to what is there already
function insert(frames) {
  if (simulated) leaveFlight();
  // The clocks of two receivers may differ. With the time of the satellites the frames of both fall into place
  const apart = new Map(), order = (a, b) => a.at - b.at;
  for (const f of frames.sort(order)) { const id = idOf(f.data), flight = apart.get(id) ?? new Flight(id); apart.set(id, flight); flight.add(f); }
  const all = [...flights.values(), ...apart.values()].flatMap(f => f.frames.map((x, i) => ({ ...x, id: f.id, at: f.points[i].began }))).sort(order);
  flights.clear();
  for (const f of all) receive(f, true);
  opened = true;
  show([...flights.values()].reduce((a, b) => b.last.at > a.last.at ? b : a));
}
const idOf = data => new DataView(data.buffer, data.byteOffset).getUint32(1, true);

function clear() {
  flights.clear(); unsaved = heardAt = 0; opened = chosen = false;
  leaveSession();
  show(null); drawChoice(); track.fresh = true;
}
const nameOf = f => f.call || `Radiosonde ${f.id.toString(16).toUpperCase()}`;
function drawChoice() {
  const box = $('choice'), list = [...flights.values()];
  box.hidden = list.length < 2;
  box.replaceChildren(...list.map(f => make('option', { value: f.id, textContent: list.some(g => g !== f && g.call === f.call) ? `${nameOf(f)} (${f.id.toString(16).toUpperCase()})` : nameOf(f) })));
  if (shown) box.value = shown.id;
}

/* ── The receiver ───────────────────────────────────────────────────────────────────────────── */
const radio = { frequency: 437.7, gain: null, ppm: 0 };
try { const r = JSON.parse(localStorage.getItem('nfwReceiver')); if (r) for (const k in radio) if (typeof r[k] === 'number' || k === 'gain' && r[k] === null) radio[k] = r[k]; } catch { /* nothing was kept */ }
let stick = null, worker = null, port = 'closed';        // closed, opening, open, lost
let openedAt = 0, spectrumAt = 0, trouble = '';
const possible = 'usb' in navigator;

async function connect() {
  if (port === 'opening') return;
  if (stick) return stick.close();
  trouble = '';
  if (simulated) leaveFlight();
  leaveSession();
  port = 'opening'; soon();
  try {
    const { Stick } = await import('./sounding/stick.js');
    worker = new Worker(new URL('./sounding/worker.js', import.meta.url), { type: 'module' });
    worker.onmessage = ({ data }) => heard(data);
    worker.postMessage({ frequency: radio.frequency * 1e6 });
    const next = new Stick(samples => worker?.postMessage({ samples, at: Date.now() }, [samples]), stickChanged);
    if (await next.open({ frequency: radio.frequency * 1e6, gain: radio.gain, ppm: radio.ppm, bias: $('bias').checked })) { stick = next; return; }
  } catch (e) { trouble = e.message; }
  port = 'closed'; worker?.terminate(); worker = null;
  soon();
}
function stickChanged(state) {
  port = state;
  if (state === 'open') openedAt = Date.now();
  if (state === 'closed') { stick = null; worker?.terminate(); worker = null; }
  soon();
}
function heard({ what, power, data, snr, wrong, offset, late }) {
  if (what === 'spectrum') { spectrumAt = Date.now(); $('fall-note').hidden = true; return waterfall.add(power); }
  const frame = { id: idOf(data), at: Date.now() - late * 1000, data, snr, wrong, offset };
  heardAt = Date.now();
  const point = receive(frame);
  if (point) upload.add(point, radio.frequency, planned(flights.get(frame.id)));
  unsaved++;
  if (backup.code) backup.add([frame]); else if (wanted && !beginning && !backup.problem && authValid()) keepCopy(true);
}
function tune(changes) {
  Object.assign(radio, changes);
  try { localStorage.setItem('nfwReceiver', JSON.stringify(radio)); } catch { /* not allowed to */ }
  if ('frequency' in changes) { worker?.postMessage({ frequency: radio.frequency * 1e6 }); drawScale(); }
  stick?.set('frequency' in changes ? { frequency: radio.frequency * 1e6 } : changes);
  soon();
}
const watching = () => !!session.code && silence() < 600000;           // later it is a recording
const live = () => simulated || port === 'open' || watching();
// Horus and the other modes have the right of way, and the sonde is silent for up to 17 s while they transmit
const silence = () => !shown || simulated ? 0 : Date.now() - (heardAt || shown.last.at);
const lost = () => (port === 'open' || watching()) && silence() > 25000;

/* ── Charts ─────────────────────────────────────────────────────────────────────────────────── */
const ground = x => x.moved && speedOf(x.moved);
// id: [name, unit, digits, colour, value of a frame, least height of the axis]
const SERIES = {
  air: ['Air temperature', '°C', 1, '--viz-temp', x => x.d.air, 2], rh: ['Relative humidity', '%', 1, '--viz-hum', x => x.d.humidity, 5], pres: ['Pressure', 'hPa', 1, '--viz-pres', x => x.d.pressure, 2],
  alt: ['Altitude', 'm', 0, '--viz-aqua', x => x.z, 20], climb: ['Vertical speed', 'm/s', 1, '--viz-green', x => x.d.altitude === null ? null : x.d.climb, 2], wind: ['Ground speed', 'm/s', 1, '--viz-magenta', ground, 4],
  ozone: ['Ozone partial pressure', 'mPa', 2, '--viz-ozone', x => x.d.ozone?.pressure, 1], cell: ['Ozone cell current', 'µA', 3, '--viz-violet', x => x.d.ozone?.current, .1],
  sensor: ['Humidity sensor temperature', '°C', 1, '--viz-orange', x => x.d.sensor, 2], warmth: ['Humidity sensor heating', '%', 0, '--viz-power', x => x.d.heater, 20], cutout: ['Reference area temperature', '°C', 1, '--viz-orange', x => x.d.inner?.cutout, 4], reference: ['Reference area heating', '%', 0, '--viz-power', x => x.d.inner?.heating, 100],
  radio: ['Radio temperature', '°C', 1, '--viz-orange', x => x.d.inner?.radio, 4], processor: ['Processor temperature', '°C', 1, '--viz-orange', x => x.d.inner?.processor, 4],
  current: ['Supply current, estimated', 'mA', 0, '--viz-green', x => powerOf(x.d)?.total, 40], left: ['Battery charge left, estimated', '%', 0, '--viz-green', () => supply.state() ? 100 * (1 - supply.state().used) : null, 20], accuracy: ['Horizontal accuracy', 'm', 1, '--viz-blue', x => x.d.lat === null ? null : x.d.accuracy.place, 2],
  solar: ['Solar radiation correction', 'K', 2, '--viz-temp', x => x.d.inner ? -x.d.inner.solar : null, .2], lag: ['Humidity lag correction', '%', 1, '--viz-hum', x => x.d.inner && x.d.inner.humidity !== null && x.d.humidity !== null ? x.d.humidity - Math.min(100, Math.max(0, x.d.inner.humidity)) : null, 2],
  batt: ['Battery voltage', 'V', 2, '--viz-volt', x => x.d.battery, .1], sats: ['Satellites used', '', 0, '--viz-blue', x => x.d.satellites, 6],
  snr: ['Signal-to-noise ratio', 'dB', 1, '--viz-blue', x => x.snr, 6], wrong: ['Corrected bytes', '', 0, '--viz-orange', x => x.wrong, 4],
};
// Heating power above the temperature that it keeps
const HEATERS = { heat: ['warmth', 'sensor'], ref: ['reference', 'cutout'] };
const charts = {};
for (const id in SERIES) {
  const [label, name, digits, color, , span] = SERIES[id], pane = [{ label, unit: name, digits, color, span }];
  charts[id] = new TrendChart($('chart-' + id), pane, { page: 'sounding', utc: true });
  if ($('spark-' + id)) charts['spark-' + id] = new TrendChart($('spark-' + id), pane, { page: 'sounding', spark: true });
}
for (const id in HEATERS) charts['heater-' + id] = new TrendChart($('chart-heater-' + id), HEATERS[id].map((k, i) => { const [label, unit, digits, color, , span] = SERIES[k]; return { label, unit, digits, color, span }; }), { page: 'sounding', utc: true });
let supply = new Supply();
function chart(point) {
  const power = powerOf(point.d);
  if (shown?.started) supply.started = shown.started / 1000;
  if (power) supply.add(point.began / 1000, power.total, point.d.battery, point.d.inside);
  for (const id in HEATERS) charts['heater-' + id].push(point.began / 1000, ...HEATERS[id].map(k => SERIES[k][4](point) ?? NaN));
  for (const id in SERIES) { const v = SERIES[id][4](point) ?? NaN; charts[id].push(point.began / 1000, v); charts['spark-' + id]?.push(point.began / 1000, v); }
}

const skewT = new SkewT($('skewt')), hodograph = new Hodograph($('hodograph'));
const columns = [
  new Column($('column-temp'), [{ name: 'Dew point', color: '--viz-hum', digits: 1, unit: '°C', value: l => l.dew }, { name: 'Air', color: '--viz-temp', digits: 1, unit: '°C', value: l => l.air }]),
  new Column($('column-rh'), [{ name: 'Relative humidity', color: '--viz-hum', digits: 0, unit: '%', value: l => l.rh }], [0, 100]),
  new Column($('column-speed'), [{ name: 'Wind speed', color: '--viz-magenta', digits: 1, unit: 'm/s', value: l => l.wind && speedOf(l.wind) }]),
  new Column($('column-from'), [{ name: 'Wind direction', color: '--viz-violet', digits: 0, unit: '°', value: l => l.wind && fromOf(l.wind), dots: true }], [0, 360]),
  new Column($('column-climb'), [{ name: 'Vertical speed', color: '--viz-green', digits: 1, unit: 'm/s', value: l => l.climb }]),
  new Column($('column-ozone'), [{ name: 'Ozone', color: '--viz-ozone', digits: 2, unit: 'mPa', value: l => l.ozone }]),
];
const waterfall = new Waterfall($('waterfall'));
function drawScale() { $('scale').replaceChildren(...[-40, -20, 0, 20, 40].map(k => make('li', { textContent: k ? `${k > 0 ? '+' : '−'}${Math.abs(k)} kHz` : `${radio.frequency.toFixed(3)} MHz` }))); }

/* ── What the sonde is doing ────────────────────────────────────────────────────────────────── */
const usable = d => d.lat !== null && d.usable && !d.deceived;
const vector = w => w ? `${Math.round(fromOf(w)) || 360}° / ${unit(speedOf(w), 1, 'm/s')}` : DASH;      // direction and speed, as in every sounding
const quality = f => 100 * f.points.length / Math.max(1, f.sent);
let current = null;                  // the wind of the latest level

const OFFLINE = { kind: 'bad', step: 1, title: 'No connection to the server', text: 'The session is resumed automatically.' };
function situation() {
  const f = shown, x = f?.last, d = x?.d;
  if (!f) {
    if (trouble) return { kind: 'bad', step: 0, title: 'Receiver error', text: trouble, offer: true };
    if (session.code) return session.lost ? OFFLINE : { kind: 'wait', step: 1, title: 'Waiting for data', text: `Session ${spaced(session.code)} is open, but no frames have been received yet.` };
    if (port === 'opening') return { kind: 'wait', step: 0, title: 'Connecting to the receiver', text: 'Select the RTL-SDR device in the browser dialog.' };
    if (port === 'lost') return { kind: 'bad', step: 0, title: 'Receiver disconnected', text: 'Reconnect the RTL-SDR device. Reception resumes automatically.' };
    if (port === 'open') return { kind: 'wait', step: 1, title: `Waiting for a signal on ${radio.frequency.toFixed(3)}${SPACE}MHz`, text: Date.now() - openedAt < 40000 ? 'Switch on the radiosonde. The first frame follows the start-up of the sensors.' : 'No frames decoded so far. After the start-up the radiosonde may be silent for up to 3 minutes while it searches for satellites. Otherwise check the firmware configuration (NFW Sounding Protocol enabled), the frequency and the antenna connection.' };
    return { kind: 'idle', step: 0, title: 'Radiosonde reception', text: possible ? 'Reception of the NFW Sounding Protocol with an RTL-SDR receiver: all measurements once per second, with forward error correction.' : isSecureContext ? 'Reception requires an RTL-SDR receiver and Chrome or Edge on a computer or an Android phone. Recorded soundings can be opened in any browser.' : 'Browsers allow USB access only over HTTPS or on localhost. Recorded soundings can be opened here.', offer: true };
  }
  const { seen, release, top, landed, highest } = f.phases(), high = unit(x.z, 0, 'm'), at = i => f.points[i], away = () => `${vectorTo(at(release).d, d)} from the launch site`;
  if (port === 'lost') return { kind: 'bad', step: 0, title: 'Receiver disconnected', text: 'Reconnect the RTL-SDR device. Reception resumes automatically.' };
  const step = landed !== null ? 3 : top !== null ? 2 : release !== null ? 1 : 0;
  if (!live() && opened || !live() && port === 'closed') {
    const from = at(release ?? 0), text = `${nameOf(f)}, ${new Date(from.t).toLocaleDateString('en-GB', { day: 'numeric', month: 'long', year: 'numeric' })}, ${clock(from.t, false)}${SPACE}UTC. ${highest === null ? 'No launch recorded.' : `Maximum altitude ${unit(at(highest).z, 0, 'm')}, reached ${seen ? `after ${lasted(at(highest).t - from.t)}` : `at ${clock(at(highest).t, false)}${SPACE}UTC. The first frame was received in flight`}.`}`;
    return { kind: trouble ? 'bad' : 'good', step, flying: true, title: trouble ? 'Receiver error' : 'Recorded sounding', text: trouble || text, offer: !!trouble };
  }
  if (watching() && session.lost) return { ...OFFLINE, step, flying: release !== null };
  if (lost() && release === null && d.satellites < 4 && silence() < 200000) return { kind: 'wait', step: 2, title: 'Acquiring position', text: 'The radiosonde has paused its transmitter for up to 3 minutes, so that it finds satellites sooner. It needs an unobstructed view of the sky.' };
  if (lost()) return { kind: 'hot', step: step || 2, flying: release !== null, title: 'Signal lost', text: `Last frame ${silence() < 120000 ? `${Math.round(silence() / 1000)}${SPACE}s` : lasted(silence())} ago${d.lat === null ? ', without a position.' : ` at ${high}${seen && release !== null ? `, ${away()}` : ''}.`}` };
  if (landed !== null) return { kind: 'good', step: 3, flying: true, title: 'Landed', text: `${clock(at(landed).t, false)}${SPACE}UTC${seen ? `, ${lasted(at(landed).t - at(release).t)} after launch, ${away()}` : ''}. Transmission interval on the ground: 10${SPACE}s.` };
  if (release !== null && top !== null) return { kind: 'air', step: 2, flying: true, title: 'Descent', text: `Altitude ${high}, descent rate ${unit(-d.climb, 1, 'm/s')}. Burst at ${unit(at(top).z, 0, 'm')}, ${clock(at(top).t, false)}${SPACE}UTC.` };
  if (release !== null) return { kind: 'air', step: 1, flying: true, title: 'Ascent', text: `Altitude ${high}, ascent rate ${unit(d.climb, 1, 'm/s')}. ${seen ? 'Launched at' : 'First frame received in flight at'} ${clock(at(release).t, false)}${SPACE}UTC.` };
  const faults = faultsOf(d);
  if (d.stage < 0x04 || d.stage >= 0x10 && d.stage < 0x30) return { kind: 'wait', step: 2, title: 'Ground check in progress', text: 'Duration: a few minutes. The humidity sensor is heated to more than 100 °C, do not touch the end of the sensor boom.' };
  if (faults.length) return { kind: 'bad', step: 2, title: 'Fault detected', text: faults.length === 1 ? faults[0][1] : `${faults.length} faults, see “Radiosonde”.` };
  if (!usable(d)) return { kind: 'wait', step: 2, title: 'Acquiring position', text: `The radiosonde needs an unobstructed view of the sky. ${d.satellites} satellites in use.` };
  if (isHot(d.sensor, d.air)) return { kind: 'wait', step: 2, title: 'Ground check in progress', text: `The humidity sensor is cooling down after the check. Sensor temperature: ${unit(d.sensor, 0, '°C')}.` };
  return { kind: 'good', step: 3, title: 'Ready for launch', text: `Ground check passed, ${d.satellites} satellites in use. The launch is detected automatically.` };
}
const vectorTo = (a, b) => { const [m, to] = distance(a, b); return Number.isFinite(m) ? `${unit(m / 1000, 1, 'km')} (${Math.round(to)}°)` : DASH; };

const STEPS = ['Receiver', 'Signal', 'Ground check', 'Ready'];
let view = null, viewAsked = false, stepsShown = '';
function drawHero() {
  const s = situation(), x = shown?.last, d = x?.d, list = STEPS, key = String(s.step);
  hero.dataset.kind = lamp.dataset.kind = s.kind;
  write($('title'), s.title); write($('state'), s.title); write($('text'), s.text); write($('phase'), s.title); write($('phase-text'), s.text);
  hero.hidden = !!s.flying; $('phases').hidden = !s.flying; $('phases').dataset.kind = s.kind;
  if (s.flying) drawLine();
  write($('source'), simulated ? 'Simulated flight' : shown ? `${nameOf(shown)}${port === 'open' ? `, ${radio.frequency.toFixed(3)}${SPACE}MHz` : watching() ? ', live session' : ''}` : port === 'open' ? `RTL-SDR${stick?.tuner ? `, tuner ${stick.tuner}` : ''}` : session.code ? 'Live session' : trouble ? 'Not connected' : 'No receiver connected');
  write($('trouble'), trouble); $('trouble').hidden = !trouble || tab === 'now';       // the overview shows it larger
  if (key !== stepsShown) {
    stepsShown = key;
    $('steps').replaceChildren(...list.map((name, i) => {
      const done = i < s.step || i === s.step && i === 3, li = make('li', { className: done ? 'done' : i === s.step ? 'now' : '' }, make('i', {}, ...(done ? [icon('check')] : [])), name);
      if (i === s.step) li.setAttribute('aria-current', 'step');
      return li;
    }));
  }
  const before = !shown && port === 'closed' && !session.code && kept();
  $('start').hidden = !s.offer; $('start-connect').hidden = !possible;
  $('open-link').hidden = $('guide-link').hidden = !!shown || port !== 'closed' || !!session.code;
  $('continue').hidden = !before;
  if (before) write($('continue'), `Resume the reception of ${new Date(before.at).toLocaleTimeString([], { hour: '2-digit', minute: '2-digit' })}`);

  if (s.flying) return;                // the picture is for the preparation, in flight the numbers count
  const altitude = d && d.altitude !== null ? Math.max(0, d.altitude) : 150, on = d && live() && !lost(), hot = d?.sensor ?? 0;
  view?.set({
    lamp: !on ? 'off' : { good: 'green', bad: 'red' }[s.kind] ?? 'orange', heat: on ? hot : 0, altitude, view: 'sonde', flying: false, falling: false,
    labels: !on ? {} : { air: d.air === null ? '' : unit(d.air, 1, '°C'), humidity: isHot(d.sensor, d.air) ? `Heated, ${unit(hot, 0, '°C')}` : d.humidity === null ? '' : unit(d.humidity, 0, '%'), position: d.satellites ? `${d.satellites} satellites` : '', pressure: d.measured && d.pressure ? unit(d.pressure, 1, 'hPa') : '' },
  });
  if (!view) hero.classList.toggle('pale', document.documentElement.dataset.theme !== 'dark' && altitude < 8000);
}
// Launch, burst and landing with their times and heights
let lineShown = '';
function drawLine() {
  const f = shown, { seen, release, top, landed, highest } = f.phases(), at = i => f.points[i];
  const item = (name, i, words = x => unit(x.z, 0, 'm')) => [name, i === null ? DASH : `${clock(at(i).t)}${SPACE}UTC`, i === null ? '' : words(at(i)), i !== null];
  const list = [item(seen || release === null ? 'Launch' : 'First frame', release), top === null && highest !== null ? ['Ascent', lasted(at(highest).t - at(release).t), unit(at(highest).z, 0, 'm'), false] : item('Burst', top), item('Landing', landed, x => seen ? vectorTo(at(release).d, x.d) : unit(x.z, 0, 'm'))], key = JSON.stringify(list);
  if (key === lineShown) return;
  lineShown = key;
  $('line').replaceChildren(...list.map(([name, time, more, done]) => make('li', { className: done ? 'done' : '' }, make('span', { textContent: name }), make('b', { textContent: time }), make('small', { textContent: more }))));
}

/* ── Tables ─────────────────────────────────────────────────────────────────────────────────── */
const EARTH = 6371008.8, RAD = Math.PI / 180;
function distance(a, b) {            // [metres, direction in degrees] on the ground, from a to b
  if (a?.lat === null || b?.lat === null || !a || !b) return [NaN, NaN];
  const p = a.lat * RAD, q = b.lat * RAD, l = (b.lon - a.lon) * RAD, h = Math.sin((q - p) / 2) ** 2 + Math.cos(p) * Math.cos(q) * Math.sin(l / 2) ** 2;
  return [2 * EARTH * Math.asin(Math.sqrt(h)), (Math.atan2(Math.sin(l) * Math.cos(q), Math.cos(p) * Math.sin(q) - Math.sin(p) * Math.cos(q) * Math.cos(l)) / RAD + 360) % 360];
}
const coordinate = (v, a, b) => v === null ? DASH : `${Math.abs(v).toFixed(5)}° ${v < 0 ? b : a}`;
const last = read => () => shown ? read(shown.last.d, shown.last) : DASH;
const phase = (name, read) => () => { const i = shown?.phases()[name] ?? null; return i === null ? DASH : read(shown.points[i], shown); };
let about = null;                    // what profile.js finds in the ascent
const height = z => unit(z, 0, 'm');
const site = (x, f) => f.phases().seen ? vectorTo(x.d, f.last.d) : DASH;
const ohm = 'Ω';
// id: [name, value, explanation]
const TABLES = {
  stability: [
    ['Showalter index', () => unit(about?.showalter, 1, '°C'), 'Temperature at 500 hPa minus the temperature of a parcel lifted there from 850 hPa. The layer near the ground is not included.\nBelow 3 °C showers are possible, below −3 °C thunderstorms become likely, below −6 °C severe ones.'],
    ['K index', () => unit(about?.k, 0, '°C'), '(T850 − T500) + Td850 − (T700 − Td700). Combines the temperature gradient with the moisture in the lower troposphere.\nAbove 20 °C isolated thunderstorms, above 30 °C scattered, above 35 °C numerous.'],
    ['Total totals', () => unit(about?.totals, 0, '°C'), 'T850 + Td850 − 2 · T500.\nAbove 44 °C thunderstorms are possible, above 50 °C severe ones.'],
    ['SWEAT index', () => unit(about?.sweat, 0, ''), 'Severe weather threat index (Miller 1972): dew point at 850 hPa, total totals, and speed and turning of the wind between 850 and 500 hPa.\nAbove 300 severe thunderstorms are possible, above 400 tornadoes.'],
    ['Lapse rate, 0–3 km', () => unit(about?.lapse.low, 1, '°C/km'), 'Mean decrease of the temperature with height in the lowest 3 km above the ground.\nStandard atmosphere: 6.5 °C/km. Dry adiabatic: 9.8 °C/km. Above 7 °C/km the air is conditionally unstable.'],
    ['Lapse rate, 850–500 hPa', () => unit(about?.lapse.deep, 1, '°C/km'), 'Mean decrease of the temperature with height between 850 and 500 hPa. Above 7 °C/km convection can grow strong if there is enough moisture.'],
    ['Lapse rate, 700–500 hPa', () => unit(about?.lapse.middle, 1, '°C/km'), 'Mean decrease of the temperature with height between 700 and 500 hPa. Above 7 °C/km large hail becomes more likely.'],
  ],
  shear: [
    ['Maximum wind', () => about?.fastest ? `${vector(about.fastest.wind)}, ${height(about.fastest.z)}` : DASH, 'Highest wind speed of the ascent and its altitude above mean sea level. In the middle latitudes this is usually the jet stream, a little below the tropopause.'],
    ['Mean wind, 0–6 km', () => vector(about?.storm?.mean), 'Mean wind of the lowest 6 km above the ground, weighted with the pressure. Single thunderstorm cells move approximately with this wind.'],
    ['Bulk shear, 0–500 m', () => unit(gap(500), 1, 'm/s'), 'Magnitude of the vector difference between the wind at 500 m above the ground and the wind at the ground.'],
    ['Bulk shear, 0–1 km', () => unit(gap(1000), 1, 'm/s'), 'Magnitude of the vector difference between the wind at 1 km above the ground and the wind at the ground.\nAbove 10 m/s together with a low condensation level it favours tornadoes.'],
    ['Bulk shear, 0–3 km', () => unit(gap(3000), 1, 'm/s'), 'Magnitude of the vector difference between the wind at 3 km above the ground and the wind at the ground.\nAbove 15 m/s it favours squall lines.'],
    ['Bulk shear, 0–6 km', () => unit(gap(6000), 1, 'm/s'), 'Magnitude of the vector difference between the wind at 6 km above the ground and the wind at the ground.\nBelow 10 m/s thunderstorms are short-lived, above 18 m/s supercells are possible.'],
    ['Storm motion, right-moving', () => vector(about?.storm?.right), 'Expected motion of a right-moving supercell after Bunkers et al. (2000): mean wind of 0–6 km with a deviation of 7.5 m/s to the right of the shear. Given as the direction it comes from. RM in the hodograph.'],
    ['Helicity (SRH), 0–1 km', () => unit(about?.helicity[1000], 0, 'm²/s²'), 'Storm-relative helicity: how strongly the wind that flows into a right-moving storm turns with height. Twice the area between the hodograph and the storm motion.\nAbove 100 m²/s² it favours tornadoes.'],
    ['Helicity (SRH), 0–3 km', () => unit(about?.helicity[3000], 0, 'm²/s²'), 'Storm-relative helicity of the lowest 3 km.\nAbove 150 m²/s² rotating thunderstorms are possible, above 300 m²/s² they become likely.'],
  ],
  heights: [
    ['Tropopause', () => about?.tropopause ? `${height(about.tropopause.z)}, ${unit(about.tropopause.t, 1, '°C')}` : DASH, 'Lowest level at which the lapse rate falls to 2 °C/km and stays below that on average within the next 2 km (WMO definition).\nAbout 9 km near the poles, 11 km in the middle latitudes, 17 km in the tropics.'],
    ['Freezing level, 0 °C', () => height(about?.freezing), 'Lowest altitude at which the air temperature is 0 °C.'],
    ['Wet-bulb zero', () => height(about?.wetZero), 'Lowest altitude at which the wet-bulb temperature is 0 °C. Snow and hail begin to melt below it.\n2 to 3 km above the ground is most favourable for large hail.'],
    ['−10 °C level', () => height(about?.minus10), 'Lowest altitude with an air temperature of −10 °C. Icing is most frequent between 0 and −15 °C, and charge separation in thunderstorms begins about here.'],
    ['−20 °C level', () => height(about?.minus20), 'Lowest altitude with an air temperature of −20 °C. The layer between −10 and −30 °C is where large hail grows.'],
    ['Precipitable water', () => unit(about?.water, 1, 'mm'), 'Water vapour of the whole air column, given as the depth of liquid water.\n5–15 mm in a middle latitude winter, 20–40 mm in summer, more than 50 mm in the tropics.'],
    ['Thickness, 1000–500 hPa', () => unit(about?.thickness, 0, 'm'), 'Vertical distance between the two pressure levels, a measure of the mean temperature of the lower troposphere. If the pressure at the ground is below 1000 hPa, that level is extrapolated.\nAbout 5400 m is often used as the limit between snow and rain.'],
  ],
  flight: [
    ['Launch', phase('release', (x, f) => `${f.phases().seen ? '' : 'Not received. First frame: '}${clock(x.t)}${SPACE}UTC, ${height(x.z)}`)], ['Burst', phase('top', x => `${clock(x.t)}${SPACE}UTC, ${height(x.z)}`)], ['Landing', phase('landed', x => `${clock(x.t)}${SPACE}UTC, ${height(x.z)}`)],
    ['Maximum altitude', phase('highest', x => `${height(x.z)}, ${unit(x.d.pressure, x.d.pressure < 100 ? 1 : 0, 'hPa')}`)],
    ['Mean ascent rate', phase('highest', (x, f) => { const from = f.points[f.phases().release], s = (x.t - from.t) / 1000; return s > 60 ? unit((x.z - from.z) / s, 1, 'm/s') : DASH; })],
    ['Distance from launch site', phase('release', site), 'Great-circle distance and direction from the launch site to the latest position.'],
  ],
  place: [
    ['Latitude', last(d => coordinate(d.lat, 'N', 'S'))], ['Longitude', last(d => coordinate(d.lon, 'E', 'W'))], ['Altitude (MSL)', last((d, x) => height(x.z)), 'Altitude above mean sea level, extrapolated from the time of the GNSS solution to the time of the measurement.'],
    ['Ground speed and course', last(d => d.lat === null ? DASH : `${unit(d.speed, 1, 'm/s')}, ${Math.round(d.heading)}°`), 'Motion of the radiosonde itself, including its swinging under the balloon. The wind is calculated from it, see “Vertical profiles”.'], ['Vertical speed', last(d => d.lat === null ? DASH : unit(d.climb, 1, 'm/s'))],
    ['Distance from launch site', phase('release', site), 'Great-circle distance and direction from the launch site to the latest position.'],
    ['Horizontal accuracy', last(d => d.lat === null ? DASH : `± ${unit(d.accuracy.place, 1, 'm')}`), 'Estimate of the GNSS receiver (one standard deviation).'], ['Vertical accuracy', last(d => d.lat === null ? DASH : `± ${unit(d.accuracy.altitude, 1, 'm')}`), 'Estimate of the GNSS receiver (one standard deviation).'],
    ['PDOP', last(d => d.dop ? decimal(d.dop, 1) : DASH), 'Position dilution of precision: how much the geometry of the satellites increases the position error.\nBelow 2 very good, 2 to 5 good, above 5 poor.'],
    ['Jamming indicator', last(d => `${d.jamming}${SPACE}/${SPACE}255`), 'Strength of a continuous interfering signal in the GNSS band, as estimated by the receiver. 0 = none, 255 = strong.'],
  ],
  reception: [
    ['Frames received', () => shown ? `${grouped(shown.points.length)} of ${grouped(shown.sent)}` : DASH, 'Decoded frames, and frames transmitted between the first and the last of them according to the frame counter.'], ['Frame loss', () => shown ? `${grouped(shown.sent - shown.points.length)} (${decimal(100 - quality(shown), 1)}${SPACE}%)` : DASH],
    ['Signal-to-noise ratio', last((d, x) => unit(x.snr, 1, 'dB')), 'Energy per bit relative to the noise density (Eb/N0) of the latest frame.\nBelow about 4 dB frames begin to be lost.'], ['Corrected bytes', last((d, x) => x.wrong === null ? DASH : `${x.wrong}${SPACE}/${SPACE}175`), 'Bytes of the latest frame repaired by the Reed-Solomon code. It corrects up to 32 of them at unknown places, and more when the receiver itself marks doubtful ones.'],
    ['Carrier offset', last((d, x) => unit(x.offset === null ? null : x.offset / 1000, 2, 'kHz')), 'Difference between the received and the set frequency: errors of the oscillators in the radiosonde and in the receiver, and the Doppler shift.'], ['Frame counter', last(d => grouped(d.number)), 'Number of the latest frame, counted since the radiosonde was switched on.'],
  ],
  raw: [
    ['Temperature sensor, resistance', last(d => unit(d.raw.air || null, 3, ohm)), 'Platinum resistance thermometer at the tip of the sensor boom, about 1000 Ω at 0 °C. The air temperature is calculated from it.'],
    ['Humidity sensor, capacitance', last(d => unit(d.raw.humidity || null, 3, 'pF')), 'Capacitance of the polymer humidity sensor. It rises with the relative humidity.'],
    ['Humidity sensor, resistance', last(d => unit(d.raw.sensor || null, 3, ohm)), 'Platinum resistance thermometer on the chip of the humidity sensor.'],
    ['Humidity sensor, temperature', last(d => unit(d.sensor, 2, '°C')), 'The chip is heated a few degrees above the air temperature, which prevents icing.'],
    ['Humidity sensor, relative humidity', last(d => unit(d.sensorHumidity, 2, '%')), 'Relative humidity at the temperature of the heated sensor. The humidity of the ambient air follows from this value and both temperatures.'],
    ['Humidity sensor, heating power', last(d => unit(d.heater, 0, '%')), 'Duty cycle of the heater on the humidity sensor chip.'],
    ['Pressure sensor RPM411, uncorrected', last(d => unit(d.raw.pressure, 3, 'hPa')), 'Reading of the module, before its correction factor and the filter.'], ['Pressure sensor RPM411, temperature', last(d => unit(d.module, 0, '°C'))],
    ['Measurement age', last(d => unit(d.boomAge, 2, 's')), 'Time between the measurement of temperature and humidity and the start of the frame. It is taken into account in all profiles.'],
  ],
};
// Is there a level of the ascent with a pressure and a temperature?
const profiled = () => { const { release, highest } = shown.phases(); return release !== null && highest - release > 5 && shown.points.some((x, i) => i >= release && x.d.pressure && x.d.air !== null); };
const gap = z => { const s = about?.shear[z]; return s ? speedOf(s) : null; };
const cells = [];
for (const id in TABLES) for (const [name, read, why] of TABLES[id]) {
  const dd = make('dd', { textContent: DASH });
  $(id).append(make('div', {}, make('dt', {}, name, ...(why ? [help(name, why)] : [])), dd));
  cells.push([dd, read]);
}
const HEADS = {                      // explanations of the columns
  parcels: [null, ['Surface parcel', 'Air lifted from the ground with the temperature and the dew point measured there.'], ['Mixed-layer parcel', 'Air lifted from the ground with the mean potential temperature and mixing ratio of the lowest 100 hPa. It represents the air that feeds clouds on a sunny day better than a single value at the ground.'], ['Most unstable parcel', 'Air lifted from the level with the highest equivalent potential temperature within the lowest 300 hPa. It shows elevated instability, for example above a cold layer at the ground.']],
  inversions: [['Temperature inversions', 'Layers in which the temperature rises with height by 1 °C or more, from the ground to the tropopause. They limit vertical mixing and hold back convection.']],
  standard: [null, ['Geopotential height', 'Height corrected for the gravity at the launch site, in geopotential metres, as in weather charts.'], null, null, null, ['Mixing ratio', 'Mass of water vapour per mass of dry air.'], ['Potential temperature', 'Temperature the air would have if it were brought to 1000 hPa without exchanging heat. It rises with height in stable air.'], ['Wind', 'Direction from which the wind blows, and its speed.']],
};
for (const id in HEADS) $(id).closest('table').querySelectorAll('th').forEach((th, i) => { if (HEADS[id][i]) th.insertBefore(help(...HEADS[id][i]), th.querySelector('i')); });
$('power-title').dataset.help = ABOUT;
document.querySelectorAll('#app-sounding [data-help]').forEach(el => el.append(help(el.textContent, el.dataset.help)));
const PARCELS = [
  ['CAPE', q => unit(q.cape, 0, 'J/kg'), 'Convective available potential energy: the energy a parcel gains from its buoyancy while it is warmer than the air around it.\nBelow 300 J/kg weak, 1000–2500 J/kg moderate, above 2500 J/kg strong instability.'],
  ['CIN', q => unit(q.cin, 0, 'J/kg'), 'Convective inhibition: the energy needed to lift the parcel to its level of free convection.\nFrom −50 J/kg on it delays convection, below −200 J/kg it usually prevents it.'],
  ['Lifted index', q => unit(q.lifted, 1, '°C'), 'Air temperature minus parcel temperature at 500 hPa.\nNegative values mean instability, below −4 °C strong, below −6 °C very strong.'],
  ['LCL', q => place(q.lcl), 'Lifted condensation level, where the parcel becomes saturated. Approximately the base of cumulus clouds.'],
  ['LFC', q => place(q.lfc), 'Level of free convection: from here on the parcel is warmer than the air around it and rises by itself.'],
  ['EL', q => place(q.el), 'Equilibrium level, where the parcel is again as cold as the air around it. Approximately the top of cumulonimbus clouds.'],
];
const place = l => l ? `${height(l.z)}, ${unit(l.p, 0, 'hPa')}` : DASH;
const parcelCells = PARCELS.flatMap(([name, read, why]) => { const tds = ['parcel', 'mixed', 'unstable'].map(k => [make('td', { textContent: DASH }), () => about?.[k] ? read(about[k]) : DASH]); $('parcels').append(make('tr', {}, make('th', { scope: 'row' }, name, help(name, why)), ...tds.map(t => t[0]))); return tds; });
function drawAnalysis() {
  for (const [td, read] of parcelCells) write(td, read());
  const line = (...texts) => make('tr', {}, ...texts.map(textContent => make('td', { textContent }))), a = about, released = shown?.phases().release ?? null;
  const missing = released !== null && shown.points.length - released > 60 && !profiled() ? 'Not available without pressure and temperature' : 'No ascent data';
  $('inversions').replaceChildren(...(a?.inversions.length ? a.inversions.slice(0, 8).map(i => line(height(i.base), height(i.top), height(i.top - i.base), `+${unit(i.top_t - i.base_t, 1, '°C')}`)) : [make('tr', {}, make('td', { colSpan: 4, className: 'none', textContent: a ? 'None detected' : missing }))]));
  $('standard').replaceChildren(...(a?.standard.length ? a.standard.map(l => line(String(l.p), grouped(geopotential(l.z, a.ground.lat ?? 45)), unit(l.air, 1), unit(l.dew, 1), unit(l.rh, 0), l.dew === null ? DASH : (w => unit(w, w < 1 ? 3 : 1))(mixing(saturation(l.dew), l.p)), unit(potential(l.air, l.p), 1), l.wind ? `${Math.round(fromOf(l.wind)) || 360} / ${unit(speedOf(l.wind), 1)}` : DASH)) : [make('tr', {}, make('td', { colSpan: 8, className: 'none', textContent: missing }))]));
  write($('analysed'), a ? `Ascent, ${height(a.ground.z)} to ${height(a.top.z)}` : '');
}
for (const id in SERIES) { const [, name, digits, , read] = SERIES[id], b = $('now-' + id); if (b) cells.push([b, last((d, x) => unit(read(x), digits, name))]); }
for (const [id, digits] of [['air', 1], ['rh', 0], ['pres', 1], ['alt', 0], ['climb', 1]]) cells.push([$(id), last((d, x) => unit(SERIES[id][4](x), digits, ''))]);
cells.push([$('wind'), () => current ? unit(speedOf(current), 1, '') : DASH]);
cells.push([$('wind-name'), () => current ? `Wind, ${Math.round(fromOf(current)) || 360}°` : 'Wind'], [$('pres-name'), () => !shown || shown.last.d.measured || shown.last.d.pressure === null ? 'Pressure' : 'Pressure (derived)'],
  [$('fix'), last(d => d.lat === null ? 'No fix' : d.deceived ? 'Implausible' : d.fix === 3 ? '3D fix' : '2D fix')], [$('now-offset'), () => shown?.last.offset ? `Offset ${unit(shown.last.offset / 1000, 2, 'kHz')}` : ''],
  [$('utc'), () => simulated ? clock(shown.last.began) : live() || !shown ? clock(Date.now()) : clock(shown.last.began)], [$('signal'), last((d, x) => unit(x.snr, 0, 'dB'))], [$('share'), () => shown ? `${decimal(quality(shown), quality(shown) > 99.5 ? 0 : 1)}${SPACE}%` : DASH],
  [$('age'), () => { const s = Math.round(silence() / 1000); return simulated ? 'Simulated' : !shown ? DASH : port === 'closed' && !watching() ? 'Recorded' : s < 3 ? 'Now' : s < 120 ? `${s} s ago` : `${Math.floor(s / 60)} min ago`; }]);

const SYSTEMS = ['GPS', 'Galileo', 'BeiDou', 'GLONASS'].map((name, i) => {
  const bar = make('i'), b = make('b', { textContent: DASH });
  $('systems').append(make('div', {}, make('span', { textContent: name }), make('span', { className: 'bar' }, bar), b));
  return () => { const n = shown?.last.d.systems[i]; write(b, n === undefined ? DASH : String(n)); bar.style.width = Math.min(100, (n ?? 0) / 14 * 100) + '%'; };
});

let checksShown = '', aboutShown = null;
let decoded = [null, null];
function about$(bytes) { if (decoded[0] !== bytes) decoded = [bytes, decode(bytes)]; return decoded[1]; }
const KINDS = ['pip', 'horusV3', 'horusV2', 'aprs', 'rtty', 'morse', 'fox', 'sounding'];
function powerOf(d) {
  if (!d.inner) return null;
  const a = shown?.about && about$(shown.about), protocol = a?.modes.find(m => m.kind === 7), others = d.state.silent || !a ? [] : a.modes.filter(m => m.kind !== 7);
  return budget({ heater: d.heater, sensor: d.sensor, reference: d.inner.heating, gps: a?.gps, saving: d.inner.saving > 2, module: d.module !== null, boom: a?.on.boomOn !== false && !d.state.boom,
    modes: [{ mode: 'sounding', power: protocol?.power ?? 7, period: d.state.landed ? 10 : 1 }, ...others.map(m => ({ mode: KINDS[m.kind], power: m.power, period: m.seconds }))] });
}
let powerShown = '';
function drawPower(d) {
  if (d && !d.inner) d = { ...d, inner: shown?.points.slice(-30).findLast(x => x.d.inner)?.d.inner };                    // the frame with these values was lost
  const power = d && powerOf(d), key = JSON.stringify([power, d?.battery, d?.sensor, d?.air]);
  if (key === powerShown) return;
  powerShown = key;
  $('power-none').hidden = $('thermo-none').hidden = !!power;
  if (!power) { $('power').replaceChildren(); $('thermo').replaceChildren(); return; }
  drawBudget($('power'), power, supply, d.battery);
  $('thermo').replaceChildren(thermometer([['Air', d.air], ['Humidity sensor', d.sensor], ['Reference area', d.inner.cutout], ['Radio', d.inner.radio], ['Processor', d.inner.processor], ['Pressure sensor RPM411', d.module]]));
}

function drawSonde() {
  const d = shown?.last.d, list = [];
  if (d) {
    const bad = new Map(faultsOf(d)), add = (name, fault, words) => list.push([bad.has(fault) ? 'bad' : 'good', name, bad.has(fault) ? 'Fault' : words]);
    add('Sensor boom', 'Sensor boom', 'Connected'); add('Ground check', 'Sensor check', d.stage < 0x04 || d.stage >= 0x10 && d.stage < 0x30 ? 'In progress' : 'Passed');
    if (d.measured || bad.has('Pressure sensor RPM411')) add('Pressure sensor RPM411', 'Pressure sensor RPM411', 'Connected'); else list.push(['off', 'Pressure sensor RPM411', 'Not installed']);
    add('Battery voltage', 'Battery', unit(d.battery, 2, 'V'));
    list.push(usable(d) ? ['good', 'GNSS position', `${d.satellites} satellites`] : d.deceived || d.state.jammed ? ['bad', 'GNSS position', 'Implausible'] : ['wait', 'GNSS position', `${d.satellites} satellites`]);
    if (d.ozone || bad.has('Ozone instrument')) add('Ozone instrument', 'Ozone instrument', unit(d.ozone?.pressure, 2, 'mPa'));
    if (d.state.settings) list.push(['bad', 'Stored settings', 'Corrupted, not used']);
  }
  const key = JSON.stringify(list);
  if (key !== checksShown) {
    checksShown = key;
    $('checks').replaceChildren(...list.map(([state, name, words]) => make('li', { className: state }, make('i', {}, icon({ good: 'check', bad: 'x', wait: 'ellipsis', off: 'power' }[state])), make('span', { textContent: name }), make('b', { textContent: words }))));
    $('checks-none').hidden = list.length > 0;
  }
  drawPower(d);
  if (aboutShown === (shown?.about ?? undefined)) return;
  aboutShown = shown?.about ?? undefined;
  const a = aboutShown && about$(aboutShown);
  $('about').replaceChildren(...(a ? [make('div', { className: 'sd-beside' }, transmissions({ ...a, soundingCall: shown.call }), ...(simulated ? [] : build(a, { message: () => {} }))), settings(a)] : []));
  $('about-none').hidden = !!a;
}

/* ── Map ────────────────────────────────────────────────────────────────────────────────────── */
const track = new TrackMap($('map'));
function drawMap() {
  const f = shown, path = [];
  if (f) { const step = Math.max(1, Math.floor(f.points.length / 2500)); f.points.forEach((x, i) => { if ((i % step === 0 || i === f.points.length - 1) && usable(x.d)) path.push([x.d.lat, x.d.lon]); }); }
  const { seen, release, top, landed } = f?.phases() ?? {}, place = i => i !== null && i !== undefined && f.points[i].d.lat !== null ? [f.points[i].d.lat, f.points[i].d.lon] : null;
  track.draw(path, path.at(-1) ?? null, { zoom: simulated ? 9 : 12, follow: live() && !lost(), places: { [seen ? 'Launch' : 'First frame']: place(release), Burst: place(top), Landing: place(landed) } });
  if (track.fresh && track.map && path.length) { track.fresh = false; if (!live()) track.fit(); }
}
track.fresh = true;

/* ── Save and open ──────────────────────────────────────────────────────────────────────────── */
const FORMATS = {
  json: ['.nfw.json', 'application/json', () => { unsaved = 0; return toFile([...flights.values()]); }],
  csv: ['.csv', 'text/csv', f => toCsv(f)],
  bufr: ['.bufr', 'application/octet-stream', f => { const a = f.about && decode(f.about); return toBufr(f, { frequency: port === 'open' ? radio.frequency * 1e6 : null, solar: a?.on.solar ?? null, lag: a?.on.lag ?? null, version: a ? `v${a.version}` : '' }); }],
  spc: ['.spc', 'text/plain', f => toSharppy(f.levels(), nameOf(f))],
  kml: ['.kml', 'application/vnd.google-earth.kml+xml', f => toKml(f, nameOf(f))],
};
function save(kind) {
  const f = shown, [ending, type, write] = FORMATS[kind], content = write(f), from = f.points[f.phases().release ?? 0];
  if (!content?.length) return note('No complete ascent data for this format yet.');
  const a = make('a', { download: `${nameOf(f).replace(/[^\w-]+/g, '-')}-${new Date(from.t).toISOString().slice(0, 16).replace(/[-:]/g, '').replace('T', '-')}${ending}`, href: URL.createObjectURL(new Blob([content], { type })) });
  a.click();
  setTimeout(() => URL.revokeObjectURL(a.href), 5000);
}
const note = text => write($('data-note'), text);
function open_(text) {
  try { const frames = fromFile(text), before = flights.size; insert(frames); note(`${grouped(frames.length)} frames loaded${before ? ' and merged with the existing data' : ''}.`); return true; } catch (e) { note(e.message); openTab('data'); return false; }
}
// A session of another browser, or the last one of this. follow: go on with what comes
let asked = 0;
async function openSession(code, follow = port === 'closed') {
  const mine = ++asked;
  note('Loading...');
  try {
    const found = await session.open(code), before = flights.size;
    if (mine !== asked) return false;
    if (!found.frames.length && !follow) throw new Error('The session contains no frames.');
    if (found.frames.length) insert(found.frames); else if (simulated) leaveFlight();
    note(`${grouped(found.frames.length)} frames loaded${before ? ' and merged with the existing data' : ''}.`);
    if (!follow || port !== 'closed') return true;
    heardAt = Date.now() - found.idle * 1000; opened = true;
    session.listen(found);
    address(found.code); soon();
    return true;
  } catch (e) { if (mine === asked) { note(e.status === 404 ? 'No session exists for this code.' : e.message); openTab('data'); } return false; }
}
function leaveSession() { asked++; if (session.code) { session.end(); address(''); } }
// The address of the page opens the session as well
const address = code => { if (location.hash.startsWith('#sounding')) history.replaceState(null, '', `${location.pathname}${location.search}#sounding${code && '/' + code}`); };
async function resume() {
  const before = kept();
  if (!before || !await openSession(before.code, false)) return;
  unsaved = 0;
  await backup.begin({}, before).catch(() => {});
  soon();
}

// The session on the server. It is on unless the user switched it off, and begins with the first frame. The captcha of
// the builder comes here when it is needed: as soon as a receiver is connected, so that the backup misses nothing
let wanted = true, beginning = false;
try { wanted = localStorage.getItem('nfwBackup') !== 'off'; } catch { /* nothing was kept */ }
const asks = () => wanted && !backup.code && !backup.problem && !simulated && !authValid() && port !== 'closed';
function lendCaptcha(open = !root.classList.contains('hidden')) {
  const form = document.getElementById('verify-form'), home = document.getElementById('verify-done').parentElement;
  const here = open && asks() ? tab === 'data' ? $('verify') : $('ask-form') : null;
  $('ask').hidden = !here || tab === 'data';
  if (here ? form.parentElement === here : form.parentElement === home) return;
  if (here) { const first = form.parentElement === home; here.append(form); if (first) loadCaptcha(); } else document.getElementById('verify-done').before(form);
}
async function keepCopy(yes, remember = false) {
  wanted = yes;
  if (remember) try { localStorage.setItem('nfwBackup', yes ? 'on' : 'off'); } catch { /* not allowed to */ }
  if (!yes) { backup.end(); backup.problem = ''; return soon(); }
  if (remember) backup.problem = '';
  if (simulated || beginning || backup.code || !authValid() || !flights.size || port === 'closed') return soon();
  beginning = true;
  try {
    await backup.begin(authHeaders());
    backup.add([...flights.values()].flatMap(f => f.frames).sort((a, b) => a.at - b.at));
  } catch (e) {
    if (e.status === 401) authExpired(); else { backup.problem = `Session not possible: ${e.message}`; setTimeout(() => { if (!backup.code && port !== 'closed') backup.problem = ''; }, 60000); }
  }
  beginning = false;
  soon();
}
// The public map of SondeHub Amateur, only for frames that this browser receives itself
const upload = new Upload(() => soon());
const planned = f => (f.about && decode(f.about)?.modes.find(m => m.kind === 7)?.mhz[0]) ?? null;
$('hub').checked = upload.on; $('hub-call').value = upload.call;
$('hub').addEventListener('change', e => { upload.set({ on: e.target.checked }); if (upload.on && !upload.call) $('hub-call').focus(); });
$('hub-call').addEventListener('change', e => upload.set({ call: station(e.target.value) }));
$('hub-form').addEventListener('submit', e => { e.preventDefault(); $('hub-call').blur(); });
function drawUpload() {
  const { on, call, ready, sent, problem, waits } = upload, last = shown && !simulated && sent ? shown.last.d.call : '';
  write($('hub-text'), !on ? 'Off. When switched on, this browser sends the position and the measurements to SondeHub Amateur every 10 s. They are public there, under the callsigns of the radiosonde and of your station, also before the launch.'
    : !call ? 'Enter the callsign of your receiving station.' : !ready ? 'This is not a valid callsign.'
    : simulated ? 'Simulated flights are not uploaded.' : problem || (port === 'open' && shown && waits) || (sent ? `${grouped(sent)} ${sent === 1 ? 'position' : 'positions'} uploaded, one every 10 s.` : 'The upload starts with the first position that your receiver decodes. Opened sessions and files are not uploaded.'));
  $('hub-map').hidden = !last;
  if (last) $('hub-map').href = `https://amateur.sondehub.org/${encodeURIComponent(last)}`;
}
function drawData() {
  drawUpload();
  const any = !!shown;
  root.querySelectorAll('[data-save]').forEach(b => { b.disabled = !any || (b.dataset.save === 'kml' ? shown.phases().release === null : ['bufr', 'spc'].includes(b.dataset.save) && !profiled()); });
  $('clear').disabled = !any || simulated;
  $('copy').checked = wanted; $('copy').disabled = simulated;
  $('code').hidden = $('copy-link').hidden = !backup.code;
  if (session.code) note(`Session ${spaced(session.code)} is open. ${watching() ? 'New frames appear automatically.' : 'No frames have been added recently.'}`);
  if (backup.code) write($('code'), spaced(backup.code));
  write($('copy-text'), !wanted ? 'Off. The received frames exist only in this browser tab and are lost when it is closed.'
    : simulated ? 'Simulated flights are not stored.'
    : backup.code ? `${backup.problem || (backup.saved ? `${grouped(backup.saved)} frames stored on the server.` : 'The first frames are being transferred.')} Enter this code on another device to follow the flight live, or later to open the recording.`
    : backup.problem || (asks() ? 'Verification required. The session starts when you enter the characters. Frames received before that are included.' : 'All frames received by this browser are stored on the server under a session code, including the callsign and the position. Anyone who has the code can follow the flight live and open the recording. The session starts with the first frame.'));
}
addEventListener('beforeunload', e => { if (unsaved > 30 && !backup.code) e.preventDefault(); });
addEventListener('pagehide', () => backup.hurry());

/* ── The simulated flight ───────────────────────────────────────────────────────────────────── */
// A real flight from the archive of SondeHub, flown again by the firmware in a simulator. The file keeps the frames as
// columns of bytes, each the difference to the frame before, because that compresses best
const ROW = DATA - 2 + 8;            // the frame without its checksum, time in ms, signal, corrected bytes, offset
async function loadFlight() {
  const r = await fetch(new URL('../demo/sounding.bin.gz', import.meta.url));
  if (!r.ok) throw new Error(`error ${r.status}`);
  const all = new Uint8Array(await r.arrayBuffer()), n = all.length / ROW, frames = [];
  const row = new Uint8Array(ROW), v = new DataView(row.buffer), start = Date.UTC(2026, 11, 24, 10, 38, 32);
  for (let i = 0; i < n; i++) {
    for (let k = 0; k < ROW; k++) row[k] += all[k * n + i];
    const data = new Uint8Array(DATA), sum = (data.set(row.subarray(0, DATA - 2)), crc16(data.subarray(0, DATA - 2)));
    data[DATA - 2] = sum & 255; data[DATA - 1] = sum >> 8;
    frames.push({ id: idOf(data), time: v.getUint32(DATA - 2, true) / 1000, at: start + v.getUint32(DATA - 2, true), data, snr: row[DATA + 2] / 4, wrong: row[DATA + 3], offset: v.getInt16(DATA + 4, true) });
  }
  return frames;
}
let demo = null;
const player = new Player($('player'), { show: play, leave: leaveFlight, pace: time => demo.release && time < demo.release - 20 ? 10 : 60 });
async function startFlight() {
  if (unsaved > 30 && !backup.code) return ask('Discard the received data?', 'The sounding has not been exported or backed up. The simulated flight replaces it.', () => { unsaved = 0; startFlight(); });
  if (stick) await stick.close();
  $('play').disabled = true;
  try { demo = { frames: await loadFlight(), n: 0 }; } catch (e) { note(`Simulated flight not available: ${e.message}`); openTab('data'); return; } finally { $('play').disabled = false; }
  backup.end(); clear();
  const flight = new Flight(0);
  demo.frames.forEach(f => flight.add(f));
  demo.release = demo.frames[flight.phases().release ?? 0].time;
  simulated = true;
  let z = 0;
  player.start(flight.points.filter((x, i) => i % 5 === 0 || i === flight.points.length - 1).map(x => [(x.at - demo.frames[0].at) / 1000 + demo.frames[0].time, z = x.z ?? z]));
  hero.scrollIntoView({ block: 'nearest', behavior: calm.matches ? 'auto' : 'smooth' });
}
function play(time, back) {
  if (back) { clear(); demo.n = 0; }
  while (demo.n < demo.frames.length && demo.frames[demo.n].time <= time) receive(demo.frames[demo.n++]);
  if (!shown) receive(demo.frames[demo.n++]);
}
function leaveFlight() { if (!simulated) return; player.stop(); simulated = false; demo = null; clear(); soon(); }

const ask = (title, html, onConfirm, confirmText = 'Continue') => showAdvisory({ icon: 'triangle-alert', title, html, confirmText, onConfirm });

/* ── Everything together ────────────────────────────────────────────────────────────────────── */
let due = 0, tab = 'now', way = 'up', diagramsAt = 0, diagramsOf = '';
function soon() { due ||= requestAnimationFrame(refresh); }

function drawDiagrams() {            // the whole ascent is worked out again every time, so not with every frame
  const now = performance.now(), key = `${shown?.id} ${shown?.changed} ${way} ${tab} ${string}`;
  if (key === diagramsOf || now < diagramsAt || tab !== 'now' && tab !== 'profile') return;
  diagramsOf = key;
  const { top, landed } = shown?.phases() ?? {}, up = shown?.levels() ?? [], down = tab === 'profile' && way === 'down' || top !== null && landed === null ? shown?.levels(true) ?? [] : [];
  current = !live() || landed !== null ? null : (top === null ? up : down).at(-1)?.wind ?? null;
  if (tab === 'now') { about = up.length ? indices(up, shown.phases().seen) : null; skewT.set(up, about); hodograph.set(up, about, shown?.phases().seen); drawAnalysis(); }
  else { const levels = way === 'up' ? up : down; columns.forEach(c => c.set(levels)); drawString(); }
  diagramsAt = now + Math.max(900, 15 * (performance.now() - now));
}
function drawString() {
  const s = shown?.suspension, release = shown?.phases().release ?? null;
  write($('string-text'), 'The radiosonde moves with the balloon, which follows a change of the wind with a delay, and swings under it. A Kalman smoother separates the wind from this motion and assigns it to the altitude of the balloon. '
    + (!s || release === null ? '' : s.entered ? `In use: ${unit(s.length, 0, 'm')}, as entered. An empty field determines the length from the swinging.` : s.known ? `Length determined from the swinging of this flight: ${unit(s.length, 0, 'm')} (period ${unit(s.period, 1, 's')}).` : `Length not determined yet, 30${SPACE}m assumed. The period of the swinging can be measured above an altitude of about 12${SPACE}km.`));
}

function refresh() {
  due = 0;
  if (root.classList.contains('hidden')) return;
  root.classList.toggle('has-ozone', !!shown?.points.some(x => x.d.ozone)); root.classList.toggle('stale', port === 'lost' || lost());
  lendCaptcha(); drawDiagrams(); drawHero();
  for (const [el, read] of cells) write(el, read());
  if (tab === 'map') { drawMap(); SYSTEMS.forEach(draw => draw()); }
  if (tab === 'sonde') drawSonde();
  if (tab === 'data') drawData();
  const on = !!stick;
  for (const b of root.querySelectorAll('[data-do="connect"]')) { b.disabled = !possible || port === 'opening'; write(b.lastElementChild, on ? 'Disconnect' : b.id ? 'Connect receiver' : 'Connect'); b.classList.toggle('btn-slate', on && !b.id); b.classList.toggle('btn-green', !on && !b.id); }
  if (spectrumAt && Date.now() - spectrumAt > 5000 && !on) { spectrumAt = 0; $('fall-note').hidden = false; }
}

function openTab(name, focus) {
  tab = name; diagramsOf = '';  diagramsAt = 0;
  for (const b of root.querySelectorAll('[role="tab"]')) { const on = b.dataset.tab === name; b.setAttribute('aria-selected', on); b.tabIndex = on ? 0 : -1; if (on && focus) b.focus(); if (on) b.scrollIntoView({ block: 'nearest', inline: 'center' }); }
  for (const p of root.querySelectorAll('[role="tabpanel"]')) p.hidden = p.id !== `sd-${name}-panel`;
  if (name === 'map') track.open().then(drawMap).catch(() => write($('map-note'), 'The map could not be loaded'));
  if (scrollY > 120) scrollTo(0, 0);
  refresh();
}

function drop() { backup.hurry(); backup.end(); clear(); note(''); }      // the next flight gets a backup of its own
const ACTIONS = {
  connect, play: startFlight, continue: resume, guide: () => openGuide('receiver'), 'no-copy': () => keepCopy(false, true), open: () => $('file').click(),
  join: () => { openTab('data'); $('code-input').focus(); },
  share: async b => { const text = `${location.origin}${location.pathname}#sounding/${backup.code}`; try { await navigator.clipboard.writeText(text); write(b.lastChild, 'Link copied'); setTimeout(() => write(b.lastChild, 'Copy link'), 2500); } catch { prompt('Address of the session', text); } },
  clear: () => unsaved > 30 && !backup.code ? ask('Clear all data?', 'The sounding has not been exported or backed up and will be lost.', drop, 'Clear') : drop(),
};
const press = b => b.parentElement.querySelectorAll('button').forEach(x => x.setAttribute('aria-pressed', x === b));
root.addEventListener('click', e => {
  const b = e.target.closest('button');
  if (!b) return;
  if (b.dataset.tab) openTab(b.dataset.tab);
  else if (b.dataset.do) ACTIONS[b.dataset.do](b);
  else if (b.dataset.save) save(b.dataset.save);
  else if (b.dataset.span) { showLast(+b.dataset.span, 'sounding'); press(b); }
  else if (b.dataset.way) { way = b.dataset.way; diagramsAt = 0; press(b); soon(); }
});
$('tabs').addEventListener('keydown', e => {
  const names = [...root.querySelectorAll('[role="tab"]')].map(b => b.dataset.tab), i = names.indexOf(tab), to = { ArrowRight: i + 1, ArrowLeft: i - 1, Home: 0, End: names.length - 1 }[e.key];
  if (to === undefined) return;
  e.preventDefault(); openTab(names[(to + names.length) % names.length], true);
});
$('choice').addEventListener('change', e => { chosen = true; track.fresh = true; show(flights.get(+e.target.value)); });
$('file').addEventListener('change', async e => { const [file] = e.target.files; e.target.value = ''; if (!file) return; if (open_(await file.text()) && tab === 'data') openTab('now'); });
$('by-code').addEventListener('submit', async e => { e.preventDefault(); if ($('code-input').value.trim() && await openSession($('code-input').value)) openTab('now'); });
$('copy').addEventListener('change', e => keepCopy(e.target.checked, true));
document.addEventListener('verified', () => { if (wanted) keepCopy(true); });
document.addEventListener('page', e => { if (e.detail !== 'sounding') lendCaptcha(false); });

const number = (field, low, high, before) => { const v = parseFloat(field.value); return Number.isFinite(v) && v >= low && v <= high ? v : (field.value = before, before); };
$('frequency').value = radio.frequency.toFixed(3); $('ppm').value = radio.ppm; $('gain').value = radio.gain ?? '';
$('frequency').addEventListener('change', e => tune({ frequency: number(e.target, 24, 1766, radio.frequency) }));
$('ppm').addEventListener('change', e => tune({ ppm: Math.round(number(e.target, -200, 200, radio.ppm)) }));
$('gain').addEventListener('change', e => tune({ gain: e.target.value === '' ? null : +e.target.value }));
$('string').addEventListener('change', e => { string = e.target.value === '' ? null : number(e.target, 1, 200, ''); if (string === '') string = null; for (const f of flights.values()) f.string = string; diagramsAt = 0; soon(); });
$('bias').addEventListener('change', e => stick?.set({ bias: e.target.checked }));
new MutationObserver(soon).observe(document.documentElement, { attributeFilter: ['data-theme'] });
setInterval(() => { if (live() || port !== 'closed' || session.code) soon(); }, 1000);
drawScale();

// Called whenever the page opens. The model comes last: the page works without it
export function open() {
  refresh();
  const code = shaped(location.hash.split('/')[1] ?? '');
  if (code && code !== session.code && code !== backup.code) openSession(code).then(good => { if (good) openTab('now'); });
  if (viewAsked) return;
  viewAsked = true;
  import('./sonde-view.js').then(m => { view = new m.SondeView($('stage'), $('sky')); hero.classList.add('ready'); soon(); }).catch(e => console.warn('3D is not available:', e.message));
}
