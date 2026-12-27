// The page a phone opens when it is held to a sonde with an RSM4x4 (NFC). What it shows came in the address, see
// nfcRefresh() in the firmware. Only the build with its message for the finder comes from the server, by its id.
// It is meant for two people: the owner before a launch, and whoever finds the sonde.
// The frames of the NFW Sounding Protocol carry the same data, so Sounding uses parts of this page.
import { createMap, dot } from './map.js';

const $ = id => document.getElementById(id);
const make = (tag, props = {}, ...children) => { const el = Object.assign(document.createElement(tag), props); el.append(...children); return el; };
const icon = name => { const s = document.createElementNS('http://www.w3.org/2000/svg', 'svg'), u = document.createElementNS(s.namespaceURI, 'use'); s.setAttribute('class', 'ico'); s.setAttribute('aria-hidden', 'true'); u.setAttribute('href', '#i-' + name); s.append(u); return s; };
const root = $('app-sonde');

/* ── The data ───────────────────────────────────────────────────────────────────────────────── */
const STATES = ['boom', 'check', 'rpm411', 'battery', 'ozone', 'settings', 'saved', 'jammed', 'flew', 'burst', 'landed', 'station', 'fox', 'silent', 'measured', 'private'];
const SETTINGS = ['boomOn', 'humidityOn', 'temperatureCheck', 'humidityCheck', 'temperatureCalibration', 'cleaning', 'dryPoint', 'solar', 'lag', 'boardHeating', 'humidityHeating', 'heatersSaving',
  'boomSaving', 'recorder', 'privateLanding', 'landedSaving', 'leds', 'gpsFirst', 'spoofing', 'autoReset'];
const switches = (names, bits) => Object.fromEntries(names.map((name, i) => [name, !!(bits >>> i & 1)]));

// The data in the address -> what the sonde said. null = that was not a sonde, or a newer one
function fromAddress(text) {
  try { return decode(Uint8Array.from(atob(text.replace(/-/g, '+').replace(/_/g, '/')), c => c.charCodeAt(0))); } catch { return null; }
}
export function decode(bytes) {
  if (bytes.length < 67 || bytes[0] !== 1) return null;
  const v = new DataView(bytes.buffer, bytes.byteOffset), u16 = i => v.getUint16(i, true), i16 = i => v.getInt16(i, true), i32 = i => v.getInt32(i, true), i8 = i => v.getInt8(i), u24 = i => bytes[i] | bytes[i + 1] << 8 | bytes[i + 2] << 16;
  const d = { version: bytes[1], state: switches(STATES, u16(2)), stage: bytes[4], minutes: u16(5), battery: u16(7) / 1000,
    air: i16(9) === 0x7FFF ? null : i16(9) / 10, humidity: bytes[11] === 255 ? null : bytes[11] / 2, pressure: u16(12) ? u16(12) / 10 : null,
    place: i32(14) || i32(18) ? [i32(14) / 1e5, i32(18) / 1e5] : null, altitude: u24(22) << 8 >> 8, satellites: bytes[25], highest: u16(26),
    on: switches(SETTINGS, i32(28)), calibration: bytes[32] & 3, pressureMode: bytes[32] >> 2 & 3, gps: bytes[32] >> 4 & 3, button: bytes[32] >> 6, port: bytes[33], horusId: u16(34),
    dop: bytes[36] / 10, systems: [...bytes.subarray(37, 41)], inside: i8(41), sensor: i16(42) === 0x7FFF ? null : i16(42), heater: bytes[44], module: i8(45) === 127 ? null : i8(45),
    flight: u16(46), landed: u16(48) === 0xFFFF ? null : u16(48), speed: u16(50), climb: bytes[52], fall: bytes[53], coldest: i8(54),
    ozone: u16(55) === 0xFFFF ? null : { pressure: u16(55) / 100, current: u16(57) / 1000, pump: i8(59), battery: bytes[60] / 10 }, modes: [] };
  let at = 62;
  for (let i = 0; i < bytes[61]; i++) {
    const count = bytes[at + 1], mhz = [], kind = bytes[at] & 15, power = bytes[at] >> 4;
    at += 2;
    for (let f = 0; f < Math.min(count, 4); f++, at += 3) mhz.push(u24(at) / 1e4);
    if (at + 4 > bytes.length) return null;
    d.modes.push({ kind, power, count, mhz, seconds: u16(at), sent: u16(at + 2) === 0xFFFF ? null : u16(at + 2) });
    at += 4;
  }
  const texts = new TextDecoder().decode(bytes.subarray(at)).split('\0');
  if (texts.length < 6) return null;
  [d.horusCall, d.call, d.aprsCall, d.boom, d.build] = texts;
  return d;
}

/* ── Words ──────────────────────────────────────────────────────────────────────────────────── */
const DASH = '–', SPACE = '\u00A0', BUILD = /^[\w-]{12}$/, NOBODY = /^(N0CALL|4FSKTEST)/i;     // the callsigns of a new configuration
const MODES = ['Pip', 'Horus V3', 'Horus V2', 'APRS', 'RTTY', 'Morse', 'Fox hunt', 'NFW Sounding Protocol'];
const COLOR = ['yellow', 'blue', 'green', 'orange', 'violet', 'aqua', 'blue', 'magenta'];       // of the modes, as in the schedule
const POWER = ['0.8', '1.6', '3', '6', '12', '25', '50', '100'];
const decimal = (x, digits) => x.toFixed(digits).replace('-', '−');
const grouped = x => String(Math.round(x)).replace(/\B(?=(\d{3})+$)/g, SPACE).replace('-', '−');
const unit = (x, digits, name) => (digits ? decimal(x, digits) : grouped(x)) + SPACE + name;
const lasted = m => (m < 60 ? `${m} min` : m < 2880 ? `${Math.floor(m / 60)} h ${m % 60} min` : `${Math.floor(m / 1440)} days`).replace(/ /g, SPACE);
const every = s => s === 0 ? 'continuous' : `interval ${s < 120 || s % 60 ? unit(s, 0, 's') : unit(s / 60, 0, 'min')}`;
const listed = a => a.length > 1 ? `${a.slice(0, -1).join(', ')} and ${a.at(-1)}` : a.join('');
const ago = m => m < 1 ? 'just now' : `${lasted(m)} ago`;

// Every mode has a callsign of its own, by the number of the mode. Horus V2 has a number instead, Pip nothing.
// The one of the NFW Sounding Protocol is not in the data of the sonde: soundingCall comes from the build or from the frames
const callsOf = d => ({ 1: d.horusCall, 3: d.aprsCall, 4: d.call, 5: d.call, 7: d.soundingCall });
const base = call => call.split(/[-/ ]/)[0].toUpperCase();
// The callsigns the sonde transmits with, each of them once: SP0NFW and SP0NFW-11 are the same station
function names(d) {
  const calls = callsOf(d), all = [...new Set([7, 3, 1, 4, 5].filter(kind => d.modes.some(m => m.kind === kind)).map(kind => calls[kind]).filter(c => c && !NOBODY.test(c)))];
  return [...new Set(all.map(c => all.some(o => o !== c && base(o) === base(c)) ? base(c) : c))];
}
// The callsign of a radio amateur among them, also of a mode that is switched off
const ownerOf = d => [d.aprsCall, d.call, d.soundingCall, d.horusCall].map(c => base(c ?? '')).find(c => /^[A-Z0-9]{1,3}\d[A-Z]{1,4}$/.test(c) && !NOBODY.test(c));

// The settings of the build are on the server. They are not valid any more once others are saved in the sonde
async function soundingCall(d) {
  if (d.state.saved || !BUILD.test(d.build) || !d.modes.some(m => m.kind === 7)) return '';
  const r = await fetch(`/api/job/${d.build}/config`);
  return r.ok ? window.parseSettingsText(await r.text()).soundingCallsign ?? '' : '';
}

// What the sonde is doing: title, text, colour
function doing(d) {
  const { state, stage } = d, faults = faultsOf(d);
  if (state.landed) return ['Landed', `Landing detected ${ago(d.landed ?? 0)}.${d.highest > 300 ? ` Maximum altitude ${unit(d.highest, 0, 'm')}.` : ''}`, 'good'];
  if (state.flew) return [state.burst ? 'Descent' : 'Ascent', state.burst ? 'The landing is detected about two minutes after touchdown.' : 'A launch has been detected.', 'wait'];
  if (stage < 0x04) return ['Start-up', 'The start-up takes a few minutes. Read the radiosonde again afterwards.', 'wait'];
  if (stage >= 0x10 && stage < 0x30) return ['Ground check in progress', 'Duration: a few minutes. The humidity sensor is heated to more than 100 °C, do not touch the end of the sensor boom.', 'wait'];
  if (faults.length) return [faults.length === 1 ? 'Fault detected' : `${faults.length} faults detected`, faults.length === 1 ? faults[0][1] : 'See the list below.', 'bad'];
  if (state.fox) return ['Fox hunt transmitter', 'This radiosonde is the hidden transmitter of a fox hunt.', 'good'];
  if (state.station) return ['Weather station', 'Stationary operation with regular weather reports by radio.', 'good'];
  if (d.gps && d.satellites < 4) return ['Acquiring position', 'All other checks passed. The radiosonde needs an unobstructed view of the sky.', 'wait'];
  if (isHot(d.sensor, d.air)) return ['Humidity sensor cooling', `The sensor is cooling down after the check. Sensor temperature: ${unit(d.sensor, 0, '°C')}.`, 'wait'];
  return ['Ready for launch', d.gps ? `All checks passed, ${d.satellites} satellites in use.` : 'All checks passed.', 'good'];
}

// After the check at start-up the humidity sensor needs a while to cool down
export const isHot = (sensor, air) => sensor !== null && sensor > Math.max(45, (air ?? 25) + 20);

export function faultsOf({ state, battery }) {
  return [
    state.boom && ['Sensor boom', 'No signal from the sensor boom. Check that it is fully seated in its connector.'],
    state.check && ['Sensor check', 'The sensor check at start-up failed. Switch the radiosonde off and on again to repeat it.'],
    state.rpm411 && ['Pressure sensor RPM411', 'No response from the pressure sensor RPM411. Check its connector.'],
    state.battery && ['Battery', `Battery voltage ${unit(battery, 2, 'V')}. Replace the cells before the next flight.`],
    state.ozone && ['Ozone instrument', 'The ozone instrument reports a fault.'],
    state.settings && ['Settings', 'The stored settings are corrupted. The radiosonde uses the settings of its firmware build. Save them again in Ground Control.'],
    state.jammed && ['GNSS position', 'Interference or an implausible position. The position may be wrong.'],
  ].filter(Boolean);
}

// For the finder, in the language of the phone: title, text, owner, callsign
const FINDER = {
  en: ['What is this?', 'A radiosonde, an instrument that measures the atmosphere while a balloon carries it. It is not dangerous: it contains a circuit board, two AA batteries and a low-power radio transmitter. If you have found it, please return it to the owner.', 'Message from the owner', 'The owner’s radio callsign'],
  pl: ['Co to jest?', 'Radiosonda, czyli przyrząd, który mierzy parametry atmosfery podczas lotu pod balonem. Nie jest niebezpieczna: zawiera płytkę z elektroniką, dwie baterie AA i nadajnik radiowy małej mocy. Jeśli została znaleziona, prosimy o zwrot właścicielowi.', 'Wiadomość od właściciela', 'Znak radiowy właściciela'],
  de: ['Was ist das?', 'Eine Radiosonde, ein Messgerät, das an einem Ballon die Atmosphäre misst. Sie ist ungefährlich und enthält eine Platine, zwei AA-Batterien und einen Funksender kleiner Leistung. Falls Sie sie gefunden haben, geben Sie sie bitte dem Besitzer zurück.', 'Nachricht vom Besitzer', 'Rufzeichen des Besitzers'],
  cs: ['Co to je?', 'Radiosonda, přístroj, který pod balonem měří vlastnosti atmosféry. Není nebezpečná: obsahuje desku s elektronikou, dvě baterie AA a rádiový vysílač malého výkonu. Pokud jste ji našli, vraťte ji prosím majiteli.', 'Vzkaz od majitele', 'Volací značka majitele'],
};

/* ── The page ───────────────────────────────────────────────────────────────────────────────── */
const row = ([name, value]) => make('div', {}, make('dt', { textContent: name }), make('dd', {}, value));
export const facts = (rows, more = '') => make('dl', { className: ('so-facts ' + more).trim() }, ...rows.filter(Boolean).map(row));
// Temperatures of the parts of the sonde on one scale: [name, °C or null, explanation]
export function thermometer(rows) {
  const known = rows.filter(r => r && r[1] !== null && r[1] !== undefined), all = known.map(r => r[1]);
  const low = Math.min(-20, ...all.map(t => 20 * Math.floor((t - 4) / 20))), high = Math.max(40, ...all.map(t => 20 * Math.ceil((t + 4) / 20))), step = high - low > 160 ? 40 : 20;
  const X = t => `${100 * (t - low) / (high - low)}%`, ticks = [];
  for (let t = Math.ceil(low / step) * step; t <= high; t += step) ticks.push(t);
  const el = make('div', { className: 'so-thermo' }, ...known.map(([name, t]) => {
    const dot = make('i'), from = Math.min(0, t), bar = make('u');
    dot.style.left = X(t); bar.style.left = X(from); bar.style.width = `${100 * Math.abs(t) / (high - low)}%`;
    return make('div', {}, make('span', { textContent: name }), make('p', {}, ...ticks.map(k => { const s = make('s', { className: k ? '' : 'zero' }); s.style.left = X(k); return s; }), bar, dot), make('b', { textContent: unit(t, 1, '°C') }));
  }), make('div', { className: 'scale', ariaHidden: 'true' }, make('span'), make('p', {}, ...ticks.map(k => { const s = make('small', { textContent: String(k).replace('-', '−') }); s.style.left = X(k); return s; })), make('b')));
  return el;
}
const card = (title, ...content) => make('section', { className: 'card' }, make('header', {}, make('h2', { textContent: title })), ...content);
const tile = (name, value, unit) => make('div', { className: 'gc-tile' }, make('span', { textContent: name }), make('p', {}, make('b', { textContent: value }), ...(value !== DASH && unit ? [make('i', { textContent: unit })] : [])));
const line = (title, text) => make('div', { className: 'so-fault' }, icon('triangle-alert'), make('div', {}, make('b', { textContent: title }), make('span', { textContent: text })));
const link = (text, href) => make('a', { textContent: text, href, target: '_blank', rel: 'noopener' });
const yesNo = on => on ? 'On' : 'Off';

function finder(d) {
  const language = Object.keys(FINDER).find(l => navigator.language?.toLowerCase().startsWith(l)) || 'en', [title, text, message, callsign] = FINDER[language];
  const el = card(title, make('p', { textContent: text }));
  el.lang = language;
  el.classList.add('so-finder');
  el.message = said => said && el.querySelector('p').after(make('h3', { textContent: message }), make('p', { className: 'so-message', textContent: said }));
  const owner = make('div');
  el.append(owner);
  el.owner = call => call && owner.replaceChildren(make('h3', { textContent: callsign }), make('p', { className: 'so-message' }, link(call, 'https://www.qrz.com/db/' + encodeURIComponent(call))));
  el.owner(ownerOf(d));
  return el;
}

function flight(d, at) {
  if (!d.state.flew) return [];
  const clock = new Date(at - (d.landed ?? 0) * 60000).toLocaleTimeString([], { hour: '2-digit', minute: '2-digit' });
  return [card('Flight', facts([
    d.landed !== null && ['Landed', d.landed < 1440 ? `${clock} (${ago(d.landed)})` : ago(d.landed)],
    d.flight > 0 && ['Flight time', `about ${lasted(d.flight)}`],
    ['Maximum altitude', unit(d.highest, 0, 'm')],
    d.climb > 0 && ['Maximum ascent rate', unit(d.climb, 0, 'm/s')],
    d.fall > 0 && ['Maximum descent rate', unit(d.fall, 0, 'm/s')],
    d.speed > 0 && ['Maximum ground speed', unit(d.speed, 0, 'km/h')],
    d.on.boomOn && !d.state.boom && ['Minimum air temperature', unit(d.coldest, 0, '°C')],
  ]))];
}

// Magnus formula over water
function dewPoint(t, rh) {
  const g = Math.log(rh / 100) + 17.62 * t / (243.12 + t);
  return 243.12 * g / (17.62 - g);
}
function readings(d) {
  return card('Temperatures', thermometer([['Air', d.air], ['Humidity sensor', d.sensor], ['Circuit board', d.inside], ['Pressure sensor', d.module]]), facts([
    d.air !== null && d.humidity >= 1 && ['Dew point', unit(dewPoint(d.air, d.humidity), 1, '°C')],
    d.sensor !== null && ['Humidity sensor heating', d.heater ? `${d.heater}${SPACE}%` : 'Off'],
  ]));
}
function ozone(d) {
  if (!d.ozone) return [];
  const { pressure, current, pump, battery } = d.ozone;
  return [card('Ozone instrument', facts([
    ['Ozone partial pressure', unit(pressure, 2, 'mPa') + (d.pressure ? ` (${unit(pressure * 10000 / d.pressure, 0, 'ppb')})` : '')],
    ['Cell current', unit(current, 3, 'µA')], ['Pump temperature', unit(pump, 0, '°C')], ['Battery voltage', unit(battery, 1, 'V')],
  ]))];
}

export function transmissions(d) {
  if (d.state.silent) return card('Transmission', make('p', { className: 'gc-none', textContent: 'Transmitter disabled in the settings.' }));
  if (!d.modes.length) return card('Transmission', make('p', { className: 'gc-none', textContent: 'No radio mode enabled.' }));
  const CALL = { ...callsOf(d), 2: `ID ${d.horusId}` };
  return card('Transmission', make('ul', { className: 'so-modes' }, ...d.modes.map(m => {
    const where = `${listed([...m.mhz.map(f => f.toFixed(3)), ...(m.count > 4 ? [`${m.count - 4} more`] : [])])}${SPACE}MHz`, dot = make('i');
    dot.style.background = `var(--viz-${COLOR[m.kind] ?? 'blue'})`;
    const how = [CALL[m.kind], unit(+POWER[m.power], POWER[m.power].includes('.') ? 1 : 0, 'mW'), m.kind !== 6 && every(m.seconds), m.sent !== null && (m.sent ? `${grouped(m.sent)} ${m.sent === 1 ? 'packet' : 'packets'} so far` : 'no packets yet')].filter(Boolean).join(', ');
    return make('li', {}, dot, make('b', { textContent: MODES[m.kind] ?? 'Unknown' }), make('strong', { textContent: where }), make('span', { textContent: how }));
  })), ...(d.state.private ? [make('p', { className: 'gc-note', textContent: 'Private landing is active: the private frequencies are in use.' })] : []));
}

export function settings(d) {
  const { on } = d, factory = d.calibration === 2;
  const checks = factory ? [on.temperatureCheck && 'temperature', on.humidityOn && on.humidityCheck && 'humidity'] : [on.temperatureCalibration && 'temperature', on.humidityOn && on.cleaning && 'sensor cleaning', on.humidityOn && on.dryPoint && 'zero humidity'];
  const choice = (name, is) => make('li', { className: is ? 'on' : '' }, make('i', {}, icon(is ? 'check' : 'x')), make('span', { textContent: name }), make('b', { textContent: yesNo(is) }));
  return card('Settings', make('p', { className: 'gc-none', textContent: d.state.saved ? 'Changed in Ground Control after compilation.' : 'As compiled in the Firmware Builder.' }), facts([
    ['Sensor boom', on.boomOn ? on.humidityOn ? 'Temperature and humidity' : 'Temperature only' : 'Not used'],
    on.boomOn && ['Calibration', factory ? d.boom ? `Factory, boom ${d.boom}` : 'Factory' : 'NFW'],
    on.boomOn && ['Start-up checks', checks.filter(Boolean).join(', ').replace(/^./, c => c.toUpperCase()) || 'Off'],
    ['Pressure', ['Off', 'RPM411 module', 'Derived from the altitude'][d.pressureMode] ?? DASH],
    ['GPS', ['Off', 'Continuous, full power', 'Adaptive power saving'][d.gps] ?? DASH],
    ['Cable port', { 0: 'Off', 1: 'Log and Ground Control', 3: 'Ozone instrument', 4: 'Value list' }[d.port] ?? DASH],
    ['Button', ['Off', 'Hold to switch off', 'Menu'][d.button] ?? DASH],
  ], 'words'), make('ul', { className: 'so-switches' }, ...[
    on.boomOn && ['Solar radiation correction', on.solar], on.boomOn && on.humidityOn && ['Humidity lag correction', on.lag], on.boomOn && on.humidityOn && ['Humidity sensor heating', on.humidityHeating], ['Reference area heating', on.boardHeating],
    ['Data recorder', on.recorder], ['Power saving after landing', on.landedSaving], ['Private landing', on.privateLanding], ['LEDs', on.leds],
  ].filter(Boolean).map(c => choice(...c))));
}

// The build the sonde was flashed with. The server keeps all of them
const DATE = { day: 'numeric', month: 'long', year: 'numeric', hour: '2-digit', minute: '2-digit' };
export function build(d, found) {
  if (!BUILD.test(d.build)) return [];
  const el = card('Build', make('p', { className: 'gc-none', textContent: 'Loading...' })), id = d.build;
  const say = (...content) => el.replaceChildren(el.firstChild, ...content);
  (async () => {
    const r = await fetch('/api/job/' + id), b = r.ok ? await r.json() : null;
    if (!b || b.status !== 'done') { say(make('p', { className: 'gc-none', textContent: 'Build not found on this server. It may have been compiled elsewhere.' }), facts([['Build ID', id]], 'words')); return; }
    found.message(b.message);
    const open = make('button', { className: 'btn btn-green', type: 'button', textContent: 'Open in the Firmware Builder' }), note = make('p', { className: 'gc-note', hidden: true });
    open.addEventListener('click', () => window.loadBuildSettings(id, b.message).catch(e => { note.hidden = false; note.textContent = e.message; }));
    const file = (text, what) => make('a', { className: 'btn btn-slate', textContent: text, href: `/api/job/${id}/${what}`, download: '' });
    say(facts([['Compiled', new Date(b.created).toLocaleString([], DATE)], ['Board', b.platform], b.serial && ['Sensor boom', b.serial], ['Build ID', id]], 'words'),
      ...(d.state.saved ? [make('p', { className: 'gc-note', textContent: 'Some settings were changed in Ground Control after compilation. The settings in use are listed under “Settings”.' })] : []),
      make('div', { className: 'so-buttons' }, open, file('Download firmware', 'download'), file('Download settings', 'config')), note);
  })().catch(() => say(make('p', { className: 'gc-none', textContent: 'Server not reachable.' }), facts([['Build ID', id]], 'words')));
  return [el];
}

let map = null;
function position(d) {
  if (!d.place) return card('Position', make('p', { className: 'gc-none', textContent: d.gps ? 'No position yet.' : 'GPS disabled.' }));
  const systems = ['GPS', 'Galileo', 'BeiDou', 'GLONASS'].map((name, i) => d.systems[i] && `${d.systems[i]} ${name}`).filter(Boolean), satellites = d.satellites + (systems.length ? ` (${systems.join(', ')})` : '');
  const [lat, lon] = d.place, text = `${lat.toFixed(5)}, ${lon.toFixed(5)}`, box = make('div', { id: 'so-map' });
  const el = card('Position', box, facts([['Coordinates', link(text.replace(/-/g, '−'), `https://www.openstreetmap.org/?mlat=${lat}&mlon=${lon}#map=16/${lat}/${lon}`)], ['Altitude (MSL)', unit(d.altitude, 0, 'm')],
    d.gps && ['Satellites used', satellites], d.gps && d.dop > 0 && ['PDOP', `${d.dop < 25.5 ? d.dop.toFixed(1) : 'above 25'} (${d.dop < 2 ? 'very good' : d.dop <= 5 ? 'good' : 'poor'})`]]));
  el.classList.add('so-place');
  drawMap(box, d.place).catch(() => box.remove());
  return el;
}
async function drawMap(box, place) {
  const next = await createMap(box, { zoomControl: false, dragging: false, touchZoom: false, scrollWheelZoom: false, doubleClickZoom: false, boxZoom: false, keyboard: false });   // the page scrolls with a finger, not the map
  if (!next) return;                                                 // the sonde was read again meanwhile
  map?.remove();
  map = next.setView(place, 14);
  dot(place).addTo(map);
}

function fill(data, at) {
  const d = fromAddress(data);
  if (!d) {
    root.replaceChildren(make('div', { className: 'so-head' }, make('h1', { textContent: 'Data not readable' }), make('p', { textContent: 'The data are incomplete, or the firmware is newer than this page. Read the radiosonde again.' })));
    return;
  }
  const [title, text, kind] = doing(d), faults = faultsOf(d), label = make('p', { className: 'so-name' });
  const say = () => { label.textContent = [...names(d), `RS41-NFW v${d.version}`].join(', '); };
  say();
  const vital = (name, value) => make('div', {}, make('dt', { textContent: name }), make('dd', { textContent: value }));
  const head = make('div', { className: 'so-head so-hero' }, label,
    make('h1', {}, make('i', { className: kind }, icon({ good: 'check', wait: 'ellipsis', bad: 'x' }[kind])), title), make('p', { textContent: text }),
    make('dl', {}, vital('Battery', unit(d.battery, 2, 'V')), ...(d.gps ? [vital('Satellites', String(d.satellites))] : []), vital('Operating time', lasted(d.minutes))));
  const tiles = make('div', { className: 'gc-tiles' },
    tile('Temperature', d.air === null ? DASH : decimal(d.air, 1), '°C'), tile('Humidity', d.humidity === null ? DASH : decimal(d.humidity, 0), '%'),
    tile(d.state.measured || d.pressure === null ? 'Pressure' : 'Pressure, derived', d.pressure === null ? DASH : decimal(d.pressure, 1), 'hPa'));
  const trouble = faults.length && !(faults.length === 1 && text === faults[0][1]) ? [card(d.state.landed ? 'Before the next flight' : 'Detected faults', ...faults.map(f => line(...f)))] : [];
  const found = finder(d), history = flight(d, at), radio = make('div', { className: 'so-radio' }, transmissions(d));
  root.replaceChildren(head, ...(d.state.landed ? [found, position(d), ...history, tiles, ...trouble] : [tiles, ...trouble, position(d), ...history]), readings(d), ...ozone(d), radio, settings(d), ...build(d, found), ...(d.state.landed ? [] : [found]),
    make('p', { className: 'so-foot', textContent: `Read at ${new Date(at).toLocaleTimeString([], { hour: '2-digit', minute: '2-digit' })}. Hold the phone to the radiosonde again to update. The data come directly from the radiosonde and stay on this phone. Only the build is requested from the server, and the map from OpenStreetMap.` }));
  soundingCall(d).then(call => {
    if (!call) return;
    d.soundingCall = call;
    say(); found.owner(ownerOf(d)); radio.replaceChildren(transmissions(d));
  }).catch(() => {});       // no connection: the page does without it
}

export function open() {
  let sonde = window.nfwSonde;
  try { sonde ??= JSON.parse(sessionStorage.getItem('nfwSonde')); } catch { /* nothing was kept */ }
  if (sonde) fill(sonde.data, sonde.at);
  else root.replaceChildren(make('div', { className: 'so-head' }, make('h1', { textContent: 'Reading a radiosonde with NFC' }), make('p', { textContent: 'Radiosondes with an RSM4x4 or RSM4x5 board show their status, measurements and settings on this page. Switch on NFC and hold the back of the phone against the lower end of the radiosonde.' })));
}
