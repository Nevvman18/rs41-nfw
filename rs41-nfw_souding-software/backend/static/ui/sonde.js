// The page a phone opens when it is held to a sonde with an RSM4x4 (NFC). What it shows came in the address, see
// nfcRefresh() in the firmware. Only the build with its message for the finder comes from the server, by its id.
// It is meant for two people: the owner before a launch, and whoever finds the sonde.

const $ = id => document.getElementById(id);
const make = (tag, props = {}, ...children) => { const el = Object.assign(document.createElement(tag), props); el.append(...children); return el; };
const icon = name => { const s = document.createElementNS('http://www.w3.org/2000/svg', 'svg'), u = document.createElementNS(s.namespaceURI, 'use'); s.setAttribute('class', 'ico'); s.setAttribute('aria-hidden', 'true'); u.setAttribute('href', '#i-' + name); s.append(u); return s; };
const root = $('app-sonde');

/* ── The data ───────────────────────────────────────────────────────────────────────────────── */
const STATES = ['boom', 'check', 'rpm411', 'battery', 'ozone', 'settings', 'saved', 'jammed', 'flew', 'burst', 'landed', 'station', 'fox', 'silent', 'measured', 'private'];
const SETTINGS = ['boomOn', 'humidityOn', 'temperatureCheck', 'humidityCheck', 'temperatureCalibration', 'cleaning', 'dryPoint', 'solar', 'lag', 'boardHeating', 'humidityHeating', 'heatersSaving',
  'boomSaving', 'recorder', 'privateLanding', 'landedSaving', 'leds', 'gpsFirst', 'spoofing', 'autoReset'];
const switches = (names, bits) => Object.fromEntries(names.map((name, i) => [name, !!(bits >>> i & 1)]));

// Text of the address -> what the sonde said. null = that was not a sonde, or a newer one
export function decode(address) {
  let bytes;
  try { bytes = Uint8Array.from(atob(address.replace(/-/g, '+').replace(/_/g, '/')), c => c.charCodeAt(0)); } catch { return null; }
  if (bytes.length < 67 || bytes[0] !== 1) return null;
  const v = new DataView(bytes.buffer), u16 = i => v.getUint16(i, true), i16 = i => v.getInt16(i, true), i32 = i => v.getInt32(i, true), i8 = i => v.getInt8(i), u24 = i => bytes[i] | bytes[i + 1] << 8 | bytes[i + 2] << 16;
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
const DASH = '–', SPACE = '\u00A0', NOBODY = /^N0CALL/i;
const MODES = ['Pip', 'Horus V3', 'Horus V2', 'APRS', 'RTTY', 'Morse', 'Fox hunt'];
const POWER = ['0.8', '1.6', '3', '6', '12', '25', '50', '100'];
const decimal = (x, digits) => x.toFixed(digits).replace('-', '−');
const grouped = x => String(Math.round(x)).replace(/\B(?=(\d{3})+$)/g, SPACE).replace('-', '−');
const unit = (x, digits, name) => (digits ? decimal(x, digits) : grouped(x)) + SPACE + name;
const lasted = m => (m < 60 ? `${m} min` : m < 2880 ? `${Math.floor(m / 60)} h ${m % 60} min` : `${Math.floor(m / 1440)} days`).replace(/ /g, SPACE);
const every = s => s === 0 ? 'without a pause' : `every ${s < 120 || s % 60 ? unit(s, 0, 's') : unit(s / 60, 0, 'min')}`;
const listed = a => a.length > 1 ? `${a.slice(0, -1).join(', ')} and ${a.at(-1)}` : a.join('');
const ago = m => m < 1 ? 'just now' : `${lasted(m)} ago`;

// What the sonde is doing: title, text, colour
function doing(d) {
  const { state, stage } = d, faults = faultsOf(d);
  if (state.landed) return ['Landed', `It came down ${ago(d.landed ?? 0)}${d.highest > 300 ? `, after a flight to ${unit(d.highest, 0, 'm')}` : ''}.`, 'good'];
  if (state.flew) return [state.burst ? 'Coming down' : 'In flight', state.burst ? 'On the ground already? The sonde needs about two minutes to notice.' : 'The sonde thinks it is on its way up.', 'wait'];
  if (stage < 0x04) return ['Starting up', 'It was only just switched on. Give it a few minutes, then hold your phone to it again.', 'wait'];
  if (stage >= 0x10 && stage < 0x30) return ['Checking the sensors', 'This takes a few minutes. The humidity sensor gets hot, so keep your fingers off the silver strip.', 'wait'];
  if (faults.length) return ['Not ready yet', faults.length === 1 ? faults[0][1] : 'A few things need a look before launch.', 'bad'];
  if (state.fox) return ['Fox hunt', 'You have found the fox! This sonde is the hidden transmitter.', 'good'];
  if (state.station) return ['Weather station', 'It stays in this place and reports the weather.', 'good'];
  if (d.gps && d.satellites < 4) return ['Waiting for GPS', 'Everything else is ready. Take the sonde outside, where it can see the sky.', 'wait'];
  return ['Ready to fly', d.gps ? `No problems found, and ${d.satellites} satellites in use.` : 'No problems found.', 'good'];
}

function faultsOf({ state, battery }) {
  return [
    state.boom && ['Sensor boom', 'There is no signal from the sensor boom. Check that its connector is pushed in all the way.'],
    state.check && ['Sensor check', 'The sensor check at start-up failed. Switch the sonde off and on again to repeat it.'],
    state.rpm411 && ['Pressure module', 'The RPM411 does not respond. Check that it is plugged in properly.'],
    state.battery && ['Battery', `The battery is down to ${unit(battery, 2, 'V')}. Put in fresh cells before the next flight.`],
    state.ozone && ['Ozone instrument', 'The ozone instrument reports a fault.'],
    state.settings && ['Settings', 'The saved settings could not be read, so the sonde uses those from the firmware. Save them again in Ground Control.'],
    state.jammed && ['GPS', 'Something is disturbing the GPS signal. The position may be wrong.'],
  ].filter(Boolean);
}

// For the finder, in the language of the phone: title, text, owner, callsign
const FINDER = {
  en: ['What is this?', 'A radiosonde: a small weather instrument that flies on a balloon. It is harmless. Inside there is only a circuit board, two AA batteries and a low-power radio transmitter. If you have found it, the owner would love to have it back.', 'Message from the owner', 'The owner’s radio callsign'],
  pl: ['Co to jest?', 'To radiosonda, czyli mały przyrząd meteorologiczny, który lata pod balonem. Jest całkowicie bezpieczna: w środku ma tylko płytkę z elektroniką, dwie baterie AA i nadajnik radiowy małej mocy. Jeśli to znalezisko, właściciel bardzo się ucieszy z jej zwrotu.', 'Wiadomość od właściciela', 'Znak radiowy właściciela'],
  de: ['Was ist das?', 'Eine Radiosonde: ein kleines Wettermessgerät, das an einem Ballon fliegt. Sie ist harmlos und enthält nur eine Platine, zwei AA-Batterien und einen schwachen Funksender. Falls Sie sie gefunden haben: Der Besitzer freut sich sehr, wenn er sie zurückbekommt.', 'Nachricht vom Besitzer', 'Rufzeichen des Besitzers'],
  cs: ['Co to je?', 'Radiosonda: malý meteorologický přístroj, který létá pod balonem. Je neškodná, uvnitř je jen deska s elektronikou, dvě baterie AA a slabý rádiový vysílač. Pokud jste ji našli, majitel bude moc rád, když ji dostane zpět.', 'Vzkaz od majitele', 'Volací značka majitele'],
};

/* ── The page ───────────────────────────────────────────────────────────────────────────────── */
const row = ([name, value]) => make('div', {}, make('dt', { textContent: name }), make('dd', {}, value));
const list = rows => make('dl', { className: 'gc-rows one' }, ...rows.filter(Boolean).map(row));
const card = (title, ...content) => make('section', { className: 'card' }, make('header', {}, make('h2', { textContent: title })), ...content);
const tile = (name, value, unit) => make('div', { className: 'gc-tile' }, make('span', { textContent: name }), make('p', {}, make('b', { textContent: value }), ...(value !== DASH && unit ? [make('i', { textContent: unit })] : [])));
const line = (title, text) => make('div', { className: 'so-mode' }, make('b', { textContent: title }), make('span', { textContent: text }));
const link = (text, href) => make('a', { textContent: text, href, target: '_blank', rel: 'noopener' });
const yesNo = on => on ? 'On' : 'Off';

function finder(d) {
  const language = Object.keys(FINDER).find(l => navigator.language?.toLowerCase().startsWith(l)) || 'en', [title, text, message, callsign] = FINDER[language];
  const call = [d.call, d.aprsCall.split('-')[0], d.horusCall].find(c => c && !NOBODY.test(c));
  const el = card(title, make('p', { textContent: text }));
  el.lang = language;
  el.classList.add('so-finder');
  el.message = said => said && el.querySelector('p').after(make('h3', { textContent: message }), make('p', { className: 'so-message', textContent: said }));
  if (call) el.append(make('h3', { textContent: callsign }), make('p', { className: 'so-message' }, link(call, 'https://www.qrz.com/db/' + encodeURIComponent(call.split(/[-/ ]/)[0]))));
  return el;
}

function flight(d, at) {
  if (!d.state.flew) return [];
  const clock = new Date(at - (d.landed ?? 0) * 60000).toLocaleTimeString([], { hour: '2-digit', minute: '2-digit' });
  return [card('Flight', list([
    d.landed !== null && ['Landed', d.landed < 1440 ? `${clock} (${ago(d.landed)})` : ago(d.landed)],
    d.flight > 0 && ['Time in the air', `about ${lasted(d.flight)}`],
    ['Highest point', unit(d.highest, 0, 'm')],
    d.climb > 0 && ['Fastest climb', unit(d.climb, 0, 'm/s')],
    d.fall > 0 && ['Fastest fall', unit(d.fall, 0, 'm/s')],
    d.speed > 0 && ['Top ground speed', unit(d.speed, 0, 'km/h')],
    d.on.boomOn && !d.state.boom && ['Coldest air', unit(d.coldest, 0, '°C')],
  ]))];
}

// Magnus formula over water
function dewPoint(t, rh) {
  const g = Math.log(rh / 100) + 17.62 * t / (243.12 + t);
  return 243.12 * g / (17.62 - g);
}
function readings(d) {
  return card('More readings', list([
    d.air !== null && d.humidity >= 1 && ['Dew point', unit(dewPoint(d.air, d.humidity), 1, '°C')],
    d.sensor !== null && ['Humidity sensor', unit(d.sensor, 0, '°C') + (d.heater ? `, heater at ${d.heater}${SPACE}%` : '')],
    ['Electronics', unit(d.inside, 0, '°C')],
    d.module !== null && ['Pressure module', unit(d.module, 0, '°C')],
  ]));
}
function ozone(d) {
  if (!d.ozone) return [];
  const { pressure, current, pump, battery } = d.ozone;
  return [card('Ozone instrument', list([
    ['Ozone', unit(pressure, 2, 'mPa') + (d.pressure ? ` (${unit(pressure * 10000 / d.pressure, 0, 'ppb')})` : '')],
    ['Cell current', unit(current, 3, 'µA')], ['Pump temperature', unit(pump, 0, '°C')], ['Pump battery', unit(battery, 1, 'V')],
  ]))];
}

function transmissions(d) {
  if (d.state.silent) return card('Radio', make('p', { className: 'gc-none', textContent: 'The transmitter is switched off in the settings.' }));
  if (!d.modes.length) return card('Radio', make('p', { className: 'gc-none', textContent: 'No transmissions are switched on.' }));
  const CALL = { 1: d.horusCall, 2: `ID ${d.horusId}`, 3: d.aprsCall, 4: d.call, 5: d.call };
  return card('Radio', ...d.modes.map(m => {
    const where = `${listed([...m.mhz.map(f => f.toFixed(3)), ...(m.count > 4 ? [`${m.count - 4} more`] : [])])}${SPACE}MHz`;
    const how = [`${CALL[m.kind] ? CALL[m.kind] + ' on ' : ''}${where}`, unit(+POWER[m.power], POWER[m.power].includes('.') ? 1 : 0, 'mW'), m.kind !== 6 && every(m.seconds)].filter(Boolean).join(', ');
    return line(MODES[m.kind] ?? 'Unknown', `${how}.${m.sent === null ? '' : m.sent === 0 ? ' Nothing sent yet.' : ` ${grouped(m.sent)} ${m.sent === 1 ? 'packet' : 'packets'} so far.`}`);
  }), ...(d.state.private ? [make('p', { className: 'gc-note', textContent: 'Private landing is active, so it is using the private frequencies right now.' })] : []));
}

function settings(d) {
  const { on } = d, factory = d.calibration === 2;
  const checks = factory ? [on.temperatureCheck && 'temperature', on.humidityOn && on.humidityCheck && 'humidity'] : [on.temperatureCalibration && 'temperature', on.humidityOn && on.cleaning && 'sensor cleaning', on.humidityOn && on.dryPoint && 'zero humidity'];
  return card('Settings', make('p', { className: 'gc-none', textContent: d.state.saved ? 'Changed in Ground Control and saved in the sonde.' : 'Just as they were set in the Firmware Builder.' }), list([
    ['Sensor boom', on.boomOn ? on.humidityOn ? 'Temperature and humidity' : 'Temperature only' : 'Not used'],
    on.boomOn && ['Calibration', factory ? d.boom ? `Factory, boom ${d.boom}` : 'Factory' : 'NFW'],
    on.boomOn && ['Start-up checks', checks.filter(Boolean).join(', ').replace(/^./, c => c.toUpperCase()) || 'Off'],
    on.boomOn && ['Solar radiation correction', yesNo(on.solar)],
    on.boomOn && on.humidityOn && ['Humidity lag correction', yesNo(on.lag)],
    on.boomOn && on.humidityOn && ['Humidity sensor heating', yesNo(on.humidityHeating)],
    ['Reference area heating', yesNo(on.boardHeating)],
    ['Pressure', ['Off', 'RPM411 module', 'Calculated from altitude'][d.pressureMode] ?? DASH],
    ['GPS', ['Off', 'Always at full power', 'Saves power when it can'][d.gps] ?? DASH],
    ['Data recorder', yesNo(on.recorder)],
    ['Power saving after landing', yesNo(on.landedSaving)],
    ['Private landing', yesNo(on.privateLanding)],
    ['LEDs', yesNo(on.leds)],
    ['Button', ['Off', 'Hold to switch off', 'Menu'][d.button] ?? DASH],
    ['Cable port', { 0: 'Off', 1: 'Log and Ground Control', 3: 'Ozone instrument', 4: 'List of values' }[d.port] ?? DASH],
  ]));
}

// The build the sonde was flashed with. The server keeps all of them
const DATE = { day: 'numeric', month: 'long', year: 'numeric', hour: '2-digit', minute: '2-digit' };
function build(d, found) {
  if (!/^[\w-]{12}$/.test(d.build)) return [];
  const el = card('Build', make('p', { className: 'gc-none', textContent: 'Looking it up...' })), id = d.build;
  const say = (...content) => el.replaceChildren(el.firstChild, ...content);
  (async () => {
    const r = await fetch('/api/job/' + id), b = r.ok ? await r.json() : null;
    if (!b || b.status !== 'done') { say(make('p', { className: 'gc-none', textContent: 'This server does not know the build. It was probably made somewhere else.' }), list([['Build ID', id]])); return; }
    found.message(b.message);
    const open = make('button', { className: 'btn btn-green', type: 'button', textContent: 'Open in the Firmware Builder' }), note = make('p', { className: 'gc-note', hidden: true });
    open.addEventListener('click', () => window.loadBuildSettings(id, b.message).catch(e => { note.hidden = false; note.textContent = e.message; }));
    const file = (text, what) => make('a', { className: 'btn btn-slate', textContent: text, href: `/api/job/${id}/${what}`, download: '' });
    say(list([['Compiled', new Date(b.created).toLocaleString([], DATE)], ['Board', b.platform], b.serial && ['Made for the boom', b.serial], ['Build ID', id]]),
      ...(d.state.saved ? [make('p', { className: 'gc-note', textContent: 'Some settings were changed in Ground Control after that. The list above shows what the sonde really uses.' })] : []),
      make('div', { className: 'so-buttons' }, open, file('Download firmware', 'download'), file('Download settings', 'config')), note);
  })().catch(() => say(make('p', { className: 'gc-none', textContent: 'The server cannot be reached right now.' }), list([['Build ID', id]])));
  return [el];
}

let map = null;
function position(d) {
  if (!d.place) return card('Position', make('p', { className: 'gc-none', textContent: d.gps ? 'The sonde does not know where it is yet.' : 'GPS is switched off.' }));
  const systems = ['GPS', 'Galileo', 'BeiDou', 'GLONASS'].map((name, i) => d.systems[i] && `${d.systems[i]} ${name}`).filter(Boolean), satellites = d.satellites + (systems.length ? ` (${systems.join(', ')})` : '');
  const [lat, lon] = d.place, text = `${lat.toFixed(5)}, ${lon.toFixed(5)}`, box = make('div', { id: 'so-map' });
  const el = card('Position', box, list([['Coordinates', link(text.replace(/-/g, '−'), `https://www.openstreetmap.org/?mlat=${lat}&mlon=${lon}#map=16/${lat}/${lon}`)], ['Altitude', unit(d.altitude, 0, 'm')], d.gps && ['Satellites', satellites], d.gps && d.dop > 0 && ['Accuracy', `${d.dop < 2 ? 'Very good' : d.dop < 4 ? 'Good' : d.dop < 8 ? 'Fair' : 'Poor'} (PDOP ${d.dop < 25.5 ? d.dop.toFixed(1) : 'over 25'})`]]));
  drawMap(box, d.place).catch(() => box.remove());
  return el;
}
async function drawMap(box, place) {
  const from = new URL('../vendor/leaflet/', import.meta.url).href;
  if (!window.L) await new Promise((resolve, reject) => document.head.append(make('link', { rel: 'stylesheet', href: from + 'leaflet.css' }), make('script', { src: from + 'leaflet.js', onload: resolve, onerror: reject })));
  if (!box.isConnected) return;                                      // the sonde was read again meanwhile
  map?.remove();
  map = L.map(box, { zoomControl: false, dragging: false, touchZoom: false, scrollWheelZoom: false, doubleClickZoom: false, boxZoom: false, keyboard: false }).setView(place, 14);   // the page scrolls with a finger, not the map
  map.attributionControl.setPrefix(false);
  L.tileLayer('https://{s}.tile.openstreetmap.org/{z}/{x}/{y}.png', { maxZoom: 18, attribution: '© OpenStreetMap contributors' }).addTo(map);
  L.circleMarker(place, { radius: 7, color: '#fff', weight: 2.5, fillColor: '#ff6b2c', fillOpacity: 1 }).addTo(map);
}

function fill(data, at) {
  const d = decode(data);
  if (!d) {
    root.replaceChildren(make('div', { className: 'so-head' }, make('h1', { textContent: 'That did not work' }), make('p', { textContent: 'The data from the sonde is incomplete, or its firmware is newer than this page. Hold your phone to it once more.' })));
    return;
  }
  const [title, text, kind] = doing(d), faults = faultsOf(d), name = [d.horusCall, d.call, d.aprsCall].find(c => c && !NOBODY.test(c));
  const head = make('div', { className: 'so-head' }, make('p', { className: 'so-name', textContent: `${name ? name + ', ' : ''}RS41-NFW v${d.version}` }),
    make('h1', {}, make('i', { className: kind }, icon({ good: 'check', wait: 'ellipsis', bad: 'x' }[kind])), title), make('p', { textContent: text }));
  const tiles = make('div', { className: 'gc-tiles' },
    tile('Temperature', d.air === null ? DASH : decimal(d.air, 1), '°C'), tile('Humidity', d.humidity === null ? DASH : decimal(d.humidity, 0), '%'),
    tile(d.state.measured || d.pressure === null ? 'Pressure' : 'Pressure (calculated)', d.pressure === null ? DASH : decimal(d.pressure, 1), 'hPa'),
    tile('Battery', decimal(d.battery, 2), 'V'), tile('Satellites', d.gps ? String(d.satellites) : DASH), tile('Switched on for', lasted(d.minutes)));
  const trouble = faults.length && !(faults.length === 1 && text === faults[0][1]) ? [card(d.state.landed ? 'Before the next flight' : 'What to check', ...faults.map(f => line(...f)))] : [];
  const found = finder(d), history = flight(d, at);
  root.replaceChildren(head, ...(d.state.landed ? [found, position(d), ...history, tiles, ...trouble] : [tiles, ...trouble, position(d), ...history]), readings(d), ...ozone(d), transmissions(d), settings(d), ...build(d, found), ...(d.state.landed ? [] : [found]),
    make('p', { className: 'so-foot', textContent: `Read at ${new Date(at).toLocaleTimeString([], { hour: '2-digit', minute: '2-digit' })}. Hold your phone to the sonde again to refresh. The readings came straight from the sonde and stay on your phone. The server is only asked for the build, and OpenStreetMap for the map.` }));
}

export function open() {
  let sonde = window.nfwSonde;
  try { sonde ??= JSON.parse(sessionStorage.getItem('nfwSonde')); } catch { /* nothing was kept */ }
  if (sonde) fill(sonde.data, sonde.at);
  else root.replaceChildren(make('div', { className: 'so-head' }, make('h1', { textContent: 'Hold your phone to the sonde' }), make('p', { textContent: 'A sonde with an RSM4x4 or RSM4x5 board tells you here how it is doing. Switch on NFC and hold the back of your phone against the lower end of the sonde.' })));
}
