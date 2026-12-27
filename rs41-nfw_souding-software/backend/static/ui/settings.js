// The settings kept in the memory of a sonde with an RSM4x4. Ground Control reads them over the cable, shows them
// in the form of the Firmware Builder and writes the changes back. The other end of the conversation, with every
// line of it, is described in the firmware: "The settings over the cable".

/* ── Values and their bytes ─────────────────────────────────────────────────────────────────── */
// Type of a setting: the bytes of one value and how to read them
const TYPES = { b: [1, 'Uint8'], B: [1, 'Uint8'], a: [1, 'Int8'], H: [2, 'Uint16'], h: [2, 'Int16'], L: [4, 'Uint32'], f: [4, 'Float32'], q: [4, 'Float32'] };
const CHARACTERS = new Set(['aprsSymbolOverlay', 'aprsSymTable']);       // numbers in the sonde, characters in the form

const toHex = bytes => Array.from(bytes, b => b.toString(16).toUpperCase().padStart(2, '0')).join('');
const fromHex = (text, size) => { const bytes = new Uint8Array(size); for (let i = 0; i < size && 2 * i < text.length; i++) bytes[i] = parseInt(text.slice(2 * i, 2 * i + 2), 16); return bytes; };
const same = (a, b) => a.length === b.length && a.every((x, i) => x === b[i]);
const untilZero = list => { const end = list.indexOf(0); return end < 0 ? list : list.slice(0, end); };

// 437.6 and not 437.6000061035156: the shortest number that gives the same float
export function shortest(x) {
  for (let digits = 1; digits <= 9; digits++) if (Math.fround(+x.toPrecision(digits)) === Math.fround(x)) return +x.toPrecision(digits);
  return x;
}

export function decode({ name, type, size }, bytes) {
  if (type === 's') return new TextDecoder().decode(untilZero(bytes));
  const [width, kind] = TYPES[type], view = new DataView(bytes.buffer, bytes.byteOffset), list = [];
  for (let i = 0; i < size; i += width) list.push(view['get' + kind](i, true));
  if (type === 'b') return !!list[0];
  if (type === 'f' || type === 'q') list.forEach((x, i) => { list[i] = shortest(x); });
  if (type === 'q') return untilZero(list);
  return CHARACTERS.has(name) ? String.fromCharCode(list[0]) : list.length > 1 ? list : list[0];
}

// Throws an Error with the reason, for the user, when the sonde could not take the value
export function encode({ name, type, size, low, high }, value) {
  const bytes = new Uint8Array(size);
  if (type === 's') {
    const text = new TextEncoder().encode(value);
    if (text.length >= size) throw new Error(`is too long, by ${text.length - size + 1} characters`);
    if (text.some(c => c < 32 || c === 127)) throw new Error('has a character that cannot be sent');
    bytes.set(text);
    return bytes;
  }
  const [width, kind] = TYPES[type], view = new DataView(bytes.buffer);
  if (CHARACTERS.has(name)) value = value ? value.charCodeAt(0) : NaN;
  const list = Array.isArray(value) ? value : [value];
  if (!list.length) throw new Error('is empty');
  if (list.length > size / width) throw new Error(`has more than ${size / width} values`);
  list.forEach((v, i) => {
    let x = type === 'b' ? +!!v : v === '' ? NaN : Number(v);
    if (Number.isNaN(x)) throw new Error('is empty');
    if (kind !== 'Float32') x = Math.round(x);
    if (type !== 'b' && !(Math.fround(x) >= low && Math.fround(x) <= high)) throw new Error(`has to be between ${shortest(low)} and ${shortest(high)}`);
    view['set' + kind](i * width, x, true);
  });
  return bytes;
}

export function crc32(bytes) {
  let crc = ~0;
  for (const b of bytes) { crc ^= b; for (let i = 0; i < 8; i++) crc = crc >>> 1 ^ (crc & 1 ? 0xEDB88320 : 0); }
  const sum = new Uint8Array(4);
  new DataView(sum.buffer).setUint32(0, crc >>> 0, true);
  return toHex(sum);
}
// What the sonde says about the same values: they stand one after another in units of 8 bytes
export function checkOf(rows) {
  const image = new Uint8Array(Math.ceil(rows.reduce((n, r) => n + r.size, 0) / 8) * 8);
  let at = 0;
  for (const r of rows) { image.set(r.bytes, at); at += r.size; }
  return crc32(image);
}

/* ── The conversation ───────────────────────────────────────────────────────────────────────── */
const xor = text => { let sum = 0; for (let i = 0; i < text.length; i++) sum ^= text.charCodeAt(i); return sum; };
const signed = command => command + '*' + toHex([xor(command)]);
const WAIT = 1, AGAIN = 2;            // for an answer that is not finished: more is coming, or ask once more

export class Conversation {
  // write(text) sends to the sonde, info(state, check) hears what the sonde says about its settings
  constructor(write, info) { this.write = write; this.info = info; }

  receive(line) {
    const star = line.lastIndexOf('*');
    if (star < 0 || xor(line.slice(1, star)) !== parseInt(line.slice(star + 1), 16)) return;
    const [, kind, ...rest] = line.slice(1, star).split('|');
    if (kind === 'INFO') this.info(+rest[0], rest[2]);
    this.hear?.(kind, rest);
  }

  // Repeats the command until accept(kind, rest) returns an answer. The sonde does not listen during a transmission.
  ask(command, accept, every = 1000, tries = 5) {
    return new Promise((resolve, reject) => {
      let timer, left = tries;
      const end = (how, what) => { clearTimeout(timer); this.hear = this.stop = null; how(what); };
      const later = () => { clearTimeout(timer); timer = setTimeout(send, every); };
      const send = () => {
        if (!left--) return end(reject, new Error('silent'));
        later();
        this.write('\r\n' + command + '\r\n').catch(() => {});
      };
      this.hear = (kind, rest) => {
        if (kind === 'ERR' && rest[0] === 'FLIGHT') return end(reject, new Error('flight'));
        let answer;
        try { answer = accept(kind, rest); } catch (e) { return end(reject, e); }
        if (answer === WAIT) { left = tries; later(); } else if (answer === AGAIN) send(); else if (answer) end(resolve, answer);
      };
      this.stop = why => end(reject, new Error(why));
      send();
    });
  }

  state(tries) { return this.ask('CMD:CFG?', (kind, [state, , check]) => kind === 'INFO' && { state: +state, check }, 2000, tries); }

  // All the settings: [{ name, type, size, bytes, low, high }]. hot(): the sonde is busy with its hot sensor, progress(0...1)
  async list(progress, hot, tries) {
    let rows = [], count = 0, check = '';
    await this.ask('CMD:CFGLIST', (kind, [name, type, size, value, low, high]) => {
      if (kind === 'INFO') { rows = []; count = +type; check = size; return WAIT; }
      if (kind === 'ERR' && name === 'BUSY') { hot(); return WAIT; }
      if (kind === 'V') {
        const limit = text => new DataView(fromHex(text || '', 4).buffer).getFloat32(0, true);
        rows.push({ name, type, size: +size, bytes: fromHex(value, +size), low: limit(low), high: limit(high) });
        progress(rows.length / (count || Infinity));
        return WAIT;
      }
      return kind === 'END' && (rows.length === count && checkOf(rows) === check || AGAIN);
    }, 4000, tries);
    return rows;
  }

  // Resolves when the sonde has stopped its work and takes changes. check: of the settings that these changes are for
  async open(check) {
    const now = await this.ask('CMD:CFGOPEN', (kind, [sum]) => kind === 'OPEN' && sum, 1500, 80);
    if (now !== check) throw new Error('other');
  }

  // changed: rows with the new bytes. The sonde restarts at the end.
  async store(changed, progress) {
    let done = 0;
    for (const { name, size, bytes } of changed) {
      for (let at = 0; at < size; at += 32) {
        await this.ask(signed(`CMD:CFGSET|${name}|${at}|${toHex(bytes.subarray(at, at + 32))}`), (kind, [what]) => {
          if (kind === 'ERR' && what === name) throw new Error('refused ' + name);
          return kind === 'ERR' ? AGAIN : kind === 'OK' && what === name;
        });
      }
      progress(++done / changed.length);
    }
    await this.finish('SAVE');
  }

  // SAVE or CLEAR. No answer is not an error yet: the sonde may have restarted already, and then says what it uses.
  async finish(what) {
    for (let tries = 3; ; tries--) {
      const answer = await this.ask(signed('CMD:CFG' + what), (kind, [name]) => kind === 'OK' && name === what || kind === 'ERR' && (name === 'LINE' ? AGAIN : name), 3000, 3)
        .catch(e => { if (e.message !== 'silent') throw e; return true; });
      if (answer === true) return;
      if (answer !== 'MEMORY') throw new Error('refused ' + answer);
      if (tries > 1) continue;
      if (what === 'SAVE') await this.finish('CLEAR').catch(() => {});       // better none than a half
      throw new Error('memory');
    }
  }
}

/* ── The page ───────────────────────────────────────────────────────────────────────────────── */
const $ = id => document.getElementById(id);
const make = (tag, props = {}, ...children) => { const el = Object.assign(document.createElement(tag), props); el.append(...children); return el; };

let sonde, talk;                // from ground.js: write(), reopen(), tel, connected(), silent(), flying(), changed()
let state = null, check = '';   // what the connected sonde says about its settings: 0 = as compiled, 1 = changed, 2 = damaged. null = nothing yet
let rows = null;                // its settings, as they were read
let shown = false;              // the tab is open
let busy = '', part = 0;        // what is going on, in words, and how much of it is done
let notice = null;              // the last result: [text, good]
let form = null;                // the form with the changes that are not saved yet, while the builder has it: see lendForm() in app.js

const firmware = () => parseInt(/v(\d+)/.exec(sonde.tel.fwVer)?.[1], 10);
const capable = () => sonde.tel.isRSM4x4 === '1' && firmware() >= 78;
const unknown = () => sonde.silent() || sonde.tel.xdataPortMode === '4' && !sonde.tel.fwVer;   // no frames, or the values alone: the sonde has to be asked
export const offered = () => state !== null || !!rows || capable();
export const damaged = () => state === 2;
export const receive = line => talk.receive(line);

export function attach(what) {
  sonde = what;
  talk = new Conversation(sonde.write, heard);
  $('set-save').addEventListener('click', ask);
  $('set-discard').addEventListener('click', () => { fill(); notice = null; draw(); });
  $('set-again').addEventListener('click', () => { notice = null; read(); });
  $('set-build').addEventListener('click', askBuild);
  $('set-keep').addEventListener('click', keepMeasured);
  const edited = () => { if (shown && !busy && !moving) { notice = null; draw(); } };
  document.addEventListener('cfg-changed', edited);
  $('app-fw').addEventListener('input', edited);
  $('app-fw').addEventListener('change', edited);
}

function heard(now, sum) {
  const other = rows && !busy && sum !== checkOf(rows);
  state = now; check = sum;
  if (other && !shown) rows = form = null;
  if (shown && !busy && (!rows || other)) read(other && ['These are the settings of the radiosonde connected now.', null]);
  draw(); sonde.changed();
}

// Once a second. Finds a sonde that has settings, also one that sends nothing by itself, and one that took its place.
let quiet = 0;
export function tick() {
  if (busy || !sonde.connected() || sonde.flying()) return;
  if (!shown && sonde.tel.xdataPortMode === '3' && sonde.tel.ozoneConnErr === '0') return;       // the line belongs to the ozone instrument
  const every = state !== null ? shown ? 6 : 30 : capable() || unknown() ? 4 : 0;
  if (!every || ++quiet < every) return;
  quiet = 0;
  sonde.write('\r\nCMD:CFG?\r\n').catch(() => {});
}

export function unplugged() { state = null; talk.stop?.('gone'); draw(); }

/* ── The form ───────────────────────────────────────────────────────────────────────────────── */
export function enter() {
  shown = true; notice = null;
  load('builder').then(m => m.show());
  if (!rows && sonde.connected()) read();
  place(); draw();
}
export function leave() { if (shown) { shown = false; place(); draw(); } }

let moving = false;             // the form changes, but not by the hand of the user
function place() {
  const here = shown && !!rows;
  if (here === !!lentForm) return;
  moving = true;
  if (here) {
    lendForm($('set-form'));
    if (form) putForm(form); else fill();
  } else {
    const kept = returnForm();
    form = rows && kept;
  }
  moving = false;
}

function fill() {                // the values of the sonde into the form
  const cfg = { _platform: 'RSM4x4' };
  for (const row of rows) cfg[row.name] = decode(row, row.bytes);
  const own = cfg.sensorCalibrationMode === 2 && cfg.factoryCalT !== 0;
  clearForm('v' + (firmware() || 78));
  if (own) {
    factoryCal = { serial: cfg.boomSerialNumber, cal: Object.fromEntries(rows.filter(factoryRow).map(r => [r.name, cfg[r.name]])) };
    $('factory-serial').value = cfg.boomSerialNumber;
  }
  applyConfigToForm(cfg);
  if (own) setFactoryCalStatus(`The calibration of ${cfg.boomSerialNumber || 'this boom'} is stored in the radiosonde.`, true);
}
const factoryRow = r => r.type === 'f' && (r.name.startsWith('factory') || r.name === 'cpuTempSensorVoltageAt25degC');

// What differs between the form and the sonde: [{ row, bytes, wrong }]
function changes() {
  if (!lentForm || !rows) return [];
  const cfg = collectConfig(), list = [];
  for (const row of rows) {
    if (!(row.name in cfg)) continue;
    let bytes, wrong;
    try { bytes = encode(row, cfg[row.name]); } catch (e) { wrong = e.message; }
    if (row.name === 'HORUS_V3_CALLSIGN' && cfg.horusV3Enable && !cfg[row.name]) wrong = 'is empty';     // the sonde would refuse it
    if (wrong || !same(bytes, row.bytes)) list.push({ row, bytes, wrong });
  }
  return list;
}

// The name of a setting on the page, "APRS: Callsign"
function nameOf(row) {
  const el = $('cfg-' + row.name), card = el?.closest('.card'), words = e => [...e.childNodes].filter(n => !n.classList?.contains('no') && !n.classList?.contains('tag')).map(n => n.textContent).join('').replace(/\s+/g, ' ').trim();
  if (row.name === 'rpm411FactorModule') return 'Pressure: module of the factor';
  if (!card) return 'Factory calibration';
  const toggle = el.closest('.toggle'), group = el.closest('.mode-box')?.querySelector('.mode-head');
  const label = toggle ? toggle.parentElement.querySelector('[data-on-click^="toggleCheck"]') : [...card.querySelectorAll('.field-label')].findLast(l => l.compareDocumentPosition(el) & Node.DOCUMENT_POSITION_FOLLOWING);
  return [words(card.querySelector('h3')), group && words(group), label && words(label)].filter(Boolean).join(': ');
}
function wordsOf(row, bytes) {
  const el = $('cfg-' + row.name), v = decode(row, bytes);
  if (row.type === 'b') return v ? 'on' : 'off';
  if (el?.tagName === 'SELECT') return [...el.options].find(o => o.value === String(v))?.text ?? String(v);
  const unit = el?.closest('.unit-wrap')?.querySelector('.unit-label')?.textContent;
  return v === '' ? 'empty' : (Array.isArray(v) ? v.join(', ') : v) + (unit ? ' ' + unit : '');
}
// The coefficients of a factory calibration are one change for the user
function told(list) {
  const lines = list.filter(c => $('cfg-' + c.row.name)).map(c => [nameOf(c.row), wordsOf(c.row, c.row.bytes), c.bytes && wordsOf(c.row, c.bytes)]);
  if (lines.length < list.length) {
    const serial = rows.find(r => r.name === 'boomSerialNumber'), now = list.find(c => c.row === serial);
    lines.push(['Factory calibration', decode(serial, serial.bytes) || 'none', decode(serial, now?.bytes ?? serial.bytes) || 'none']);
  }
  return lines;
}

/* ── Reading and writing ────────────────────────────────────────────────────────────────────── */
const WRONG = {
  silent: 'No response from the radiosonde. TX of the adapter must be connected to RX of the radiosonde.',
  flight: 'The radiosonde is in flight. Settings can only be read and changed on the ground.',
  gone: 'The connection was lost.',
  late: 'The settings were transferred, but the radiosonde has not responded since. Switch it off and on again.',
  // after these the settings are read again
  other: 'The settings in the radiosonde have changed in the meantime. Nothing was saved. The current settings are shown.',
  memory: 'The settings could not be stored: the data read back differ. The radiosonde uses the settings of its build.',
  lost: 'The settings were not saved. The settings in use are shown.',
};
async function work(words, job) {
  if (busy) return;
  const say = (text, share = 0) => { busy = text; part = share; draw(); };
  let again;
  notice = null;
  say(words);
  try { await job(say); } catch (e) {
    const [, name] = /^refused (.*)/.exec(e.message) ?? [], row = name && rows.find(r => r.name === name);
    notice = [name ? `The sonde did not accept “${row ? nameOf(row) : name}”. Nothing was changed, and it restarts now.` : WRONG[e.message] ?? e.message, false];
    if (['other', 'memory', 'lost'].includes(e.message)) again = notice;
  }
  busy = ''; part = 0; quiet = 0;
  if (again) { rows = form = null; place(); await read(again); }
  place(); draw(); sonde.changed();
}

const HOT = 'The humidity sensor is being heated. The settings are read afterwards.';
const readAll = (say, tries) => talk.list(share => say('Reading the settings', share), () => say(HOT), tries);
const read = result => work('Reading the settings', async say => {
  const fresh = await readAll(say, result ? 15 : 5);       // 15: it may be restarting
  rows = fresh; form = null;
  if (lentForm) fill();
  if (result) notice = result;
});

function ask() {
  const list = changes(), bad = list.find(c => c.wrong);
  if (bad) {
    notice = [`“${nameOf(bad.row)}” ${bad.wrong}.`, false];
    load('builder').then(m => m.go($('cfg-' + bad.row.name)));
    return draw();
  }
  if (!list.length || formProblem()) return;
  const lines = told(list), n = lines.length;
  showAdvisory({
    icon: 'save', title: n > 1 ? `Save ${n} changes to the radiosonde?` : 'Save the change to the radiosonde?', confirmText: 'Save',
    html: `<ul class="set-list">${lines.map(([name, was, now]) => `<li><span>${esc(name)}</span><b>${was === now ? esc(now) : `<s>${esc(was)}</s> ${esc(now)}`}</b></li>`).join('')}</ul>`
      + 'The radiosonde stores the settings, restarts and repeats the sensor check. Do not touch the boom: the humidity sensor is heated to more than 130 °C.',
    onConfirm: () => store(list),
  });
}
const store = list => work('Waiting for the radiosonde', async say => {
  await opened(say);
  const next = rows.map(row => ({ ...row, bytes: list.find(c => c.row === row)?.bytes ?? row.bytes }));
  await talk.store(list.map(c => ({ ...c.row, bytes: c.bytes })), share => say('Writing', share));
  await restarted(next, say);
  if (check !== checkOf(next)) throw new Error(state === 2 ? 'memory' : 'lost');
  rows = next; form = null;
  if (lentForm) fill();
  notice = ['Saved. The radiosonde has restarted with the new settings.', true];
});

function askBuild() {
  showAdvisory({
    icon: 'refresh-cw', title: 'Restore the settings of the build?', confirmText: 'Erase and restart',
    html: 'All stored changes are erased from the radiosonde. It restarts with the settings its firmware was compiled with.',
    onConfirm: () => work('Waiting for the radiosonde', async say => {
      await opened(say);
      await talk.finish('CLEAR');
      await restarted(null, say);
      if (state !== 0) throw new Error('lost');
      rows = form = null;
      rows = await readAll(say);
      if (lentForm) fill();
      notice = ['The settings of the build have been restored.', true];
    }),
  });
}

async function opened(say) {
  const slow = setTimeout(() => say('The radiosonde does not respond during a transmission. If this takes long, switch it off and on again.'), 7000);
  try { await talk.open(check); } finally { clearTimeout(slow); }
}
// The ozone interface makes the port slower. next: the settings that the sonde starts with, null = those of its build
async function restarted(next, say) {
  say('Restarting');
  const slow = list => { const port = list?.find(r => r.name === 'xdataPortMode'); return port ? port.bytes[0] === 3 : null; };
  if (slow(next) !== slow(rows)) await sonde.reopen(next ? slow(next) ? 9600 : 115200 : null);
  ({ state, check } = await talk.state(45).catch(e => { throw e.message === 'silent' ? new Error('late') : e; }));
}

// What the NFW calibration has just found, to be used as fixed values
function measured() {
  const { tel } = sonde, list = ['mainTemperatureScale', 'extHeaterTemperatureScale', 'drySensorCapacitance'].map(k => [k, parseFloat(tel[k])]);
  return tel.measurementMode === '1' && tel.calibrationError === '0' && /^[3-7]/.test(tel.stage) && list.every(([, v]) => v > 0) ? list : null;
}
function keepMeasured() {
  for (const [key, v] of measured() ?? []) cfgField(key).value = v;
  for (const key of ['autoTemperatureCalibration', 'autoHumidityModuleTemperatureCorrection', 'zeroHumidityCalibration']) cfgField(key).checked = false;
  cfgChanged();
}

/* ── Drawing ────────────────────────────────────────────────────────────────────────────────── */
function draw() {
  $('app-fw').inert = !!busy && !!lentForm;
  if (!shown) return;
  const on = sonde.connected(), list = busy ? [] : changes(), n = list.length && told(list).length, ready = on && state !== null && !busy;
  $('set-badge').textContent = state === 2 ? 'Corrupted' : state === 1 ? 'Changed after compilation' : 'As compiled';
  $('set-badge').hidden = state === null;
  $('set-badge').className = 'badge ' + (state === 2 ? 'badge-warn' : state === 1 ? 'badge-ok' : '');
  $('set-about').textContent = state === 2 ? 'The stored settings are corrupted. The radiosonde uses the settings of its firmware build, shown here. Save your changes again or restore the build settings.'
    : 'Changes are stored in the radiosonde and are kept without batteries. New firmware starts with the settings it was compiled with.';
  $('set-build').disabled = !ready || !state;
  $('set-wait').hidden = !!rows;
  $('set-wait-text').textContent = busy || notice?.[0] || (on ? 'Waiting for the radiosonde' : 'Connect the radiosonde to read its settings.');
  $('set-again').hidden = !on || !!busy;
  $('set-dock').hidden = !rows;
  const say = $('set-say'), missing = lentForm && cfgOn('sensorBoomEnable') && cfgField('sensorCalibrationMode').value === '2' && !factoryCal;
  say.textContent = busy ? busy + (part ? ` ${Math.round(part * 100)} %` : '') : notice ? notice[0] : missing ? 'The factory calibration is not downloaded yet, see section 15.' : !n ? 'No changes.'
    : `${n > 1 ? `${n} changes` : '1 change'}${on ? '' : ', kept until the radiosonde is connected'}: ${told(list).slice(0, 4).map(([name]) => name).join(', ')}${n > 4 ? ' and more' : ''}`;
  say.className = notice && !busy ? notice[1] === true ? 'say good' : notice[1] === false ? 'say bad' : 'say' : '';
  $('set-bar').style.transform = `scaleX(${busy ? part || .04 : 0})`;
  $('set-save').disabled = !ready || !n;
  $('set-discard').disabled = !!busy || !n;
  const found = rows && measured();
  $('set-measured').hidden = !found || !cfgOn('autoTemperatureCalibration');
  if (found) $('set-found').textContent = `${found[0][1]} and ${found[1][1]}, dry sensor ${found[2][1]} pF`;
}
