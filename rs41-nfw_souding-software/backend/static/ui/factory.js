// Calibration without SondeHub: read from the sonde itself, which transmits it as long as it has the firmware of the
// factory, or from a file. Everything happens in the browser. Nothing is uploaded except, with the other settings of a
// build, the numbers that calibrationOf() has taken out.
import { bytesOf, calibrationOf } from './subframe.js';
import { Collection, PARTS, SPAN, signals } from './sounding/factory.js';
import { BELOW } from './sounding/demod.js';

const $ = id => document.getElementById(id), box = $('fac');
const LOW = 400, HIGH = 406;                                 // MHz, the band of the radiosondes
const LATE = 7, PIECES = 8;                                  // of 68 ms: still from the frequency before, and heard at each one
const FORMATS = { old: 'Older GNSS format', new: 'Newer GNSS format', encrypted: 'Encrypted (RS41-SGM)' };

let stick = null, worker = null, port = 'closed', opening = 0;    // closed, opening, open, lost
let turn = 0;                                                // a new one ends whatever is still searching
let skip = Infinity, answered = null;                        // pieces that are not used, and who waits for the worker
let frequency = 0, begun = 0, heardAt = 0, last = null, searching = '', result = '';
let ready = null;                                            // { bytes, d, from }, a complete calibration
const sondes = new Map();                                    // serial number: Collection

const possible = 'usb' in navigator;
const typed = () => $('factory-serial').value.trim().toUpperCase();
const mhz = hz => (hz / 1e6).toFixed(2);
const tell = (text, ok = null) => text ? say($('fac-say'), text, ok) : $('fac-say').classList.add('hidden');

/* ── The panel ──────────────────────────────────────────────────────────────────────────────── */
$('fac-grid').append(...Array.from({ length: PARTS }, () => document.createElement('i')));
const shown = () => sondes.get(typed()) ?? [...sondes.values()].sort((a, b) => b.count - a.count)[0];
function draw() {
  const on = port === 'open' || port === 'lost', c = shown(), count = c?.count ?? 0;
  $('fac-connect').disabled = port === 'opening' || !possible;
  $('fac-connect-text').textContent = port === 'opening' ? 'Connecting' : on ? 'Disconnect' : 'Connect receiver';
  $('fac-search').hidden = port !== 'open' || !!searching;
  $('fac-live').hidden = !on && !c;
  [...$('fac-grid').children].forEach((el, i) => el.classList.toggle('on', !!c?.has(i)));
  $('fac-grid').setAttribute('aria-valuenow', count);
  $('fac-count').textContent = `${count} of ${PARTS}`;
  $('fac-serial').textContent = c?.serial ?? '-';
  const own = last && last.serial === c?.serial ? last : null;
  $('fac-place').textContent = own ? `${mhz(frequency + own.offset)} MHz` : searching || !frequency ? '-' : `${mhz(frequency)} MHz`;
  $('fac-battery').textContent = own ? `${own.battery.toFixed(1)} V` : '-';
  $('fac-format').textContent = own ? FORMATS[own.gnss] ?? 'Without GNSS data' : '-';
  $('fac-save').hidden = !ready;
  $('fac-use').hidden = !ready || factoryCal === ready.d;
  if (ready) $('fac-use').textContent = `Use the calibration of ${ready.d.serial}`;
}
function status() {
  if (port === 'lost') return tell('The receiver was unplugged. Reception continues when it is plugged in again.', false);
  if (port !== 'open') return;
  if (searching) return tell(searching);
  if (result) return tell(result, false);
  const quiet = Math.round((Date.now() - Math.max(begun, heardAt)) / 1000), c = shown();
  if (quiet >= 8) return tell(`No frame from a factory RS41 for ${quiet} s. Check that the sonde is switched on, or search for it again.`, false);
  if (!c) return tell('Waiting for the first frame.');
  if (c.count === PARTS) return tell('All parts have arrived, but the checksum does not match yet. They are received once more.');
  const other = typed() && typed() !== c.serial ? ` You entered ${typed()}, but this sonde is ${c.serial}.` : '';
  tell(`Receiving ${c.serial}, one part every second.${other}`);
}
setInterval(() => { if (port === 'open') status(); }, 1000);

/* ── The receiver ───────────────────────────────────────────────────────────────────────────── */
async function connect() {
  if (stick || port !== 'closed') return stop();
  const mine = ++opening, radio = { gain: null, ppm: 0 };
  try { const r = JSON.parse(localStorage.getItem('nfwReceiver')); if (typeof r?.gain === 'number') radio.gain = r.gain; if (typeof r?.ppm === 'number') radio.ppm = r.ppm; } catch { /* nothing was kept */ }
  const wish = wanted();
  if (wish === null) return;
  sondes.clear(); last = ready = null; result = searching = '';
  port = 'opening'; tell('Choose the receiver in the window of the browser.'); draw();
  try {
    const { Stick } = await import('./sounding/stick.js');
    if (mine !== opening) return;
    worker = new Worker(new URL('./sounding/worker.js', import.meta.url), { type: 'module' });
    worker.onmessage = ({ data }) => heard(data);
    skip = Infinity;
    const next = new Stick(samples => { if (skip > 0) skip--; else worker?.postMessage({ samples, at: Date.now() }, [samples]); }, state => { if (mine === opening) changed(state, next); });
    const open = await next.open({ frequency: (wish || 403) * 1e6, gain: radio.gain, ppm: radio.ppm, bias: false });
    if (open && mine !== opening) { await next.close(); return; }        // the page was left meanwhile
    if (open) return;
    tell('');
  } catch (e) { if (mine === opening) tell(e.message, false); }
  if (mine === opening) { port = 'closed'; end(); draw(); }
}
function changed(state, which) {
  if (state === 'open') { stick = which; port = 'open'; start(); }
  else if (state === 'lost') { port = 'lost'; turn++; searching = ''; skip = Infinity; status(); }
  else { stick = null; port = 'closed'; end(); }
  draw();
}
function end() { turn++; searching = ''; worker?.terminate(); worker = null; answered?.(null); }
function stop() {
  opening++;
  const s = stick;
  stick = null; port = 'closed'; end(); tell(''); draw();
  return s?.close();
}

// The frequency in the field: MHz, 0 = search, null = not usable
function wanted() {
  const text = $('fac-frequency').value.trim().replace(',', '.'), f = Number(text);
  if (!text) return 0;
  if (f >= LOW && f <= HIGH) return f;
  tell(`Enter a frequency between ${LOW} and ${HIGH} MHz, or leave the field empty to search.`, false);
  return null;
}
function start() {
  const f = wanted();
  result = '';
  if (f) listen(f * 1e6, ++turn); else if (f === 0) search();
}
async function tune(hz, order, mine) {
  skip = Infinity;
  await stick?.set({ frequency: hz });
  if (mine !== turn || !worker) return;
  worker.postMessage(order);
  skip = LATE;
}
const answer = (what, ms) => new Promise(resolve => {
  const done = data => { if (data && data.what !== what) return; clearTimeout(timer); if (answered === done) answered = null; resolve(data); }, timer = setTimeout(done, ms, null);
  answered = done;
});
async function listen(hz, mine) {
  frequency = hz; begun = Date.now();
  const frame = answer('factory', 4000);
  await tune(hz, { frequency: hz, factory: true }, mine);
  draw();
  return frame;
}
async function search() {
  const mine = ++turn, looks = [], places = Math.round((HIGH - LOW) * 1e6 / SPAN);
  result = ''; frequency = 0;
  for (let i = 0; i < places; i++) {
    const centre = LOW * 1e6 + (i + .5) * SPAN, look = answer('look', 5000);
    searching = `Searching from ${LOW} to ${HIGH} MHz: ${Math.round(100 * i / places)} %`; status(); draw();
    await tune(centre + BELOW, { look: centre, pieces: PIECES }, mine);          // the stick is always tuned BELOW it
    const heard = await look;
    if (mine !== turn) return;
    if (heard) looks.push(heard);
  }
  const found = signals(looks);
  for (const [i, f] of found.entries()) {
    searching = `Checking the signal at ${mhz(f.frequency)} MHz, ${i + 1} of ${found.length}`; status();
    const frame = await listen(f.frequency, mine);
    if (mine !== turn) return;
    if (!frame) continue;
    searching = ''; $('fac-frequency').value = mhz(frequency + frame.offset); status(); draw();
    return;
  }
  searching = ''; frequency = 0; skip = Infinity;
  result = `No RS41 with factory firmware was found between ${LOW} and ${HIGH} MHz. Check that the sonde is switched on and that the antenna is connected, then search again.`;
  status(); draw();
}

function heard(data) {
  if (data.what === 'factory') collect(data);
  answered?.(data);
}
function collect(frame) {
  const c = sondes.get(frame.serial) ?? new Collection(frame.serial);
  if (sondes.size >= 20 && !sondes.has(c.serial)) return;
  sondes.set(c.serial, c);
  c.add(frame); heardAt = Date.now(); last = frame;
  const bytes = c === shown() && c.subframe;
  if (bytes) { stop(); offer(bytes, 'received from the sonde'); }
  status(); draw();
}

/* ── A complete calibration ─────────────────────────────────────────────────────────────────── */
function offer(bytes, from) {
  const d = calibrationOf(bytes);
  ready = { bytes, d, from };
  if (!typed() || typed() === d.serial) use();
  else tell(`This is the calibration of ${d.serial}, but you entered ${typed()}. It is not in the firmware yet. Use it only if it belongs to your boom.`, false);
  draw();
}
function use() {
  const { d, from } = ready, asked = typed();
  $('factory-serial').value = d.serial;
  useFactoryCal(d, from);
  tell(`The calibration of ${d.serial} is loaded and goes into the firmware.${asked ? '' : ' Compare the number with the one on your sonde.'}${from.includes('sonde') ? ' The receiver is disconnected, and you can switch the sonde off.' : ''}`, true);
  draw();
}
function save() {
  const url = URL.createObjectURL(new Blob([ready.bytes], { type: 'application/octet-stream' }));
  Object.assign(document.createElement('a'), { href: url, download: `${ready.d.serial}_subframe.bin` }).click();
  setTimeout(() => URL.revokeObjectURL(url), 10000);
}
async function take(content, from) {
  if (port !== 'closed') stop();
  try { offer(bytesOf(await content), from); } catch (e) { tell(e.message, false); }
}

$('fac-connect').addEventListener('click', connect);
$('fac-search').addEventListener('click', () => { if (port === 'open') { $('fac-frequency').value = ''; search(); } });
$('fac-frequency').addEventListener('change', () => { if (port === 'open') start(); });
$('fac-save').addEventListener('click', save);
$('fac-use').addEventListener('click', use);
$('fac-open').addEventListener('click', () => $('fac-file').click());
$('fac-file').addEventListener('change', () => {
  const file = $('fac-file').files[0];
  $('fac-file').value = '';
  if (file) take(file.slice(0, 20001).arrayBuffer(), 'from a file');
});
$('fac-paste').addEventListener('click', () => take(new TextEncoder().encode($('fac-text').value).buffer, 'from the pasted text'));
$('factory-serial').addEventListener('input', () => { if (port !== 'closed' || ready) draw(); });
// Another page, or other settings in the form: a calibration that comes in later would go to the wrong sonde
function reset() { stop(); sondes.clear(); last = ready = null; result = ''; $('fac-frequency').value = $('fac-text').value = ''; draw(); }
document.addEventListener('page', () => { if (port !== 'closed') stop(); });
document.addEventListener('form-lent', reset);
draw();
if (!possible) tell('This browser cannot use a receiver. Open the page in Chrome or Edge, on a computer or an Android phone, or use a file.');
