// Firmware Builder: the list of sections with its search, the picture of the schedule, the map of the
// flash memory and the bar at the bottom. The form itself is handled in app.js, which reports with the
// events cfg-changed, job-state, job-log and fw-flash.
import { RadioView, MODES, schedule } from './radio.js';

const $ = id => document.getElementById(id);
const field = key => $('cfg-' + key), num = key => parseFloat(field(key).value) || 0, on = key => field(key).checked;
const make = (tag, props = {}, ...children) => { const el = Object.assign(document.createElement(tag), props); el.append(...children); return el; };
const calm = matchMedia('(prefers-reduced-motion: reduce)');
const smooth = () => calm.matches ? 'auto' : 'smooth';

/* ── What the form means on the air ─────────────────────────────────────────────────────────── */
const MORSE = { A: '.-', B: '-...', C: '-.-.', D: '-..', E: '.', F: '..-.', G: '--.', H: '....', I: '..', J: '.---', K: '-.-', L: '.-..', M: '--', N: '-.', O: '---', P: '.--.', Q: '--.-', R: '.-.', S: '...', T: '-', U: '..-', V: '...-', W: '.--', X: '-..-', Y: '-.--', Z: '--..',
  0: '-----', 1: '.----', 2: '..---', 3: '...--', 4: '....-', 5: '.....', 6: '-....', 7: '--...', 8: '---..', 9: '----.', '-': '-....-', '.': '.-.-.-', '/': '-..-.', '=': '-...-', '?': '..--..' };
const morseUnits = text => [...text.toUpperCase()].reduce((sum, c) => sum + (MORSE[c] ? [...MORSE[c]].reduce((n, d) => n + (d === '-' ? 4 : 2), 2) : 4), 0);

// The modes that are switched on, with the seconds one transmission takes (measured in the simulator)
function modesOnAir() {
  const modes = {}, is4x4 = currentPlatform === 'RSM4x4';
  if (!on('radioEnablePA') || on('foxHuntMode') || on('weatherStationMode')) return modes;
  const table = key => field(key).value.split(',').map(parseFloat).filter(n => n > 0);
  const add = (id, enable, prefix, freqs, seconds) => {
    if (on(enable) && freqs.length) modes[id] = { period: num(prefix + 'TimeSyncSeconds'), offset: num(prefix + 'TimeSyncOffsetSeconds'), mhz: freqs[0], seconds: seconds * freqs.length };
  };
  const symbol = 100 / (num('horusBdr') || 100), lead = .04 * num('horusPreambleLength');
  add('pip', 'pipEnable', 'pip', [num('pipFrequencyMhz')], Math.max(1, 2 * num('pipRepeat') - 1) * num('pipLengthMs') / 1000);
  add('horusV3', 'horusV3Enable', 'horusV3', table('horusV3FreqTable'), (3.77 + lead) * symbol);
  if (is4x4) add('horusV2', 'horusEnable', 'horus', table('horusFreqTable'), (2.6 + lead) * symbol);
  add('aprs', 'aprsEnable', 'aprs', table('aprsFreqTable'), 1.45);
  if (is4x4) add('rtty', 'rttyEnable', 'rtty', [num('rttyFrequencyMhz')], 6.1 * (num('rttyBitDelay') || 10000) / 10000);
  const unit = num('morseUnitTime') || 40;
  add('morse', 'morseEnable', 'morse', [num('morseFrequencyMhz')],
    on('morseBeaconMode') ? morseUnits(field('morseBeaconText').value) * Math.max(1, num('morseBeaconRepeat')) * unit / 1000 : 33 * unit / 40);
  if (is4x4 && on('soundingEnable') && num('soundingFrequencyMhz')) modes.sounding = { period: 1, mhz: num('soundingFrequencyMhz') };
  return modes;
}

const every = s => s && s % 60 === 0 ? (s === 60 ? 'minute' : `${s / 60} min`) : `${s} s`;

let air, modes = {};
function drawSchedule() {
  const before = JSON.stringify(modes);
  modes = modesOnAir();
  if (!air) air = new RadioView($('fw-air'), () => [{ name: '', modes }], { waterfall: false });
  else if (JSON.stringify(modes) !== before) { air.lines.style.height = air.height() + 'px'; air.wake(); }
  const list = Object.entries(modes), note = $('fw-air-note'), clock = list.filter(([id, m]) => id !== 'sounding' && m.period > 0);
  const loop = list.some(([id, m]) => id !== 'pip' && id !== 'sounding' && m.period < 5);
  const need = clock.reduce((sum, [, m]) => sum + m.seconds / m.period, 0);
  note.classList.toggle('hidden', !list.length);
  note.classList.toggle('over', !loop && need > .9);
  if (loop) note.textContent = 'An interval below 5 s: the sonde transmits without pauses, one mode after the other, and the offsets have no effect.';
  else if (need > .9) {
    const [id, m] = clock.reduce((a, b) => b[1].seconds / b[1].period > a[1].seconds / a[1].period ? b : a);
    note.textContent = `${need > 1 ? 'There is not enough time for all packets' : 'The packets take almost all of the available time'} (${Math.round(need * 100)} %), so some of them will be late or left out. `
      + `${MODES[id].name} takes the most: ${m.seconds < 10 ? m.seconds.toFixed(1) : Math.round(m.seconds)} s every ${every(m.period)}. Make its interval longer.`;
  } else {
    const sent = schedule(modes, 0, 3600).reduce((sum, p) => sum + Math.min(3600, p.end) - Math.max(0, p.start), 0) / 36;
    note.textContent = `With these settings the sonde transmits ${sent < 10 ? sent.toFixed(1) : Math.round(sent)} % of the time.`;
  }
}

/* ── List of sections ───────────────────────────────────────────────────────────────────────── */
// The dot behind a section that can be switched off
const SWITCH = { 'sec-pip': 'pipEnable', 'sec-horusv3': 'horusV3Enable', 'sec-horusv2': 'horusEnable', 'sec-aprs': 'aprsEnable', 'sec-rtty': 'rttyEnable', 'sec-morse': 'morseEnable', 'sec-sounding': 'soundingEnable', 'sec-fox': 'foxHuntMode',
  'sec-station': 'weatherStationMode', 'sec-leds': 'ledStatusEnable', 'sec-boom': 'sensorBoomEnable', 'sec-humidity': 'humidityModuleEnable', 'sec-private': 'privateLandingModeEnable', 'sec-nfc': 'nfcEnable', 'sec-recorder': 'dataRecorderEnable' };
const cards = [...document.querySelectorAll('.fw-cards > .card')];
const titleOf = card => { const h = card.querySelector('h3'); return [...h.childNodes].filter(n => !(n.classList?.contains('no'))).map(n => n.textContent).join('').trim(); };
const iconOf = card => card.querySelector('.card-header > .ico').cloneNode(true);
const side = document.querySelector('.fw-side'), nav = $('fw-nav'), find = $('fw-find'), menu = $('fw-menu');
let rows = [], here = null;

const narrow = () => innerWidth <= 1080;
function unfold(v) { side.classList.toggle('open', v); menu.setAttribute('aria-expanded', v); }        // the list on a narrow screen

export function go(target, card = target.closest('.card')) {
  unfold(false);
  for (let p = target.parentElement; p; p = p.parentElement) {            // what is folded gets opened
    if (p.tagName === 'DETAILS') p.open = true;
    if (p.id === 'fox-body' && p.style.display === 'none') toggleSection(p.id);
  }
  if (target === card) { card.scrollIntoView({ behavior: smooth(), block: 'start' }); return; }
  target.scrollIntoView({ behavior: smooth(), block: 'center' });
  const box = target.closest('.flex.items-start') || target.closest('.card *:has(> .field-label)') || target;
  box.classList.remove('found'); void box.offsetWidth; box.classList.add('found');
  setTimeout(() => box.classList.remove('found'), 2300);
  (box.querySelector('input:not([type=hidden]), select') || box).focus({ preventScroll: true });
}

function listSections() {
  const parts = []; let group = null; rows = [];
  for (const card of cards) {
    if (!card.checkVisibility()) continue;
    if (card.dataset.group !== group) parts.push(make('b', { textContent: group = card.dataset.group }));
    const row = make('button', { type: 'button', onclick: () => go(card, card) }, iconOf(card), titleOf(card));
    if (SWITCH[card.id]) row.append(make('i', { className: on(SWITCH[card.id]) ? 'on' : '', title: on(SWITCH[card.id]) ? 'On' : 'Off' }));
    rows.push({ card, row }); parts.push(row);
  }
  nav.replaceChildren(...parts);
  here = null; follow();
}

function follow() {
  if (!rows.length) return;
  const line = side.getBoundingClientRect().top + (narrow() ? 150 : 90);
  const end = innerHeight + scrollY >= document.documentElement.scrollHeight - 4;
  const now = end ? rows.at(-1) : rows.findLast(r => r.card.getBoundingClientRect().top <= line) || rows[0];
  if (now === here) return;
  here?.row.classList.remove('here'); here = now; now.row.classList.add('here');
  if (nav.scrollHeight > nav.clientHeight) nav.scrollTo({ top: now.row.offsetTop - nav.clientHeight / 2, behavior: smooth() });
}

/* ── Search: by the words on the page and by the names in CONFIG.h ──────────────────────────── */
let index = null;
function buildIndex() {
  index = [];
  for (const card of cards) {
    index.push({ card, target: card, label: titleOf(card), more: '' });
    for (const label of card.querySelectorAll('.field-label, .mode-head, summary, .fw-prompt')) {
      const box = label.closest('.flex.items-start') || label.parentElement, input = box.querySelector('[id^="cfg-"]');
      const text = [...label.childNodes].filter(n => !n.classList?.contains('tag')).map(n => n.textContent).join(' ').replace(/\s+/g, ' ').trim();
      if (text) index.push({ card, target: label, label: text, part: label.closest('.mode-box')?.querySelector('.mode-head').textContent.trim(), more: ((input?.id.slice(4) || '') + ' ' + (box.querySelector('.field-desc')?.textContent || '')).replace(/\s+/g, ' ') });
    }
  }
}
const reachable = e => e.card.checkVisibility() && (e.target.checkVisibility() || e.target.closest('details:not([open]), #fox-body'));

function search() {
  const q = find.value.trim().toLowerCase();
  if (!q) { listSections(); return; }
  if (!index) buildIndex();
  if (narrow()) unfold(true);
  const words = q.split(/\s+/), hits = [];
  for (const e of index) {
    const label = e.label.toLowerCase(), all = `${label} ${titleOf(e.card).toLowerCase()} ${(e.part || '').toLowerCase()} ${e.more.toLowerCase()}`;
    if (!words.every(w => all.includes(w)) || !reachable(e)) continue;
    hits.push({ ...e, rank: (label.startsWith(q) ? 0 : label.includes(q) ? 1 : e.more.toLowerCase().startsWith(q) ? 1 : words.every(w => label.includes(w)) ? 2 : 3) - (e.target === e.card ? .5 : 0) });
  }
  hits.sort((a, b) => a.rank - b.rank);
  rows = []; here = null;
  if (!hits.length) { nav.replaceChildren(make('p', { textContent: `Nothing found for “${find.value.trim()}”.` })); return; }
  nav.replaceChildren(...hits.slice(0, 30).map(e => {
    const at = e.label.toLowerCase().indexOf(words[0]), text = make('span');
    if (at < 0) text.append(e.label); else text.append(e.label.slice(0, at), make('mark', { textContent: e.label.slice(at, at + words[0].length) }), e.label.slice(at + words[0].length));
    if (e.target !== e.card) text.append(make('small', { textContent: titleOf(e.card) + (e.part && e.part !== e.label ? ', ' + e.part : '') }));
    return make('button', { type: 'button', onclick: () => go(e.target, e.card) }, iconOf(e.card), text);
  }));
}

/* ── Map of the flash memory: 64 pages on both microcontrollers ─────────────────────────────── */
class FlashMap {
  constructor(host) {
    this.host = host; this.canvas = make('canvas'); this.left = make('span'); this.right = make('span');
    this.canvas.setAttribute('aria-hidden', 'true');
    host.replaceChildren(this.canvas, make('p', {}, this.left, this.right));
    this.set({ state: 'empty', used: 0, percent: 0 });
    new ResizeObserver(() => this.wake()).observe(host);
    new MutationObserver(() => this.wake()).observe(document.documentElement, { attributeFilter: ['data-theme'] });
  }
  set(v) { Object.assign(this, v); this.since = performance.now(); this.wake(); }
  say(left, right = '') {
    for (const [el, text] of [[this.left, left], [this.right, right]]) el.replaceChildren(...text.split(/(\*[^*]+\*)/).map(t => t[0] === '*' ? make('b', { textContent: t.slice(1, -1) }) : t));
  }
  wake() { if (!this.busy) { this.busy = true; requestAnimationFrame(t => this.draw(t)); } }
  draw(t) {
    this.busy = false;
    const c = this.canvas, w = c.clientWidth, h = c.clientHeight, dpr = devicePixelRatio || 1;
    if (!w) return;
    if (c.width !== Math.round(w * dpr)) { c.width = Math.round(w * dpr); c.height = Math.round(h * dpr); }
    const css = getComputedStyle(this.host), ink = n => css.getPropertyValue(n).trim(), g = c.getContext('2d');
    const cols = h > 70 ? 16 : 32, lines = 64 / cols, gap = 3, cw = (w - gap * (cols - 1)) / cols, ch = (h - gap * (lines - 1)) / lines;
    const age = calm.matches ? 9 : (t - this.since) / 1000, moving = ['build', 'unlock'].includes(this.state) || age < 1.2;
    g.setTransform(dpr, 0, 0, dpr, 0, 0); g.clearRect(0, 0, w, h);
    const reach = this.percent / 100 * this.used;
    for (let i = 0; i < 64; i++) {
      let color = '--border', alpha = 1;
      if (this.state === 'build') { color = '--signal'; alpha = calm.matches ? .3 : .12 + .88 * Math.max(0, Math.sin(i / 64 * 5 - t / 420)) ** 6; }
      else if (this.state === 'unlock') { color = '--bad'; alpha = calm.matches ? .4 : .25 + .3 * Math.sin(t / 300) ** 2; }
      else if (i < this.used) {
        color = this.state === 'erase' ? (i < reach ? '--border' : '--border-strong') : this.state === 'write' ? (i < reach ? '--signal' : '--border')
          : this.state === 'verify' ? (i < reach ? '--good' : '--signal') : this.state === 'done' ? '--good' : this.state === 'failed' ? '--bad' : '--signal';
        if (this.state === 'size') alpha = Math.min(1, Math.max(.08, age * 4 - i / 16));         // the pages fill from the first to the last
      }
      g.globalAlpha = 1; g.fillStyle = ink('--border'); this.cell(g, i, cols, cw, ch, gap);
      g.globalAlpha = alpha; g.fillStyle = ink(color); this.cell(g, i, cols, cw, ch, gap);
    }
    if (moving && !(calm.matches && this.state !== 'size') && !document.hidden) this.wake();
    else if (moving && document.hidden) setTimeout(() => this.wake(), 600);
  }
  cell(g, i, cols, w, h, gap) { g.beginPath(); g.roundRect((i % cols) * (w + gap), Math.floor(i / cols) * (h + gap), w, h, 3); g.fill(); }
}

const kb = n => String(n).replace(/\B(?=(\d{3})+$)/g, ' ');
let buildMap, flashMap, size = null, ram = '';

/* ── Bar at the bottom ──────────────────────────────────────────────────────────────────────── */
let job = null, ticker = null;
function dock() {
  const state = $('dock-state'), b = t => make('b', { textContent: t }), is4x4 = currentPlatform === 'RSM4x4', busy = job && ['queued', 'running'].includes(job.state);
  $('dock-4x4').setAttribute('aria-pressed', is4x4); $('dock-4x2').setAttribute('aria-pressed', !is4x4);
  $('dock-compile').disabled = !!busy;
  $('dock-flash').hidden = job?.state !== 'done';
  const parts = [];
  if (busy) parts.push(b(job.state === 'queued' ? 'Waiting in the queue' : 'Compiling'), job.detail ? `, ${job.detail}` : `, ${Math.round((Date.now() - job.since) / 1000)} s`);
  else if (job?.state === 'failed') parts.push(make('span', { className: 'bad', textContent: 'The build has failed. The reason is in the log.' }));
  else if (job?.state === 'done') parts.push(b('The firmware is ready.'), ' Flash it from the browser or download the file.');
  else if (!loadedFwVersion) parts.push('First load the firmware source.');
  else if (on('foxHuntMode')) parts.push(b('Fox hunt'), ', a beacon for direction finding');
  else if (on('weatherStationMode')) parts.push(b('Weather station'), ...(on('aprsEnable') ? [`, APRS report every ${every(num('stationReportInterval'))}`] : ', values only on the cable'));
  else {
    const list = Object.entries(modes);
    if (!list.length) parts.push('No radio mode is switched on.');
    list.forEach(([id, m], i) => parts.push(i ? ', ' : '', b(MODES[id].name), id === 'pip' && !m.period ? '' : ` every ${every(m.period)}`));
    if (list.length && is4x4) parts.push(`. About ${$('power-avg-value').textContent.replace('~', '')} on average`);
  }
  state.replaceChildren(...parts.flat());
}

/* ── Start ──────────────────────────────────────────────────────────────────────────────────── */
function refresh() { drawSchedule(); dock(); if (!find.value) listSections(); }

let started = false;
export function show() {
  if (started) { refresh(); return; }
  started = true;
  buildMap = new FlashMap($('compile-map')); flashMap = new FlashMap($('flash-map'));

  find.addEventListener('input', search);
  find.addEventListener('keydown', e => {
    if (e.key === 'Escape') { find.value = ''; search(); unfold(false); }
    if (e.key === 'Enter' && find.value) nav.querySelector('button')?.click();
  });
  menu.addEventListener('click', () => { find.value = ''; listSections(); unfold(!side.classList.contains('open')); });
  document.addEventListener('keydown', e => {
    if (e.key !== '/' || e.ctrlKey || e.metaKey || !find.checkVisibility() || e.target.closest('input, select, textarea') || document.querySelector('.dialog-back:not(.hidden), #guide')) return;
    e.preventDefault(); find.focus();
  });
  document.addEventListener('pointerdown', e => { if (!e.target.closest('.fw-side')) unfold(false); });
  let queued = false;
  addEventListener('scroll', () => { if (!queued) { queued = true; requestAnimationFrame(() => { queued = false; follow(); }); } }, { passive: true });
  addEventListener('resize', follow);

  document.addEventListener('cfg-changed', refresh);
  $('sec-timing').addEventListener('input', () => { drawSchedule(); dock(); });
  document.addEventListener('job-state', ({ detail: { state, detail } }) => {
    const first = !job || job.state !== state;
    job = { state, detail, since: first && state === 'running' ? Date.now() : job?.since ?? Date.now() };
    if (first) {
      clearInterval(ticker);
      if (state === 'queued' || state === 'running') { size = null; ram = ''; buildMap.set({ state: 'build', used: 64 }); buildMap.say(state === 'queued' ? 'Waiting for the compiler' : 'Compiling'); ticker = setInterval(dock, 1000); }
      if (state === 'failed') { buildMap.set({ state: 'empty' }); buildMap.say('No firmware'); }
      if (state === 'done') {
        if (size) { buildMap.set({ state: 'size', used: Math.ceil(size.bytes / size.max * 64) }); buildMap.say(`*${kb(size.bytes)}* of ${kb(size.max)} bytes of flash, ${size.percent} %`, ram); }
        else { buildMap.set({ state: 'done', used: 64 }); buildMap.say('Compiled'); }
        $('flash-map').classList.add('hidden');
      }
    }
    dock();
  });
  document.addEventListener('job-log', ({ detail: line }) => {
    let m = /Sketch uses (\d+) bytes \((\d+)%\).*?Maximum is (\d+)/.exec(line);
    if (m) size = { bytes: +m[1], percent: +m[2], max: +m[3] };
    m = /Global variables use (\d+) bytes.*?Maximum is (\d+)/.exec(line);
    if (m) ram = `RAM ${kb(m[1])} of ${kb(m[2])} bytes`;
  });

  // steps of the flasher
  let begun = false;                       // something in the sonde has been changed
  const used = () => size ? Math.ceil(size.bytes / size.max * 64) : 64;
  $('webusb-log').addEventListener('progress-step', ({ detail: { step, percent } }) => {
    begun = true;
    const state = /^Eras/.test(step) ? 'erase' : /^Verif/.test(step) ? 'verify' : 'write';
    if (flashMap.state !== state || percent !== flashMap.percent) { flashMap.set({ state, percent, used: used() }); flashMap.say(`*${{ erase: 'Erasing', verify: 'Verifying', write: 'Writing' }[state]}*`, `${percent} %`); }
  });
  document.addEventListener('fw-flash', ({ detail: { state } }) => {
    $('flash-map').classList.remove('hidden');
    if (state === 'start') { flashMap.set({ state: 'erase', percent: 0, used: used() }); flashMap.say('Connecting'); }
    if (state === 'unlock') { flashMap.set({ state: 'unlock' }); flashMap.say('*Removing the protection*, the memory is erased'); }
    if (state === 'ok') { flashMap.set({ state: 'done', percent: 100, used: used() }); flashMap.say('*Written and verified*', size ? `${kb(size.bytes)} bytes` : ''); }
    if (state === 'start') begun = false;
    if (state === 'unlock') begun = true;
    if (state === 'err' && begun) { flashMap.set({ state: 'failed', used: used() }); flashMap.say('*Not finished*'); }
    if (state === 'err' && !begun) { flashMap.set({ state: 'empty' }); flashMap.say('Nothing was written'); }      // the sonde is as it was
  });
  refresh();
}
