'use strict';

// ── Event wiring ────────────────────────────────────────────────────────────────
// The Content-Security-Policy forbids inline handlers (onclick="..."), because that is
// what injected HTML would use. Controls carry data-on-click="fn(arg)" instead: one call to
// a global function with at most one argument - 'text', a number, this, this.value or
// event. It is parsed, never evaluated, and only for the markup present at page load.
const UI_EVENTS  = ['click', 'change', 'input', 'keydown'];
const UI_CALL_RE = /^(\w+)\((?:'([^']*)'|(\d+)|(this)|(this\.value)|(event))?\)$/;

function wireUiEvents() {
  UI_EVENTS.forEach(type => {
    document.querySelectorAll(`[data-on-${type}]`).forEach(el => {
      const m = UI_CALL_RE.exec(el.getAttribute(`data-on-${type}`));
      if (!m) { console.error('Bad handler', el); return; }
      const [, name, text, num, self, value, ev] = m;
      el.addEventListener(type, e => {
        if (text !== undefined) window[name](text);
        else if (num)   window[name](Number(num));
        else if (self)  window[name](el);
        else if (value) window[name](el.value);
        else if (ev)    window[name](e);
        else            window[name]();
      });
    });
  });
}

const emit = (type, detail) => document.dispatchEvent(new CustomEvent(type, { detail }));
// A message with its meaning: true = good, false = bad, null = neutral
function say(el, text, ok = null) {
  el.textContent = text;
  el.classList.remove('hidden', 'good', 'bad', 'wait');
  el.classList.add('say', ok === true ? 'good' : ok === false ? 'bad' : 'wait');
}

function hideModal(id) { document.getElementById(id).classList.add('hidden'); }
function uppercaseInput(el) { el.value = el.value.toUpperCase(); }
function aprsTableInput(el) { el.value = el.value.toUpperCase().replace(/[^\/0-9A-Z]/g, ''); }
function aprsCallInput(el) { el.value = el.value.toUpperCase().replace(/[^A-Z0-9]/g, ''); }
function soundingCallInput(el) { el.value = el.value.toUpperCase().replace(/[^A-Z0-9-]/g, ''); }
function horusCallInput(el) { el.value = el.value.replace(/[^A-Za-z0-9\/-]/g, ''); }
function factorySerialInput(el) { uppercaseInput(el); factoryCalDirty(); }
function captchaKeydown(e) { if (e.key === 'Enter') submitCaptcha(); }
function pickSettingsFile() { document.getElementById('settings-file-input').click(); }
function startCompileSelected() { startCompile(currentPlatform); }
function scrollToVerify(e) {
  e.preventDefault();
  document.getElementById('verify-card').scrollIntoView({ behavior: 'smooth', block: 'center' });
}

// ── Pages ───────────────────────────────────────────────────────────────────────
// Every page has an address, so that it can be linked to and the Back button works.
const ASSETS = new URL(document.documentElement.dataset.assets, document.baseURI).href;   // the address of the static files, with their version
const PAGES = { home: ['', 'RS41-NFW - Versatile Radiosonde Firmware'], fw: ['builder', 'Firmware Builder - RS41-NFW'],
  gcs: ['ground-control', 'Ground Control - RS41-NFW'], guides: ['guides', 'Guides - RS41-NFW'], sounding: ['sounding', 'Sounding Protocol - RS41-NFW'],
  sonde: ['sonde', 'Your sonde - RS41-NFW'] };
let currentPage = null, nextPage = null;   // the browser changes the page a moment later, with an effect

function switchApp(app) {
  const address = PAGES[app][0], url = location.pathname + location.search + (address && '#' + address);
  if (location.hash.slice(1) !== address) history.pushState(null, '', url);
  showPage(app);
}

function showPage(app) {
  if (app === nextPage) { window.scrollTo(0, 0); return; }
  nextPage = app;
  const change = () => {
    if (app !== nextPage || app === currentPage) return;   // another page was chosen in the meantime
    currentPage = app;
    emit('page', app);           // before anything is hidden: Ground Control may have the form of the builder
    for (const name in PAGES) {
      document.getElementById('app-' + name).classList.toggle('hidden', name !== app);
      const tab = document.getElementById('sw-btn-' + name);
      if (!tab) continue;        // the page of a sonde is only for phones that have read one
      tab.classList.toggle('sw-active', name === app);
      name === app ? tab.setAttribute('aria-current', 'page') : tab.removeAttribute('aria-current');
    }
    document.documentElement.dataset.app = app;
    document.title = PAGES[app][1];
    window.scrollTo(0, 0);
    if (app === 'home') { hints(); load('home').then(m => m.open()); }
    if (app === 'guides') loadGuides().then(m => m.list());
    if (app === 'gcs') load('ground').then(m => m.open());
    if (app === 'sounding') load('sounding').then(m => m.open());
    if (app === 'sonde') load('sonde').then(m => m.open());
    if (app === 'fw') { load('builder').then(m => m.show()); pollQueue(); }
  };
  if (document.startViewTransition && currentPage && !document.hidden) document.startViewTransition(change).ready.catch(() => {});   // a slow computer skips the effect
  else change();
}

// The 3D parts of the page come only when they are needed. What the home page is made of is asked for at once,
// not one file after another: the sonde is there sooner.
const load = name => import(`${ASSETS}/ui/${name}.js`);
function hints() {
  const add = (href, more) => document.head.append(Object.assign(document.createElement('link'), { href: `${ASSETS}/${href}`, ...more }));
  if (document.querySelector('link[rel=modulepreload]')) return;
  for (const name of ['vendor/three/three.js', 'ui/models.js', 'ui/stage.js', 'ui/sky.js', 'ui/radio.js']) add(name, { rel: 'modulepreload' });
  add('models/sonde.bin', { rel: 'preload', as: 'fetch', crossOrigin: 'anonymous' });
}
let guides = null;
const loadGuides = () => load('guides').then(m => guides = m);
function openGuide(id) { loadGuides().then(m => m.show(id)); }

// #builder, #ground-control, #sounding, #sounding/<code of a session>, #guides, #guides/<name>, #sonde/<what a phone has read from a sonde>
function followAddress() {
  if (keepSonde() && currentPage === 'sonde') load('sonde').then(m => m.open());      // read again
  const [page, guide] = location.hash.slice(1).split('/');
  if (page === 'guides' && guide) {           // a guide opens over the page that is there
    if (!currentPage) showPage('guides');
    openGuide(guide);
    return;
  }
  guides?.close();
  const app = Object.keys(PAGES).find(name => PAGES[name][0] === page) || 'home';
  if (app !== nextPage) showPage(app);
  else if (page === 'sounding' && guide) load('sounding').then(m => m.open());        // the code of a session
}
window.addEventListener('popstate', followAddress);

// Text for a place where HTML is expected
function esc(s) {
  return String(s).replace(/&/g,'&amp;').replace(/</g,'&lt;').replace(/>/g,'&gt;')
                  .replace(/"/g,'&quot;').replace(/'/g,'&#39;');
}

let currentPlatform = 'RSM4x4';
let currentJobId = null;
let loadedFwVersion = null;   // e.g. 'v68' - the firmware version currently loaded in the builder
let pollTimer = null;
let configDirty = false;   // the user has changed something since the settings were loaded

function setPlatform(p) {
  currentPlatform = p;
  document.getElementById('plat-4x4').className = 'platform-btn' + (p==='RSM4x4' ? ' active-4x4' : '');
  document.getElementById('plat-4x2').className = 'platform-btn' + (p==='RSM4x2' ? ' active-4x2' : '');
  const lbl = document.getElementById('compile-btn-platform');
  if (lbl) lbl.textContent = p;
  updateGpsModeOptions();
  updateM10Visibility();
  updateSensorCalVisibility();
  // Show/hide every Firmware Builder option flagged "RSM4x4 only" (whole sections like
  // Horus V2, RTTY, Morse, Low-Altitude Fast-TX, and individual fields) to match the
  // SELECTED board. The live Ground Control dashboard (#app-gcs) is handled separately -
  // it follows the board reported in the telemetry frame, not this builder selection.
  const is4x4 = (p === 'RSM4x4');
  document.querySelectorAll('#app-fw .rsm4x4-only').forEach(el => { el.style.display = is4x4 ? '' : 'none'; });
  updatePowerEstimate();   // recompute (or skip on RSM4x2) the power-draw estimate for the new board
  updateStationUI();
  updateProfiles();
  emit('cfg-changed');
}

// GPS operation modes differ by board: mode 3 (Intelligent M10) is RSM4x4-only,
// mode 2 (standard power-save) is RSM4x2-only. Show only the modes the selected
// board supports, and snap the selection to a valid mode if the current one
// becomes unavailable.
// Field map for each pre-defined GNSS configuration. Options that do not exist
// on the selected board are simply ignored when applied or detected.
function gnssPresetValues(name) {
  const common = { gpsOperationMode: '2', ubloxGpsAirborneMode: true, gpsDynamicModel: '6',
                   improvedGpsPerformance: true, disableGpsImprovementInFlight: true,
                   m10SuperS: true, gpsQzssEnable: false };
  // NOTE: m10CyclicTracking is set per-preset, not in common, because it is only PSM-legal
  // with B1I/GLONASS + SBAS off. "accurate" runs B1C + SBAS, so it must keep cyclic OFF;
  // "efficient" runs GLONASS-only + SBAS off, so it can (and does) use cyclic tracking.
  if (name === 'accurate')       // fight for every satellite, all augmentation on, no shedding
    return Object.assign({}, common, { gpsUpdateRateHz: '2', gpsTrackingProfile: '0',
        gpsSecondaryGnss: '0', gpsSbasEnable: true, gpsAssistNowAutonomous: true,
        gpsSpoofingDetection: true, gpsHardwareJammingMonitor: true,
        m10ConstellationOptimization: false, m10AggressiveOpt: false,
        m10CyclicTracking: false, m10CyclicPeriodSec: '10' });
  if (name === 'efficient')      // lowest power: slow update, high masks, aggressive shedding
    return Object.assign({}, common, { gpsUpdateRateHz: '1', gpsTrackingProfile: '2',
        gpsSecondaryGnss: '2', gpsSbasEnable: false, gpsAssistNowAutonomous: false,
        // Jamming + spoofing monitors stay ON: they only poll status the receiver already
        // computes (MON-RF / NAV-STATUS), so the power cost is negligible and the safety
        // awareness is worth keeping even in the lowest-power profile.
        gpsSpoofingDetection: true, gpsHardwareJammingMonitor: true,
        m10ConstellationOptimization: true, m10AggressiveOpt: true,
        m10CyclicTracking: true, m10CyclicPeriodSec: '15' });
  return null;
}

// Which pre-defined profile (if any) the current form matches; '' = custom.
function detectGnssPreset() {
  for (const name of ['accurate', 'efficient']) {
    const p = gnssPresetValues(name); let match = true;
    for (const id in p) {
      const el = document.getElementById('cfg-' + id);
      if (!el) continue;   // option not present on this board - ignore
      if (el.type === 'checkbox') { if (el.checked !== !!p[id]) { match = false; break; } }
      else if (String(el.value) !== String(p[id])) { match = false; break; }
    }
    if (match) return name;
  }
  return '';
}

function applyGnssPreset(name) {
  const p = gnssPresetValues(name);
  if (!p) return;
  for (const id in p) {
    const el = document.getElementById('cfg-' + id);
    if (!el) continue;
    if (el.type === 'checkbox') el.checked = !!p[id]; else el.value = p[id];
  }
  disableCyclicIfConflict();   // safety net: never leave cyclic tracking on with B1C/SBAS
  cfgChanged();   // re-syncs the dropdown via detectGnssPreset
  if (typeof gpsModeChanged === 'function') gpsModeChanged();
}

function updateGpsModeOptions() {
  // Mode 2 (NFW Intelligent GNSS Algorithms) now applies to both boards, and the
  // old RSM4x4-only mode 3 has been folded into it, so there is nothing to hide.
  const sel = document.getElementById('cfg-gpsOperationMode');
  if (!sel) return;
  if (sel.value === '3') sel.value = '2';   // migrate any old saved config
}

// The M10-only algorithm block applies on RSM4x4 in operation mode 2; hide it
// otherwise (RSM4x2 has no equivalent knobs) so it does not imply it does anything.
function updateM10Visibility() {
  const m10 = document.getElementById('m10-section');
  if (!m10) return;
  const mode = document.getElementById('cfg-gpsOperationMode')?.value;
  m10.style.display = (currentPlatform === 'RSM4x4' && mode === '2') ? '' : 'none';
}

function toggleCheck(id) {
  const el = document.getElementById(id);
  if (el.disabled) return;
  el.checked = !el.checked;
  el.dispatchEvent(new Event('change'));   // the same as clicking the switch itself
}

function cfgField(key) { return document.getElementById('cfg-' + key); }
function cfgOn(key)    { return cfgField(key).checked; }

// ── Profiles ──
// The settings that depend on what the sonde is used for. Changing from one profile to another leaves nothing
// of the first one behind. A function gets the present value and returns the new one.
function profileValues(name) {
  const flight = {
    ...gnssPresetValues('accurate'),
    weatherStationMode: false, foxHuntMode: false,
    pipTimeSyncSeconds: 15, horusV3TimeSyncSeconds: 15, horusTimeSyncSeconds: 15, aprsTimeSyncSeconds: 30, rttyTimeSyncSeconds: 15, morseTimeSyncSeconds: 15,
    aprsSsid: v => v === '13' ? '11' : v,             // 13 = weather station, 11 = balloon
    xdataPortMode: v => v === '4' ? '1' : v,
    sensorBoomPowerSaving: false, referenceHeating: true, humidityModuleHeating: true,
    dataRecorderEnable: true, ultraPowerSaveAfterLanding: false,
  };
  if (name === 'flight') return flight;
  if (name === 'endurance') return {
    ...flight, ...gnssPresetValues('efficient'),
    pipTimeSyncSeconds: 30, horusV3TimeSyncSeconds: 60, horusTimeSyncSeconds: 60, aprsTimeSyncSeconds: 120, rttyTimeSyncSeconds: 60, morseTimeSyncSeconds: 60,
    sensorBoomPowerSaving: true, referenceHeating: false, humidityModuleHeating: false,
    dataRecorderEnable: false, ultraPowerSaveAfterLanding: true,
  };
  return {
    ...gnssPresetValues('accurate'), gpsDynamicModel: 2,   // the receiver knows that it does not move
    gpsOperationMode: v => v === '0' ? '0' : '2',     // keep a position entered by hand
    weatherStationMode: true, foxHuntMode: false, aprsEnable: true, xdataPortMode: 4,
    aprsSsid: v => v === '11' ? '13' : v,
    referenceHeating: true, humidityModuleHeating: true,
  };
}

// What the profile would change in the form: [element, new value]. Leaves out what this board does not have.
function profileChanges(name) {
  const changes = [], values = profileValues(name);
  for (const key in values) {
    const el = cfgField(key);
    if (!el || el.disabled || (currentPlatform !== 'RSM4x4' && el.closest('.rsm4x4-only, #m10-section'))) continue;
    const now = el.type === 'checkbox' ? el.checked : el.value;
    const to  = typeof values[key] === 'function' ? values[key](now) : el.type === 'checkbox' ? values[key] : String(values[key]);
    if (to !== now) changes.push([el, to]);
  }
  return changes;
}

let profileUndo = [];   // [element, value before]

function setFields(changes) {
  return changes.map(([el, to]) => {
    const before = el.type === 'checkbox' ? el.checked : el.value;
    if (el.type === 'checkbox') el.checked = to; else el.value = to;
    return [el, before];
  });
}

function clearProfileMarks() { document.querySelectorAll('.just-set').forEach(el => el.classList.remove('just-set')); }

function applyProfile(name) {
  const changes = profileChanges(name);
  clearProfileMarks();
  profileUndo = setFields(changes);
  cfgChanged();
  changes.forEach(([el]) => (el.closest('.toggle, .unit-wrap') || el).classList.add('just-set'));
  const title = document.querySelector(`#profile-${name} .text-base`).textContent;
  document.getElementById('profile-status-text').textContent = changes.length
    ? `${changes.length} setting${changes.length > 1 ? 's' : ''} changed for “${title}”. They have a green frame below.`
    : `All settings match “${title}” already.`;
  document.querySelector('#profile-status button').classList.toggle('hidden', !changes.length);
  document.getElementById('profile-status').classList.remove('hidden');
}

function undoProfile() {
  clearProfileMarks();
  setFields(profileUndo);
  profileUndo = [];
  document.getElementById('profile-status').classList.add('hidden');
  cfgChanged();
}

// Marks the profile that the form follows: the station, or the flight profile with the fewest differences.
function updateProfiles() {
  const diff = { flight: 0, endurance: 0, station: 0 };
  for (const name in diff) diff[name] = profileChanges(name).length;
  const active = cfgOn('weatherStationMode') ? 'station' : diff.endurance < diff.flight ? 'endurance' : 'flight';
  for (const name in diff) {
    const tile = document.getElementById('profile-' + name), n = diff[name];
    tile.classList.toggle('active', name === active);
    tile.querySelector('.profile-state').textContent = name !== active ? 'Use this profile'
      : n ? `In use, ${n} setting${n > 1 ? 's' : ''} changed by you` : 'In use';
  }
}

// ── Weather station and fox hunt: one or the other ──
function exclusiveModeChanged(el) {
  const other = cfgField(el.id === 'cfg-foxHuntMode' ? 'weatherStationMode' : 'foxHuntMode');
  const off = [];
  if (el.checked && other.checked) {
    other.checked = false;
    off.push(other.id === 'cfg-foxHuntMode' ? 'Fox hunt' : 'Weather station');
  }
  const port = cfgField('xdataPortMode');
  if (el.checked && port.value === '3') {
    port.value = el.id === 'cfg-foxHuntMode' ? '1' : '4';
    off.push('the ozone interface on the cable port');
  }
  cfgChanged();
  if (off.length) showAdvisory({
    title: 'Only one of them can be on', confirmText: 'OK', hideCancel: true,
    html: `Switched off: ${off.join(' and ')}.`,
  });
}

// Puts a number that the firmware would refuse back into its limits.
function limitedChanged(el) {
  const n = Math.round(parseFloat(el.value));
  el.value = Number.isFinite(n) ? Math.min(Math.max(n, +el.min), +el.max) : el.defaultValue;
  const spread = cfgField('stationReportSpread'), most = Math.floor(cfgField('stationReportInterval').value / 2);
  if (spread.value > most) spread.value = most;
  cfgChanged();
}

function xdataModeChanged() {
  const port = cfgField('xdataPortMode');
  if ((cfgOn('weatherStationMode') || cfgOn('foxHuntMode')) && port.value === '3') {
    port.value = cfgOn('foxHuntMode') ? '1' : '4';
    showAdvisory({
      title: 'Only for flights', confirmText: 'OK', hideCancel: true,
      html: 'The OIF411 (mode 3) works only in flight. A weather station or a fox hunt can use the cable port in another mode.',
    });
  }
  cfgChanged();
}

function stationPositionMissing() {
  return cfgField('gpsOperationMode').value === '0' && !(parseFloat(cfgField('gpsLat').value) || parseFloat(cfgField('gpsLong').value));
}

function enterStationPosition() {
  cfgField('gpsOperationMode').value = '0';
  cfgChanged();
  document.getElementById('static-position').scrollIntoView({ behavior: 'smooth', block: 'center' });
  cfgField('gpsLat').focus({ preventScroll: true });
}

// What the station will do with the present settings, line by line, with a mark on what needs attention.
function updateStationUI() {
  const on = cfgOn('weatherStationMode'), val = key => cfgField(key).value, port = val('xdataPortMode');
  document.getElementById('app-fw').classList.toggle('station-mode', on);
  document.getElementById('list-interval-row').style.display = port === '4' ? '' : 'none';
  if (!on) return;

  const lines = [];
  const line = (ok, html) => lines.push(`<li${ok ? '' : ' class="warn"'}><span>${html}</span></li>`);
  const every = s => s % 60 ? `${s} s` : `${s / 60} min`;

  if (cfgOn('aprsEnable')) {
    const call = val('aprsCall');
    line(call !== 'N0CALL' && call !== '', `<strong>Radio:</strong> APRS weather report from ${esc(call)}-${esc(val('aprsSsid'))} on ${esc(val('aprsFreqTable'))} MHz every ${esc(every(val('stationReportInterval')))}`
      + (call === 'N0CALL' || call === '' ? '. Enter your callsign in section 7' : ''));
  } else {
    line(port !== '0', '<strong>Radio:</strong> silent' + (port === '0' ? '. The cable port is off as well, so nothing leaves the sonde' : ''));
  }

  if (val('gpsOperationMode') !== '0')  line(true, '<strong>Position:</strong> from the GNSS receiver, which is on only for the first minutes. For an exact pressure enter the position and altitude by hand in section 14');
  else if (stationPositionMissing())    line(!cfgOn('aprsEnable'), '<strong>Position:</strong> not entered' + (cfgOn('aprsEnable') ? '. Nothing is transmitted without it: fill in section 14' : ''));
  else                                  line(true, `<strong>Position:</strong> ${esc(val('gpsLat'))}, ${esc(val('gpsLong'))}, ${esc(val('gpsAlt'))} m above sea level`);

  if (!cfgOn('sensorBoomEnable'))              line(false, '<strong>Temperature and humidity:</strong> none, the sensor boom is off in section 15');
  else if (val('sensorCalibrationMode') === '2') line(true, '<strong>Temperature and humidity:</strong> averages of the last minute, with the factory calibration');
  else if (cfgOn('autoTemperatureCalibration')) line(false, '<strong>Temperature:</strong> with every start, also after a power cut, the station would take the air around it for the temperature entered in section 16. Switch the automatic calibration off there and enter both scales by hand, or use the factory calibration');
  else                                         line(true, '<strong>Temperature and humidity:</strong> averages of the last minute, with the NFW calibration');

  if (val('pressureMode') === '1') line(true, '<strong>Pressure:</strong> from the RPM411, reduced to sea level');
  else                             line(true, '<strong>Pressure:</strong> none, only an RPM411 can measure it here');

  if (port === '4')      line(true, `<strong>Cable:</strong> a line of values every ${esc(val('xdataListInterval') / 1000)} s`);
  else if (port === '1') line(true, '<strong>Cable:</strong> telemetry for Ground Control');
  else                   line(true, '<strong>Cable:</strong> off. The station measures only for two minutes before each report, which saves the battery');

  document.getElementById('station-summary').innerHTML = lines.join('');
}

function toggleSection(id) {
  const el = document.getElementById(id), show = el.style.display === 'none', button = document.querySelector(`[aria-controls="${id}"]`);
  el.style.display = show ? 'block' : 'none';
  button.textContent = show ? 'Hide' : 'Show';
  button.setAttribute('aria-expanded', show);
}

function cfgChanged() {
  configDirty = true;
  // Keep the pre-defined-settings dropdown showing whichever profile (if any) the
  // current form matches, so it reflects reality after any edit or preset apply.
  { const gp = document.getElementById('gnss-preset'); if (gp && typeof detectGnssPreset === 'function') gp.value = detectGnssPreset(); }
  const mode = parseInt(document.getElementById('cfg-xdataPortMode')?.value ?? '1', 10);
  const oifSec = document.getElementById('oif411-fw-section');
  if (oifSec) oifSec.style.display = (mode === 3) ? '' : 'none';
  updateCalVisibility();
  updateM10Visibility();
  applyBoomDependentUI();
  updateSensorCalVisibility();   // hide/show the calibration section with the sensor-boom toggle
  updatePowerEstimate();         // refresh the RSM4x4 power-draw estimate from the new settings
  updateStationUI();
  updateProfiles();
  emit('cfg-changed');
}

// Estimated power draw (RSM4x4 only). Rough continuous current at 3 V across the factory
// battery terminals, summed from the subsystems each setting turns on. Base figures come
// from bench measurements; this is a guide, not a spec (temperature, battery internal
// resistance and satellite conditions all move it). The radio's transmit draw is called
// out separately in the UI because it is only drawn during each packet, not continuously.
function updatePowerEstimate() {
  if (currentPlatform !== 'RSM4x4') return;   // the box is hidden on RSM4x2 anyway
  const chk = id => { const el = document.getElementById(id); return !!(el && el.checked); };
  const val = id => { const el = document.getElementById(id); return el ? String(el.value) : ''; };

  let mA = 48;                     // base PCB: GPS off, no sensors, no heaters
  const parts = ['base 48'];

  if (val('cfg-pressureMode') === '1')  { mA += 23; parts.push('RPM411 +23'); }   // RPM411 barometer connected
  // A weather station with the cable port off measures and heats only for two minutes before each report.
  const station = chk('cfg-weatherStationMode');
  const share = station && val('cfg-xdataPortMode') === '0' ? Math.min(1, 120 / (parseFloat(val('cfg-stationReportInterval')) || 600)) : 1;
  const add = (on, current, name) => { const c = Math.round(current * share); if (on) { mA += c; parts.push(`${name} +${c}`); } };
  add(chk('cfg-sensorBoomEnable'), 5, 'boom');
  add(chk('cfg-humidityModuleHeating'), 22, 'hum-heat');
  add(chk('cfg-referenceHeating'), 22, 'ref-heat');

  const gpsMode = station ? '0' : val('cfg-gpsOperationMode');   // a station needs its receiver only in the first minutes
  if (gpsMode === '1')      { mA += 45; parts.push('GPS always-on +45'); }
  else if (gpsMode === '2') {
    // Cyclic tracking is the defining power-saver of the energy-efficient profile; with it
    // on the M10 sleeps between fixes, so the intelligent tier draws noticeably less.
    if (chk('cfg-m10CyclicTracking')) { mA += 25; parts.push('GPS efficient +25'); }
    else                              { mA += 32; parts.push('GPS intelligent +32'); }
  }
  // gpsMode '0' (GNSS disabled) adds nothing.
  // 0.37 s in every second, with the currents by power level as in ui/power.js
  if (chk('cfg-soundingEnable') && chk('cfg-radioEnablePA') && !station && !chk('cfg-foxHuntMode'))
    add(true, .37 * ([35, 37, 39, 42, 47, 53, 62, 75][val('cfg-soundingRadioPower')] ?? 75), 'NFW Sounding');

  const avg = document.getElementById('power-avg-value');
  if (avg) avg.textContent = '~' + mA + ' mA';
  const time = document.getElementById('power-hours');
  load('power').then(m => { time.textContent = '~' + Math.round(m.hours(mA)) + ' h'; }, () => {});
  const bd = document.getElementById('power-breakdown');
  if (bd) bd.textContent = parts.join('  ') + '  =  ~' + mA + ' mA';

  // Startup humidity-heating spike: only when the humidity self-check (factory mode) or the
  // zero-RH calibration (NFW mode) is actually enabled, and the boom + humidity module are on.
  const calMode = val('cfg-sensorCalibrationMode');
  const startupRuns = chk('cfg-sensorBoomEnable') && chk('cfg-humidityModuleEnable') && (
        (calMode === '2' && chk('cfg-factoryHumidityCheck')) ||
        (calMode === '1' && chk('cfg-zeroHumidityCalibration')));
  const srow = document.getElementById('power-startup-row');
  if (srow) srow.style.display = startupRuns ? '' : 'none';
}

// ── Advisory popups ─────────────────────────────────────────────────────────────
// One dialog for all questions about a setting. The new state is applied at once, the dialog
// offers to keep it or to go back. Loading a configuration never opens it. opts.icon is the
// name of an icon in index.html.
let advisoryConfirmCb = null, advisoryCancelCb = null;
// opts.html is inserted as HTML: pass any value that is not a literal through esc().
function showAdvisory(opts) {
  advisoryConfirmCb = opts.onConfirm || null;
  advisoryCancelCb  = opts.onCancel  || null;
  document.querySelector('#advisory-icon use').setAttribute('href', '#i-' + (opts.icon || 'info'));
  document.getElementById('advisory-title').textContent = opts.title;
  document.getElementById('advisory-body').innerHTML    = opts.html;
  document.getElementById('advisory-confirm').textContent = opts.confirmText || 'Continue';
  const cancel = document.getElementById('advisory-cancel');
  cancel.classList.toggle('hidden', !!opts.hideCancel);
  cancel.textContent = opts.cancelText || 'Cancel';
  document.getElementById('advisory-modal').classList.remove('hidden');
  document.getElementById(opts.hideCancel ? 'advisory-confirm' : 'advisory-cancel').focus();
}
function advisoryConfirm() {
  document.getElementById('advisory-modal').classList.add('hidden');
  const cb = advisoryConfirmCb; advisoryConfirmCb = advisoryCancelCb = null;
  if (cb) cb();
}
function advisoryCancel() {
  document.getElementById('advisory-modal').classList.add('hidden');
  const cb = advisoryCancelCb; advisoryConfirmCb = advisoryCancelCb = null;
  if (cb) cb();
}

// The heating card follows the sensor boom: with no boom fitted both heaters are
// pointless (nothing to warm, only wasted power), so they are switched off and locked,
// and a note explains why. Re-enabling the boom restores whatever the heaters were.
let heatingSnapshot = null;
function applyBoomDependentUI() {
  const boom = document.getElementById('cfg-sensorBoomEnable');
  const ref  = document.getElementById('cfg-referenceHeating');
  const hum  = document.getElementById('cfg-humidityModuleHeating');
  const note = document.getElementById('heating-boom-note');
  if (!boom || !ref || !hum) return;
  if (!boom.checked) {
    if (!heatingSnapshot) heatingSnapshot = { ref: ref.checked, hum: hum.checked };
    ref.checked = false; hum.checked = false;
    ref.disabled = true; hum.disabled = true;
    if (note) note.classList.remove('hidden');
  } else {
    if (heatingSnapshot) { ref.checked = heatingSnapshot.ref; hum.checked = heatingSnapshot.hum; heatingSnapshot = null; }
    ref.disabled = false; hum.disabled = false;
    if (note) note.classList.add('hidden');
  }
}

// Enabling private landing (discouraged - see the card copy).
function privateLandingToggle() {
  const el = document.getElementById('cfg-privateLandingModeEnable');
  cfgChanged();
  if (el.checked) {
    showAdvisory({
      icon: 'eye-off', title: 'Hide the landing?', confirmText: 'Switch it on',
      html: 'On the way down the sonde changes to private frequencies, and the public maps lose it. Other hunters cannot help you to find it then. '
          + 'A label with your contact details and a small reward usually brings a sonde back sooner.',
      onCancel: () => { el.checked = false; cfgChanged(); }
    });
  }
}

// Disabling the sensor boom (discouraged - it is cheap and very accurate).
function sensorBoomToggle() {
  const el = document.getElementById('cfg-sensorBoomEnable');
  cfgChanged();   // applyBoomDependentUI runs here and handles the heaters
  if (!el.checked) {
    showAdvisory({
      icon: 'thermometer', title: 'Switch the sensor boom off?', confirmText: 'Switch it off', cancelText: 'Keep it on',
      html: 'The sonde then measures no temperature and no humidity, and both heaters stay off. Do this only when no boom is fitted. It needs about 5 mA.',
      onCancel: () => { el.checked = true; cfgChanged(); }
    });
  }
}

// Disabling a heater - only worth flagging while the boom is actually fitted.
function heatingToggle(id) {
  const el   = document.getElementById(id);
  const boom = document.getElementById('cfg-sensorBoomEnable');
  cfgChanged();
  if (boom && boom.checked && !el.checked) {
    const isRef = id === 'cfg-referenceHeating';
    showAdvisory({
      icon: 'flame', title: isRef ? 'Switch the reference heating off?' : 'Switch the humidity heating off?', confirmText: 'Switch it off', cancelText: 'Keep it on',
      html: isRef
        ? 'It keeps the reference resistors and the reference capacitor on the board at a steady temperature. Without it, temperature and humidity get less accurate in the cold. '
          + 'Two AA cells last for a flight of about 18 h with it.'
        : 'It keeps the humidity sensor warmer than the air, so that no dew or ice forms on it. Without it the readings in clouds and after them are worse.',
      onCancel: () => { el.checked = true; cfgChanged(); }
    });
  }
}

// Pressure switched off: offer the calculated one, which needs no hardware.
function pressureModeChanged() {
  const el = document.getElementById('cfg-pressureMode');
  cfgChanged();
  if (el.value === '0' && !cfgOn('weatherStationMode')) {
    showAdvisory({
      icon: 'gauge', title: 'Fly without pressure?', confirmText: 'Without pressure', cancelText: 'Use mode 2',
      html: 'Mode 2 calculates the pressure from the GNSS altitude and the measured temperature, without additional hardware, usually to within 1 hPa. '
          + 'Mode 1 reads it from an RPM411 module, if your sonde has one.',
      onCancel: () => { el.value = '2'; cfgChanged(); }
    });
  }
}

// Enabling Horus V2 (discouraged - V3 is the same modem, better packet, no payload ID).
function horusV2Toggle() {
  const el = document.getElementById('cfg-horusEnable');
  cfgChanged();
  if (el.checked) {
    showAdvisory({
      icon: 'radio-tower', title: 'Do you need Horus V2?', confirmText: 'Switch it on', cancelText: 'Leave it off',
      html: 'Horus V3 uses the same modulation, sends more values and needs no payload ID. V2 is only for receivers that cannot decode V3 yet.',
      onCancel: () => { el.checked = false; cfgChanged(); }
    });
  }
}

// ---- M10 cyclic tracking (PSMCT) interlock ---------------------------------------------
// The u-blox M10 power-save modes do NOT support the BeiDou B1C signal and cannot process
// SBAS (integration manual). So cyclic tracking only runs with secondary GNSS = B1I (1) or
// GLONASS (2) AND SBAS off. These handlers keep both sides consistent: enabling cyclic
// tracking offers to switch B1C/SBAS off; turning B1C or SBAS back on switches cyclic
// tracking off. The firmware enforces the same rule at runtime as a fail-safe.
function cyclicTrackingConflict() {
  const sec  = document.getElementById('cfg-gpsSecondaryGnss');
  const sbas = document.getElementById('cfg-gpsSbasEnable');
  const b1c  = sec  && sec.value === '0';      // 0 = BeiDou B1C + GLONASS
  const sb   = !!(sbas && sbas.checked);
  return { b1c, sb, any: b1c || sb };
}

function cyclicTrackingToggle() {
  const cyc = document.getElementById('cfg-m10CyclicTracking');
  cfgChanged();
  if (!cyc.checked) return;
  const c = cyclicTrackingConflict();
  if (!c.any) return;
  const parts = [];
  if (c.b1c) parts.push('the secondary GNSS changes to GLONASS only');
  if (c.sb)  parts.push('SBAS goes off');
  showAdvisory({
    icon: 'satellite', title: 'Cyclic tracking excludes some satellites', confirmText: 'Switch it on', cancelText: 'Leave it off',
    html: 'While it saves power, the M10 receives neither BeiDou B1C nor SBAS. If you switch cyclic tracking on, ' + parts.join(' and ') + '. '
        + 'The position is more accurate without it.',
    onConfirm: () => {
      const sec  = document.getElementById('cfg-gpsSecondaryGnss');
      const sbas = document.getElementById('cfg-gpsSbasEnable');
      if (c.b1c && sec)  sec.value = '2';       // GLONASS only (drops B1C, keeps GLONASS)
      if (c.sb  && sbas) sbas.checked = false;
      cfgChanged();
    },
    onCancel: () => { cyc.checked = false; cfgChanged(); }
  });
}

// Turning B1C or SBAS back on while cyclic tracking is set disables cyclic tracking (it can
// no longer run). Returns true if it had to switch cyclic tracking off.
function disableCyclicIfConflict() {
  const cyc = document.getElementById('cfg-m10CyclicTracking');
  if (cyc && cyc.checked && cyclicTrackingConflict().any) { cyc.checked = false; return true; }
  return false;
}
function secondaryGnssChanged() {
  const turnedOff = disableCyclicIfConflict();
  cfgChanged();
  if (turnedOff) showAdvisory({
    icon: 'satellite', title: 'Cyclic tracking is off now', confirmText: 'OK', hideCancel: true,
    html: 'The M10 cannot receive BeiDou B1C while it saves power. For cyclic tracking choose BeiDou B1I or GLONASS only, with SBAS off.'
  });
}
function sbasToggle() {
  const turnedOff = disableCyclicIfConflict();
  cfgChanged();
  if (turnedOff) showAdvisory({
    icon: 'satellite', title: 'Cyclic tracking is off now', confirmText: 'OK', hideCancel: true,
    html: 'The M10 cannot use SBAS while it saves power. For cyclic tracking switch SBAS off again.'
  });
}

// Selecting more than 25 mW for a Horus mode (usually wasteful - 4FSK is very efficient).
// Shared by the Horus V3 and V2 power selects. 5 = 14 dBm (25 mW), 6 = 50 mW, 7 = 100 mW.
function horusPowerChanged(id) {
  const el = document.getElementById(id);
  cfgChanged();
  if (el.value === '6' || el.value === '7') {
    showAdvisory({
      icon: 'zap', title: 'More than 25 mW?', confirmText: 'Keep this power', cancelText: 'Use 25 mW',
      html: 'The narrow-band 4FSK of Horus is decoded even when the signal is very weak, so 25 mW is enough for a whole flight. More power mainly shortens the life of the batteries.',
      onCancel: () => { el.value = '5'; cfgChanged(); }
    });
  }
}

// GNSS mode 1 keeps the receiver of the RSM4x4 at full power for nothing: nudge towards mode 2.
// Mode 0 (stationary) is a deliberate different use case, so it is not flagged.
function gpsModeChanged() {
  const el = document.getElementById('cfg-gpsOperationMode');
  cfgChanged();
  if (currentPlatform === 'RSM4x4' && el.value === '1') {
    showAdvisory({
      icon: 'satellite', title: 'Mode 2 needs less power', confirmText: 'Use mode 1', cancelText: 'Use mode 2',
      html: 'Mode 1 keeps the M10 at full power for the whole flight. Mode 2, the NFW Intelligent GNSS Algorithms, tracks as well and adapts the power to the reception.',
      onCancel: () => { el.value = '2'; cfgChanged(); }
    });
  }
}

// The older board: ask once, because its firmware does not run on the newer one.
function selectPlatform(p) {
  if (p === 'RSM4x2' && currentPlatform !== 'RSM4x2') {
    showAdvisory({
      icon: 'circuit-board', title: 'Is it an RSM4x2 or RSM4x1?', confirmText: 'Yes, use RSM4x2', cancelText: 'Keep RSM4x4',
      html: 'The model is printed on the back of the board, inside the coil at its lower end. The firmware for one board does not run on the other. '
          + 'The RSM4x2 has an older GPS receiver and half of the flash memory, so Horus V2, RTTY and low-altitude fast transmission are not available on it.',
      onConfirm: () => setPlatform('RSM4x2'),
      onCancel:  () => {}   // stay on the current board
    });
    return;
  }
  setPlatform(p);
}

// Calibration section: show the auto method/ambient box vs the fixed scale
// depending on which calibration toggle is on, so the menu stays uncluttered.
function updateCalVisibility() {
  const autoTemp = document.getElementById('cfg-autoTemperatureCalibration');
  const autoHeat = document.getElementById('cfg-autoHumidityModuleTemperatureCorrection');
  const show = (id, on) => { const el = document.getElementById(id); if (el) el.style.display = on ? '' : 'none'; };
  if (autoTemp) { show('cal-auto-box', autoTemp.checked); show('cal-manual-box', !autoTemp.checked); }
  if (autoHeat) { show('heatercorr-manual-box', !autoHeat.checked); }
}

// ── Factory (Vaisala) sensor calibration - mode 2 ──
let factoryCal = null;   // { serial, cal:{factory*...}, mainboard, telemetry, fetched }

// The mode selector lives in the Sensor Boom card. With the sensor boom disabled there are no
// measurements at all, so the whole calibration section (mode switch + NFW cal cards) is hidden
// and nothing is required.
function updateSensorCalVisibility() {
  const wrap = document.getElementById('sensorcal-mode-wrap');
  const sel  = document.getElementById('cfg-sensorCalibrationMode');
  if (!wrap || !sel) return;

  // Sensor boom off -> hide the entire calibration section (nothing to calibrate).
  const boomEl = document.getElementById('cfg-sensorBoomEnable');
  const boomOn = !boomEl || boomEl.checked;
  if (!boomOn) {
    wrap.style.display = 'none';
    document.querySelectorAll('.nfw-cal-card').forEach(el => { el.style.display = 'none'; });
    setFactoryCalStatus('', null);   // clear any leftover "download required" status
    document.getElementById('factory-cal-status')?.classList.add('hidden');
    return;
  }

  wrap.style.display = '';
  const factoryActive = sel.value === '2';
  const box = document.getElementById('factory-cal-box');
  if (box) box.style.display = factoryActive ? '' : 'none';
  // In factory (Vaisala) mode the NFW temperature/humidity calibration sections do not apply.
  document.querySelectorAll('.nfw-cal-card').forEach(el => { el.style.display = factoryActive ? 'none' : ''; });
}

function sensorCalModeChanged() {
  updateSensorCalVisibility();
  cfgChanged();
}

// The factor of an RPM411 belongs to that one module, so its serial number goes with it: the
// firmware uses the average factor when it finds a different module. A factor typed in by hand
// carries no serial number and applies to whatever module is fitted.
const RPM411_TYPICAL_FACTOR = 1.0014;   // rpm411TypicalFactor in CONFIG.h

function updateRpm411Note() {
  const module = document.getElementById('cfg-rpm411FactorModule').value;
  document.getElementById('rpm411-factor-note').textContent = module
    ? `From the ground check of module ${module}, found in the downloaded calibration. With any other module the average ${RPM411_TYPICAL_FACTOR} is used.`
    : `The reading is multiplied by it. ${RPM411_TYPICAL_FACTOR} is the average of 267 factory modules, good to about 1 hPa. Filled in automatically `
      + 'when the downloaded calibration comes from a sonde with an RPM411. To find your own, divide the pressure of a trusted barometer by the RPM411 raw reading in Ground Control.';
}

function rpm411FactorEdited() {
  document.getElementById('cfg-rpm411FactorModule').value = '';
  updateRpm411Note();
  cfgChanged();
}

// rpm411: { module, factor } of the downloaded calibration, or null. Leaves a factor typed in by hand alone.
function applyRpm411Factor(rpm411) {
  const module = document.getElementById('cfg-rpm411FactorModule');
  if (!rpm411 && !module.value) return;
  document.getElementById('cfg-rpm411PressureFactor').value = rpm411 ? rpm411.factor : RPM411_TYPICAL_FACTOR;
  module.value = rpm411 ? rpm411.module : '';
  updateRpm411Note();
}

function setFactoryCalStatus(msg, ok) { say(document.getElementById('factory-cal-status'), msg, ok); }

// Typing a different serial invalidates a previously loaded calibration so the
// user cannot accidentally compile sonde A's coefficients under sonde B's serial.
function factoryCalDirty() {
  document.getElementById('factory-help').classList.add('hidden');
  if (!factoryCal) return;
  const inp = document.getElementById('factory-serial');
  if (inp && factoryCal.serial && inp.value.trim().toUpperCase() !== factoryCal.serial.toUpperCase()) {
    factoryCal = null;
    applyRpm411Factor(null);
    const ro = document.getElementById('factory-cal-readout');
    if (ro) ro.classList.add('hidden');
    setFactoryCalStatus('The serial number has changed. Load the calibration again before compiling.', null);
  }
}

let calDownload = null;   // AbortController while a calibration is on its way

// Takes a calibration into the build and shows what is in it: d as the server returns it, or ui/subframe.js
function useFactoryCal(d, from) {
  const c = d.cal || {}, t = d.telemetry || {}, ro = document.getElementById('factory-cal-readout');
  document.getElementById('factory-help').classList.add('hidden');
  // The humidity matrix (matrixU, 7x6) is required for factory RH - guard against a
  // truncated/old backend response so we never compile a build with no RH surface.
  if (!Array.isArray(c.factoryMatrixU) || c.factoryMatrixU.length !== 42) {
    factoryCal = null;
    setFactoryCalStatus('The humidity matrix (matrixU) is missing in this calibration, so it cannot be used.', false);
    ro.classList.add('hidden');
    return;
  }
  factoryCal = d;
  applyRpm411Factor(d.rpm411);
  const bits = [];
  if (d.mainboard) bits.push('Board ' + d.mainboard);
  if (t.subtype || d.variant) bits.push(t.subtype || d.variant);
  if (t.temp !== undefined && t.temp !== null) bits.push('last temperature ' + t.temp + ' °C');
  if (t.humidity !== undefined && t.humidity !== null) bits.push('humidity ' + t.humidity + ' %');
  // Everything here comes from SondeHub, where anyone can upload data, from a radio signal or from a file, so it is
  // only ever inserted as text, never as HTML.
  const name = document.createElement('b');
  name.textContent = d.serial;
  const lines = [
    ['Loaded calibration for ', name, from ? ` (${from})` : ''],
    ['Reference resistors ' + c.factoryRefResistorLow + ' / ' + c.factoryRefResistorHigh + ' Ω, ' +
     'reference capacitors ' + c.factoryRefCapLow + ' / ' + c.factoryRefCapHigh + ' pF'],
    ['calT ' + Number(c.factoryCalT).toPrecision(6) + ', calibU0 ' + Number(c.factoryCalibU0).toPrecision(6)],
    ['Humidity matrix: ' + c.factoryMatrixU.length + ' coefficients'],
  ];
  if (d.rpm411) lines.push(['Pressure module ' + d.rpm411.module + ', factor ' + d.rpm411.factor]);
  if (bits.length) lines.push([bits.join(', ')]);
  ro.replaceChildren();
  lines.forEach((parts, i) => {
    if (i) ro.append(document.createElement('br'));
    ro.append(...parts);
  });
  ro.classList.remove('hidden');
  setFactoryCalStatus('The calibration is loaded and goes into the firmware.', true);
  cfgChanged();
}

// The part of the page that reads the calibration from a sonde or a file (ui/factory.js)
function openFactoryReader() {
  const panel = document.getElementById('fac');
  panel.open = true;
  panel.scrollIntoView({ behavior: 'smooth', block: 'nearest' });
}
document.getElementById('fac').addEventListener('toggle', () => load('factory'), { once: true });

async function fetchSondeCal() {
  if (!ensureVerified(setFactoryCalStatus)) return;
  const inp = document.getElementById('factory-serial');
  const serial = (inp.value || '').trim().toUpperCase();
  if (!/^[A-Za-z][A-Za-z0-9]{3,11}$/.test(serial)) {
    setFactoryCalStatus('Enter the serial number of the sonde, for example X1234567.', false);
    return;
  }
  const btn = document.getElementById('btn-fetch-cal');
  btn.disabled = true;
  const old = btn.innerHTML;
  btn.innerHTML = '<span class="spinner"></span> Downloading';
  setFactoryCalStatus('Asking SondeHub for ' + serial, null);
  document.getElementById('factory-help').classList.add('hidden');
  const { signal } = calDownload = new AbortController();
  try {
    const r = await fetch('/api/sonde_cal/' + encodeURIComponent(serial), { headers: authHeaders(), signal });
    if (r.status === 401) { authExpired(setFactoryCalStatus); return; }
    const d = await r.json();
    if (!d.ok) {
      const unknown = r.status === 404;            // SondeHub answered, but has nothing under this number
      factoryCal = null;
      document.getElementById('factory-cal-readout').classList.add('hidden');
      setFactoryCalStatus(unknown ? `SondeHub has no calibration for ${serial}.` : d.error || 'The calibration could not be downloaded.', false);
      document.getElementById('factory-help').classList.toggle('hidden', !unknown);
      return;
    }
    useFactoryCal(d, d.cached ? 'stored copy' : '');
  } catch(e) {
    if (signal.aborted) return;
    factoryCal = null;
    setFactoryCalStatus('No connection to the server.', false);
  } finally {
    calDownload = null;
    btn.disabled = false;
    btn.innerHTML = old;
  }
}

function setFetchStatus(msg, ok) { say(document.getElementById('fetch-status'), msg, ok); }

// human verification - one captcha solve unlocks a session of several hours (AUTH_TTL)
let authToken   = sessionStorage.getItem('nfwAuth') || null;
let authExpiry  = Number(sessionStorage.getItem('nfwAuthExp')) || 0;
let captchaToken = null;

function authValid() { return !!authToken && authExpiry > Date.now(); }

// Reflect the current session in the UI: if it is still valid, stay verified; otherwise
// drop it and show the captcha again. Called after each build and on a timer.
function refreshVerifyState() {
  if (authValid()) { setVerified(true); return; }
  if (authToken) { authToken = null; sessionStorage.removeItem('nfwAuth'); sessionStorage.removeItem('nfwAuthExp'); }
  setVerified(false);
  loadCaptcha();
}

function authHeaders(extra) {
  const h = Object.assign({}, extra || {});
  if (authToken) h['X-NFW-Auth'] = authToken;
  return h;
}

async function loadCaptcha() {
  try {
    const r = await fetch('/api/captcha');
    const d = await r.json();
    if (!d.ok) {
      const msg = document.getElementById('verify-msg');
      say(msg, d.error || 'The verification does not work at the moment.', false);
      return;
    }
    captchaToken = d.token;
    document.getElementById('captcha-img').src = d.image;
    const inp = document.getElementById('captcha-input');
    inp.value = '';
  } catch(e) { /* offline */ }
}

async function submitCaptcha() {
  const msg = document.getElementById('verify-msg');
  const answer = document.getElementById('captcha-input').value.trim();
  if (answer.length !== 6) { say(msg, 'Type all 6 characters.', false); return; }
  try {
    const r = await fetch('/api/verify', {
      method: 'POST', headers: {'Content-Type':'application/json'},
      body: JSON.stringify({token: captchaToken, answer})
    });
    const d = await r.json();
    if (d.ok) {
      authToken = d.auth;
      sessionStorage.setItem('nfwAuth', authToken);
      // Track when the session expires so the UI can re-prompt after the window ends.
      authExpiry = Date.now() + (Number(d.expires_in) || 3600) * 1000;
      sessionStorage.setItem('nfwAuthExp', String(authExpiry));
      setVerified(true);
      emit('verified');
    } else {
      say(msg, d.error || 'That was not right. Here is a new picture.', false);
      loadCaptcha();
    }
  } catch(e) { say(msg, 'No connection to the server.', false); }
}

function setVerified(ok) {
  document.getElementById('verify-form').classList.toggle('hidden', ok);
  document.getElementById('verify-done').classList.toggle('hidden', !ok);
  const pill = document.getElementById('verify-pill');
  pill.textContent = ok ? 'Verified' : 'Required';
  pill.className = 'badge ml-auto ' + (ok ? 'badge-ok' : 'badge-warn');
  if (ok) document.getElementById('app-fw').classList.remove('verify');
  // the same reminder sits above the Compile button further down the page
  const cw = document.getElementById('compile-verify-warning');
  if (cw) cw.classList.toggle('hidden', ok);
}

// call when the server rejects a protected action because the session is gone
function authExpired(statusSetter) {
  authToken = null;
  authExpiry = 0;
  sessionStorage.removeItem('nfwAuth');
  sessionStorage.removeItem('nfwAuthExp');
  setVerified(false);
  loadCaptcha();
  document.getElementById('app-fw').classList.add('verify');      // Ground Control shows that card only when it is needed
  if (statusSetter) statusSetter('The verification has expired. Type the characters again.', false);
  document.getElementById('verify-card').scrollIntoView({behavior:'smooth', block:'center'});
}

function ensureVerified(statusSetter) {
  if (authValid()) return true;
  authExpired(statusSetter);
  return false;
}

async function fetchGithub() {
  if (!ensureVerified(setFetchStatus)) return;
  const btn = document.getElementById('btn-fetch');
  const label = btn.innerHTML;
  btn.disabled = true;
  btn.innerHTML = '<span class="spinner"></span> Loading';
  setFetchStatus('Downloading the newest version from GitHub', null);
  try {
    const r = await fetch('/api/firmware/fetch', {method:'POST', headers: authHeaders()});
    if (r.status === 401) { authExpired(setFetchStatus); btn.disabled = false; btn.innerHTML = label; return; }
    const d = await r.json();
    if (d.ok) {
      setFetchStatus(`Firmware ${d.version} is loaded.`, true);
      updateFwBadge(d.version, 'GitHub');
      await loadConfig();
    } else {
      setFetchStatus(d.error, false);
    }
  } catch(e) { setFetchStatus('No connection to the server.', false); }
  btn.disabled = false;
  btn.innerHTML = label;
}

async function uploadZip(input) {
  const file = input.files[0];
  if (!file) return;
  if (!ensureVerified(setFetchStatus)) { input.value = ''; return; }
  if (!file.name.toLowerCase().endsWith('.zip')) {
    setFetchStatus('Choose a .zip file.', false);
    input.value = '';
    return;
  }
  const fd = new FormData();
  fd.append('file', file);
  setFetchStatus(`Uploading ${file.name} (${Math.round(file.size/1024)} KB)`, null);
  try {
    const r = await fetch('/api/firmware/upload', {method:'POST', body:fd, headers: authHeaders()});
    if (r.status === 401) { authExpired(setFetchStatus); input.value = ''; return; }
    // The server may answer with a non-JSON error page (413 too large, 5xx, proxy
    // timeout). Read the body defensively so the upload never fails silently.
    let d;
    try {
      d = await r.json();
    } catch (_) {
      setFetchStatus(`The upload has failed (HTTP ${r.status}). The file may be too large.`, false);
      input.value = '';
      return;
    }
    if (r.ok && d.ok) {
      setFetchStatus(`Firmware ${d.version} is loaded from the file.`, true);
      updateFwBadge(d.version, 'uploaded');
      await loadConfig();
    } else {
      setFetchStatus(d.error || `The upload has failed (HTTP ${r.status}).`, false);
    }
  } catch(e) {
    setFetchStatus('The upload has failed: ' + (e.message || 'no connection'), false);
  }
  // Reset so selecting the same file again still fires onchange.
  input.value = '';
}

function updateFwBadge(version, source) {
  loadedFwVersion = version;   // remember it for settings-file version checks
  const el = document.getElementById('fw-badge');
  el.textContent = `Firmware ${version}, ${source}`;
  el.className = 'badge badge-ok';
  emit('cfg-changed');
}

// Parse a firmware version like "v68" / "RS41-NFW v68 ..." to an integer (68), or null.
function _versionNumber(v) {
  const m = String(v || '').match(/v(\d+)/i);
  return m ? parseInt(m[1], 10) : null;
}

async function loadConfig(keepEdits = false) {
  try {
    const r = await fetch('/api/config');
    const d = await r.json();
    const apply = () => {
      if (!d.ok || (keepEdits && configDirty)) return;
      applyConfigToForm(d.config);
      configDirty = false;
    };
    if (lentForm) lentForm.late = apply; else apply();
  } catch(e) { console.error('Config load failed', e); }
}

// these are the checkbox fields. names have to match CONFIG.h exactly or
// loading and patching won't find them
const FW_BOOL_FIELDS = new Set([
  'radioEnablePA',
  'pipEnable',
  'horusV3Enable','horusV3ExtraSensorsEnable',
  'horusEnable',
  'aprsEnable','aprsToneCalibrationMode',
  'rttyEnable','morseEnable','morseBeaconMode','soundingEnable',
  'foxHuntMode','foxHuntFmMelody','foxHuntCwTone','foxHuntMorseMarker',
  'weatherStationMode',
  'foxHuntLowVoltageAdditionalMarker',
  'ledStatusEnable',
  'ultraPowerSaveAfterLanding',
  'privateLandingModeEnable',   // RSM4x4 private landing (Section 20b)
  'm10ConstellationOptimization','m10AggressiveOpt','m10CyclicTracking',
  'm10SuperS',
  'ubloxGpsAirborneMode','improvedGpsPerformance','disableGpsImprovementInFlight','simultaneousGnssSetup',
  'gpsSbasEnable','gpsAssistNowAutonomous','gpsSpoofingDetection','gpsHardwareJammingMonitor',
  'gpsQzssEnable',
  'sensorBoomEnable','sensorBoomPowerSaving','nfcEnable',
  'autoTemperatureCalibration','autoHumidityModuleTemperatureCorrection',
  'humidityModuleEnable','reconditioningEnabled','zeroHumidityCalibration',
  'humidityCalibrationDebug',
  'factoryTemperatureCheck','factoryHumidityCheck',
  'solarRadiationCorrection','humidityLagCorrection',
  'referenceHeating','humidityModuleHeating','heatersPowerOptimisation',
  'autoResetEnable',
  'dataRecorderEnable','dataRecorderFlightNoiseFiltering',
]);

// frequency tables, edited as comma-separated MHz and sent as arrays
const FW_FREQ_FIELDS = new Set(['horusV3FreqTable','horusFreqTable','aprsFreqTable']);

function applyConfigToForm(cfg) {
  heatingSnapshot = null;      // it belongs to the settings that were here before
  if (cfg._platform && cfg._platform !== 'none') {
    setPlatform(cfg._platform);
  }

  for (const [k, v] of Object.entries(cfg)) {
    if (k.startsWith('_')) continue;
    const el = document.getElementById('cfg-' + k);
    if (!el) continue;
    if (FW_BOOL_FIELDS.has(k)) {
      el.checked = (v === true || v === 'true');
    } else if (FW_FREQ_FIELDS.has(k)) {
      el.value = Array.isArray(v) ? v.join(', ') : v;
    } else if (el.tagName === 'SELECT') {
      el.value = String(v);
    } else {
      el.value = v;
    }
  }
  // the V3 baud field was removed in favour of one shared control
  if ('horusV3Bdr' in cfg && !('horusBdr' in cfg)) {
    const b = document.getElementById('cfg-horusBdr');
    if (b) b.value = cfg.horusV3Bdr;
  }
  // up to v77 the NFW calibration used offsets, which say nothing about the scales of the sensors
  if ('mainTemperatureCorrectionC' in cfg)
    for (const k of ['autoTemperatureCalibration', 'autoHumidityModuleTemperatureCorrection', 'zeroHumidityCalibration'])
      document.getElementById('cfg-' + k).checked = true;
  // up to v77 the symbol table field did nothing and held 'a', which is not an APRS table
  const symTable = document.getElementById('cfg-aprsSymTable');
  if (!/^[/0-9A-Z]$/.test(symTable.value)) symTable.value = '/';
  syncAprsSymbolUI();
  updateGpsModeOptions(); // values are now set: hide/snap GPS modes to the board
  updateSensorCalVisibility(); // show/snap the factory-calibration panel to the board
  disableCyclicIfConflict(); // a loaded B1C/SBAS + cyclic combo can't run - reflect the firmware fail-safe (silent)
  syncSharedCallsign(); // push the loaded CALLSIGN into the Morse-card mirror input
  updateRpm411Note();
  cfgChanged(); // sync conditional sections (e.g. OIF411 visibility) + preset detection
  configDirty = false; // applyConfigToForm is called on load - mark clean after sync
}

function collectConfig() {
  const cfg = {};
  document.querySelectorAll('[id^="cfg-"]').forEach(el => {
    const key = el.id.replace('cfg-', '');
    if (FW_BOOL_FIELDS.has(key)) {
      cfg[key] = el.checked;
    } else if (FW_FREQ_FIELDS.has(key)) {
      cfg[key] = el.value.split(',')
        .map(s => parseFloat(s.trim()))
        .filter(n => !isNaN(n));
    } else if (el.tagName === 'SELECT' || el.type === 'number') {
      const v = parseFloat(el.value);
      cfg[key] = isNaN(v) ? el.value : v;
    } else {
      cfg[key] = el.value;
    }
  });
  // The Horus V3 encoder knows only these characters: with any other one nothing would be sent.
  if (typeof cfg.HORUS_V3_CALLSIGN === 'string') cfg.HORUS_V3_CALLSIGN = cfg.HORUS_V3_CALLSIGN.replace(/[^A-Za-z0-9\/-]/g, '').slice(0, 15);
  if (typeof cfg.soundingCallsign === 'string') cfg.soundingCallsign = cfg.soundingCallsign.toUpperCase().replace(/[^A-Z0-9-]/g, '').slice(0, 10);
  // APRS callsigns are 6 uppercase letters or digits at most; force it here so that a loaded
  // value like "sp5abc-11" can never reach the firmware.
  if (typeof cfg.aprsCall === 'string') cfg.aprsCall = cfg.aprsCall.toUpperCase().replace(/-.*/, '').replace(/[^A-Z0-9]/g, '').slice(0, 6);

  // Sensor calibration. When factory (Vaisala) mode 2 is selected and a calibration is downloaded,
  // splice in the coefficients. startCompile() blocks compiling factory mode without a download
  // WHILE THE BOOM IS ENABLED, so we never ship zeroed factory coefficients that would matter
  // (with the boom off there are no measurements).
  if (cfg.sensorCalibrationMode === 2 && factoryCal && factoryCal.cal) {
    Object.assign(cfg, factoryCal.cal);   // factory* coefficients at full precision
    cfg.boomSerialNumber = (factoryCal.serial || '').toUpperCase();   // reported in telemetry
  } else {
    cfg.sensorCalibrationMode = 1;   // without a downloaded calibration -> NFW (mode 1)
    cfg.boomSerialNumber = '';
  }
  return cfg;
}

// ── Lending the form ──
// Ground Control shows the settings kept in a sonde in the same form (ui/settings.js). Meanwhile the settings of
// the builder wait here, and go back into the form together with it.
let lentForm = null;
let formVersion = null;          // of the firmware in the sonde while the form is lent
const formPlace = document.createComment('');
const FORM_NOTES = ['factory-cal-status', 'factory-help', 'factory-cal-readout', 'profile-status', 'profile-status-text', 'settings-load-status'];

function formState() {
  if (calDownload) {
    calDownload.abort();
    document.getElementById('factory-cal-status').classList.add('hidden');
  }
  return {
    platform: currentPlatform, formVersion, factoryCal, heatingSnapshot, profileUndo, configDirty,
    fields: [...document.querySelectorAll('[id^="cfg-"], #factory-serial, #finder-message')].map(el => [el, el.type === 'checkbox' ? el.checked : el.value]),
    notes: FORM_NOTES.map(id => document.getElementById(id)).map(el => [el, el.className, [...el.childNodes]]),
    marks: [...document.querySelectorAll('.just-set')],
  };
}

function putForm(state) {
  setPlatform(state.platform);
  setFields(state.fields);
  clearProfileMarks();
  state.marks.forEach(el => el.classList.add('just-set'));
  ({ formVersion, factoryCal, heatingSnapshot, profileUndo } = state);
  syncAprsSymbolUI();
  syncSharedCallsign();
  updateRpm411Note();
  cfgChanged();
  configDirty = state.configDirty;
  for (const [el, className, nodes] of state.notes) { el.className = className; el.replaceChildren(...nodes); }
}

// Before other settings come into the form: nothing of what belongs to the present ones stays
function clearForm(version) {
  formVersion = version;
  factoryCal = heatingSnapshot = null;
  profileUndo = [];
  clearProfileMarks();
  document.getElementById('factory-serial').value = '';
  for (const id of ['factory-cal-status', 'factory-help', 'factory-cal-readout', 'profile-status', 'settings-load-status']) document.getElementById(id).classList.add('hidden');
}

function lendForm(host) {
  const form = document.getElementById('app-fw');
  lentForm = formState();
  emit('form-lent');
  form.replaceWith(formPlace);
  host.append(form);
  form.classList.add('in-sonde');
  form.classList.remove('hidden');
  cfgField('xdataPortMode').options[0].disabled = true;     // without the port there would be no way back
}

// Returns the state that the form had in Ground Control
function returnForm() {
  const form = document.getElementById('app-fw'), state = formState(), own = lentForm;
  lentForm = null;
  emit('form-lent');
  formPlace.replaceWith(form);
  form.classList.remove('in-sonde', 'verify');
  form.classList.toggle('hidden', currentPage !== 'fw');
  cfgField('xdataPortMode').options[0].disabled = false;
  putForm(own);
  own.late?.();
  return state;
}

// APRS map icon: a preset dropdown that reveals a free-text box for custom symbols
function aprsSymbolPreset() {
  const sel = document.getElementById('aprs-symbol-preset');
  const box = document.getElementById('cfg-aprsSymbolOverlay');
  if (sel.value === 'custom') {
    box.classList.remove('hidden');
    box.focus();
  } else {
    box.value = sel.value;
    box.classList.add('hidden');
  }
  cfgChanged();
}

// RTTY and Morse share one firmware CALLSIGN variable. Only cfg-CALLSIGN (RTTY card) is
// collected; morseCallsignMirror (Morse card, visible on every board) just follows it and
// writes edits back, so on RSM4x2 - where the RTTY card is hidden - the callsign can still
// be set. Called with the edited input while typing, or with no argument to push the
// loaded cfg-CALLSIGN value into the mirror (applyConfigToForm).
function syncSharedCallsign(src) {
  const main   = document.getElementById('cfg-CALLSIGN');
  const mirror = document.getElementById('morseCallsignMirror');
  if (!main || !mirror) return;
  if (src === mirror) main.value = mirror.value;
  else                mirror.value = main.value;
}

function syncAprsSymbolUI() {
  const sel = document.getElementById('aprs-symbol-preset');
  const box = document.getElementById('cfg-aprsSymbolOverlay');
  if (!sel || !box) return;
  if (box.value === 'O' || box.value === '_') {
    sel.value = box.value;
    box.classList.add('hidden');
  } else {
    sel.value = 'custom';
    box.classList.remove('hidden');
  }
}

// True, with a message at the right place, if these settings lack something that the sonde cannot work without
function formProblem() {
  // The factory calibration needs the coefficients of the sonde, unless the boom is off: then nothing is measured
  if (cfgOn('sensorBoomEnable') && cfgField('sensorCalibrationMode').value === '2' && !(factoryCal && factoryCal.cal)) {
    updateSensorCalVisibility();
    setFactoryCalStatus('Load the calibration of your sonde first: from SondeHub, from the sonde itself or from a file. Choose the NFW calibration only if none of them is possible.', false);
    document.getElementById('sensorcal-mode-wrap').scrollIntoView({behavior:'smooth', block:'center'});
    return true;
  }
  if (cfgOn('weatherStationMode') && cfgOn('aprsEnable') && stationPositionMissing()) {
    showAdvisory({
      icon: 'map-pin', title: 'Where is the station?', confirmText: 'Enter the position',
      html: 'The GNSS receiver is off and no coordinates are entered, so the station would never transmit. '
          + 'Enter latitude, longitude and altitude, or switch the receiver on in section 14.',
      onConfirm: enterStationPosition,
    });
    return true;
  }
  return false;
}

// Clicking "Compile" first shows a friendly message modal; the actual build
// only starts once the user confirms in the modal.
let pendingCompilePlatform = null;
function startCompile(platform) {
  if (!ensureVerified() || formProblem()) return;
  pendingCompilePlatform = platform;
  document.getElementById('compile-modal').classList.remove('hidden');
  document.querySelector('#compile-modal .btn-green').focus();
}
// The bar at the bottom
function dockCompile() { startCompileSelected(); }
function showBuild() { document.getElementById('download-section').scrollIntoView({ behavior: 'smooth', block: 'start' }); }

function confirmCompileStart() {
  document.getElementById('compile-modal').classList.add('hidden');
  document.getElementById('sec-compile').scrollIntoView({ behavior: 'smooth', block: 'start' });
  runCompile(pendingCompilePlatform || currentPlatform);
}

let _compileStartMs = 0, _compileTimer = null;
function startCompileClock() {
  _compileStartMs = Date.now();
  const el = document.getElementById('compile-elapsed');
  const tick = () => { if (el) el.textContent = ((Date.now() - _compileStartMs) / 1000).toFixed(0) + ' s'; };
  tick();
  clearInterval(_compileTimer);
  _compileTimer = setInterval(tick, 250);
}
function stopCompileClock() { clearInterval(_compileTimer); _compileTimer = null; }

function compileState(state, detail, text, ok = null) {
  say(document.getElementById('compile-msg'), text, ok);
  emit('job-state', { state, detail });
}

async function runCompile(platform) {
  document.getElementById('btn-compile').disabled = true;
  document.getElementById('download-section').classList.add('hidden');
  document.getElementById('compile-status').classList.remove('hidden');
  compileState('running', '', 'Starting');
  document.getElementById('compile-platform-badge').textContent = platform;
  document.getElementById('compile-log').innerHTML = '';
  document.getElementById('compile-spinner').style.display = '';
  startCompileClock();

  currentJobId = null;
  logOffset = 0;
  const cfg = collectConfig();

  // Tag the compiled filename with the sonde/boom serial when one is known, so a
  // build made for a specific sonde is identifiable at a glance. Server-side this
  // is filtered to filename-safe characters and may be blank.
  const serialEl = document.getElementById('factory-serial');
  const serial = (serialEl && serialEl.value ? serialEl.value : (cfg.boomSerialNumber || '')).trim();

  try {
    const r = await fetch('/api/compile', {
      method: 'POST',
      headers: authHeaders({'Content-Type': 'application/json'}),
      body: JSON.stringify({platform, config: cfg, serial, message: document.getElementById('finder-message').value})
    });
    if (r.status === 401) { authExpired(); compileDone(false, 'The verification has expired. Type the characters again and compile once more.'); return; }
    const d = await r.json();
    if (!d.ok) throw new Error(d.error);
    currentJobId = d.job_id;
    pollJob();
  } catch(e) {
    compileDone(false, e.message);
  }
}

function logLine(text, cls) {
  const box = document.getElementById('compile-log');
  const line = document.createElement('div');
  if (cls) line.className = cls;
  if (!cls && /error|Error|failed/i.test(text)) line.className = 'err';
  else if (!cls && /warning/i.test(text)) line.className = 'warn';
  else if (!cls && /done|Done|success/i.test(text)) line.className = 'ok';
  emit('job-log', text);
  line.textContent = text;
  box.appendChild(line);
  box.scrollTop = box.scrollHeight;
}

let logOffset = 0;

async function pollJob() {
  if (!currentJobId) return;
  try {
    const r = await fetch(`/api/job/${currentJobId}?from=${logOffset}`);     // only the new lines
    const d = await r.json();
    if (!d.ok) { compileDone(false, 'The server does not know this build any more.'); return; }

    d.logs.forEach(l => logLine(l));
    logOffset += d.logs.length;

    if (d.status === 'queued') {
      const pos = (typeof d.queue_position === 'number') ? d.queue_position : 0;
      compileState('queued', pos > 0 ? `${pos} before you` : 'you are next', 'Waiting in the queue' + (pos > 0 ? `, ${pos} before you` : ''));
      setTimeout(pollJob, 1000);
    } else if (d.status === 'running') {
      compileState('running', '', 'Compiling');
      setTimeout(pollJob, 1000);
    } else if (d.status === 'done') {
      compileDone(true, d.bin_name);
    } else {
      compileDone(false, d.error || 'unknown error');
    }
  } catch(e) {
    compileState('running', '', 'No connection to the server, trying again');
    setTimeout(pollJob, 2000);
  }
}

// runs on its own timer so the queue count stays fresh even when no
// compile of ours is in flight
async function pollQueue() {
  if (document.hidden || currentPage !== 'fw') return;
  try {
    const r = await fetch('/api/queue');
    const d = await r.json();
    const dot = document.getElementById('queue-dot');
    const txt = document.getElementById('queue-text');
    if (!d.ok) return;
    if (d.running > 0) {
      dot.className = 'queue-dot busy';
      txt.textContent = 'The compiler is busy' + (d.waiting ? `, ${d.waiting} waiting` : '');
    } else if (d.waiting > 0) {
      dot.className = 'queue-dot busy';
      txt.textContent = `${d.waiting} waiting for the compiler`;
    } else {
      dot.className = 'queue-dot';
      txt.textContent = 'The compiler is free';
    }
  } catch(e) { /* server not ready */ }
}

function compileDone(ok, detail) {
  document.getElementById('compile-spinner').style.display = 'none';
  document.getElementById('btn-compile').disabled = false;
  stopCompileClock();
  logOffset = 0;

  if (ok) {
    compileState('done', detail, 'Compiled', true);
    document.getElementById('dl-bin-name').textContent = detail || '';
    renderFlashHelp(pendingCompilePlatform || currentPlatform, detail);
    document.getElementById('download-section').classList.remove('hidden');
  } else {
    compileState('failed', detail, 'The build has failed', false);
    if (detail) logLine('Failed: ' + detail, 'err');
  }

  // The verification lasts for a whole session, it is not single-use: keep it so the user can
  // build again without re-solving. It expires on its own (client + server); a later
  // build that hits an expired session gets a 401 and re-prompts then.
  refreshVerifyState();
}

// Build the copy-paste flashing commands for the board that was just compiled.
// The same commands as in fw/FLASHING.md (Method A - OpenOCD)
function renderFlashHelp(platform, binName) {
  const f = (binName && binName.trim()) ? binName.trim() : 'firmware.bin';
  const isF100 = (platform === 'RSM4x2');
  const label  = isF100 ? 'RSM4x2 / RSM4x1 (STM32F100)' : 'RSM4x4 / RSM4x5 (STM32L412)';
  let cmd;
  if (isF100) {
    // "last" and not a number: OpenOCD counts blocks of 4 pages since 0.11 and refuses 63
    cmd = [
      `# RS41-NFW flashing - ${label}  (OpenOCD)`,
      '# Run from the folder where you saved the .bin. ST-Link wired to XDATA SWD.',
      '',
      '# 1) remove the write protection',
      'openocd -f interface/stlink.cfg -f target/stm32f1x.cfg \\',
      '  -c "init; halt; flash protect 0 0 last off; exit"',
      '',
      '# 2) flash, verify and start the firmware',
      `openocd -f interface/stlink.cfg -f target/stm32f1x.cfg \\`,
      `  -c "program ${f} verify reset exit 0x08000000"`
    ].join('\n');
  } else {
    // The read-out protection of a factory sonde goes first, which erases the flash. Without
    // option_load a change of the option bytes waits for the next power-on.
    cmd = [
      `# RS41-NFW flashing - ${label}  (OpenOCD)`,
      '# Run from the folder where you saved the .bin. ST-Link wired to XDATA SWD.',
      '',
      '# 1) remove the read-out protection (this erases a locked chip)',
      'openocd -f interface/stlink.cfg -f target/stm32l4x.cfg \\',
      '  -c "init; halt; stm32l4x unlock 0; stm32l4x option_load 0; exit"',
      '',
      '# 2) remove the write protection',
      'openocd -f interface/stlink.cfg -f target/stm32l4x.cfg \\',
      '  -c "init; halt; flash protect 0 0 last off; stm32l4x option_load 0; exit"',
      '',
      '# 3) flash, verify and start the firmware',
      `openocd -f interface/stlink.cfg -f target/stm32l4x.cfg \\`,
      `  -c "program ${f} verify reset exit 0x08000000"`
    ].join('\n');
  }
  const lbl = document.getElementById('flash-mcu-label');
  if (lbl) lbl.textContent = label;
  const pre = document.getElementById('flash-cmd');
  if (pre) pre.textContent = cmd;
  updateWebusbFlashUI(platform);
}

// WebUSB / ST-Link access check. Read-only: it just asks the browser for the ST-Link
// so the user can confirm the OS access step (Zadig on Windows, udev on Linux) worked.
// It does not touch the sonde - the actual write is done by the browser flasher.
const STLINK_USB_VENDOR = 0x0483;   // STMicroelectronics; ST-Link V2 / V2-1 / V3
async function webusbPickStlink() {
  const status = document.getElementById('webusb-status');
  const set = (t, ok) => say(status, t, ok);
  if (!('usb' in navigator)) {
    set('This browser has no WebUSB. Use Chrome, Edge or Opera on a computer.', false);
    return;
  }
  try {
    const dev = await navigator.usb.requestDevice({ filters: [{ vendorId: STLINK_USB_VENDOR }] });
    const name = (dev && (dev.productName || '')).trim();
    if (!dev.opened) { await dev.open(); await dev.close(); }     // choosing it is not enough: the system has to allow it, too
    set('The browser can use this ST-Link' + (name ? ' (' + name + ').' : '.'), true);
  } catch (e) {
    // NotFoundError = user closed the picker with nothing selected (nothing to access yet).
    if (e && e.name === 'NotFoundError') {
      set('No ST-Link was chosen.', false);
      stlinkNotFoundPopup();
    } else if (stlinkDenied(e)) {
      set('The system does not let the browser use the ST-Link.', false);
      stlinkDeniedPopup();
    } else {
      set('No access to USB: ' + (e && e.message ? e.message : e), false);
    }
  }
}

// What to do when flashing does not work
const stlinkDenied = e => /access denied|unable to claim|SecurityError/i.test(`${e?.name} ${e?.message ?? e}`);
const stlinkSetup = () => {
  const d = document.getElementById('webusb-setup-details');
  if (d) { d.setAttribute('open', ''); d.scrollIntoView({ behavior: 'smooth', block: 'center' }); }
};
function stlinkDeniedPopup() {
  const linux = /Linux/.test(navigator.userAgent) && !/Android/.test(navigator.userAgent), windows = /Windows/.test(navigator.userAgent);
  showAdvisory({
    icon: 'usb', title: 'No access to the ST-Link', confirmText: linux ? 'Copy the command' : windows ? 'Show the setup' : 'OK', cancelText: 'Close', hideCancel: !linux && !windows,
    html: 'Nothing was written to the sonde. ' + (linux
      ? 'Linux needs a rule that lets you use the ST-Link, once per computer. Copy the command, paste it into a terminal, then unplug the ST-Link and plug it in again.<pre class="flash-pre flash-cmd">' + esc(document.getElementById('udev-cmd').textContent) + '</pre>'
      : windows ? 'Windows needs the WinUSB driver for the ST-Link, once per computer. If it is installed already, close the other programs that use the ST-Link.'
        : 'Close the other programs that use the ST-Link, then unplug it and plug it in again.'),
    onConfirm: linux ? () => { copyFlashCmd('udev-cmd'); stlinkSetup(); } : windows ? stlinkSetup : () => {},
    onCancel: () => {}
  });
}
function stlinkNotFoundPopup() {
  showAdvisory({
    icon: 'usb', title: 'No ST-Link chosen', confirmText: 'Show the setup', cancelText: 'Close',
    html: 'Was the list empty? Then check whether the ST-Link is plugged in. On a new computer the browser also needs access to it: the WinUSB driver on Windows or a udev rule on Linux. This has to be done only once.',
    onConfirm: stlinkSetup,
    onCancel: () => {}
  });
}
function stlinkNoMcuPopup(detail) {
  showAdvisory({
    icon: 'triangle-alert', title: 'The sonde does not answer', confirmText: 'Show the wiring', cancelText: 'Close',
    html: 'The ST-Link works, but it cannot reach the microcontroller. Check the wires <strong>SWDIO, SWCLK and GND</strong> and whether the sonde is switched on.'
        + (detail ? '<br><span class="field-desc">' + esc(detail) + '</span>' : ''),
    onConfirm: () => {
      const d = document.querySelector('.flash-card .flash-details');
      if (d) { d.setAttribute('open', ''); d.scrollIntoView({ behavior: 'smooth', block: 'center' }); }
    },
    onCancel: () => {}
  });
}

function stlinkOtherBoardPopup(detail) {
  showAdvisory({
    icon: 'circuit-board', title: 'This is the other board', confirmText: 'Show the boards', cancelText: 'Close',
    html: 'Nothing was written. Choose the board of your sonde at the top of the builder and compile again.'
        + (detail ? '<br><span class="field-desc">' + esc(detail) + '</span>' : ''),
    onConfirm: () => document.getElementById('plat-4x4')?.scrollIntoView({ behavior: 'smooth', block: 'center' }),
    onCancel: () => {}
  });
}

function stlinkStillLockedPopup(detail) {
  showAdvisory({
    icon: 'lock', title: 'The protection is still on', confirmText: 'Show the wiring', cancelText: 'Close',
    html: 'The protection of the factory firmware could not be removed, so nothing was written. Take the batteries out for a moment, put them back and try again. '
        + 'If that does not help, remove the protection once with STM32CubeProgrammer; after that this button works.'
        + (detail ? '<br><span class="field-desc">' + esc(detail) + '</span>' : ''),
    onConfirm: () => {
      const d = document.querySelector('.flash-card .flash-details');
      if (d) { d.setAttribute('open', ''); d.scrollIntoView({ behavior: 'smooth', block: 'center' }); }
    },
    onCancel: () => {}
  });
}

// One-click flash of the just-built firmware over WebUSB (via flasher.js -> webstlink).
async function webusbFlashNow() {
  const btn = document.getElementById('btn-webusb-flash');
  const logEl = document.getElementById('webusb-log');
  const setStatus = (t, k) => {
    const s = document.getElementById('webusb-status');
    say(s, t, k === 'ok' ? true : k === 'err' ? false : null);
    if (/protection/i.test(t) && k !== 'err') emit('fw-flash', { state: 'unlock' });
    if (k === 'ok') emit('fw-flash', { state: 'ok' });
  };
  if (!currentJobId) { setStatus('Compile the firmware first.', 'err'); return; }
  if (typeof window.nfwFlash !== 'function') { setStatus('The flasher is still loading. Try again in a moment.', 'err'); return; }
  const platform = pendingCompilePlatform || currentPlatform;
  if (logEl) logEl.classList.remove('hidden');
  const ico = document.querySelector('.flash-ico'); if (ico) ico.classList.add('flashing');
  if (btn) btn.disabled = true;
  emit('fw-flash', { state: 'start' });
  try {
    await window.nfwFlash({
      platform,
      binUrl: '/api/job/' + currentJobId + '/download',
      logEl,
      onState: setStatus,
    });
    openRatingModal();   // flashed successfully -> invite a rating
  } catch (e) {
    const denied = stlinkDenied(e), emsg = denied ? 'The system does not let the browser use the ST-Link.' : (e && e.message) ? e.message : String(e);
    setStatus(emsg, 'err');
    emit('fw-flash', { state: 'err' });
    if (e && e.openSetup) {
      stlinkNotFoundPopup();
    } else if (denied) {
      stlinkDeniedPopup();
    } else if (/still protected|unknown size|RDP level 2/i.test(emsg)) {
      // The MCU was found and talked to, but protection could not be cleared. That is a
      // different problem from "no sonde on the SWD lines", so do not send them to wiring.
      stlinkStillLockedPopup(emsg);
    } else if (/does not match the selected board/i.test(emsg)) {
      stlinkOtherBoardPopup(emsg);
    } else if (/Could not identify|DataView|outside the bounds|out of bounds/i.test(emsg)) {
      // "Offset is outside the bounds of the DataView" = webstlink got a truncated/empty SWD
      // reply, which is what happens when the ST-Link has no sonde connected/powered.
      stlinkNoMcuPopup(emsg);
    }
  } finally {
    if (btn) btn.disabled = false;
    if (ico) ico.classList.remove('flashing');
  }
}

function updateWebusbFlashUI(platform) {
  document.querySelector('#btn-webusb-flash span').textContent = `Flash the ${platform}`;
  applyWebusbSupport();
}

// When WebUSB is unavailable (Firefox/Safari, or a non-secure context), hide the in-browser
// flash controls, show a notice, and fall back to the .bin download + manual commands.
function applyWebusbSupport() {
  const ok = ('usb' in navigator);
  document.getElementById('webusb-unsupported')?.classList.toggle('hidden', ok);
  const actions = document.getElementById('flash-actions');
  if (actions) actions.style.display = ok ? '' : 'none';
  if (!ok) document.getElementById('flash-manual-details')?.setAttribute('open', '');
}

// ---- Firmware star rating modal (appended to compile.log on the server) ----
let _flashRating = 0;
function _paintStars(n) {
  document.querySelectorAll('#rating-stars .star').forEach(s => s.classList.toggle('lit', (+s.dataset.v) <= n));
}
function openRatingModal() {
  _flashRating = 0; _paintStars(0);
  const msg = document.getElementById('rating-msg');
  if (msg) { msg.classList.add('hidden'); msg.textContent = ''; }
  document.getElementById('rating-modal')?.classList.remove('hidden');
}
function closeRatingModal() {
  document.getElementById('rating-modal')?.classList.add('hidden');
}
async function rateFirmware(n) {
  _flashRating = n; _paintStars(n);
  const msg = document.getElementById('rating-msg');
  const show = (t, ok) => say(msg, t, ok);
  if (!currentJobId) { show('There is no build to rate.', false); return; }
  try {
    const r = await fetch('/api/job/' + currentJobId + '/rate', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ rating: n }),
    });
    const d = await r.json().catch(() => ({}));
    if (r.ok && d.ok) { show('Thank you.', true); setTimeout(closeRatingModal, 1300); }
    else { show((d && d.error) ? d.error : 'The rating could not be saved.', false); }
  } catch (e) { show('No connection to the server.', false); }
}

function copyFlashCmd(id = 'flash-cmd') {
  const pre = document.getElementById(id), button = pre?.parentElement.querySelector('.flash-copy');
  if (!pre || !navigator.clipboard) return;
  navigator.clipboard.writeText(pre.textContent).then(() => {
    if (button) { button.textContent = 'Copied'; setTimeout(() => { button.textContent = 'Copy'; }, 2000); }
  }).catch(() => {});
}

function downloadBin() {
  if (!currentJobId) return;
  window.location = '/api/job/' + currentJobId + '/download';
}

// ── Client-side settings file: save / load ─────────────────────────────────────
// A settings file lets you keep a build's configuration and reload it later without
// recompiling. Everything happens in the browser: the file is generated from the
// live form and, on load, parsed locally and written straight back into the fields.
// Nothing is uploaded to the server, so no configuration ever leaves your machine.

function _settingsFilename() {
  const ser = (document.getElementById('factory-serial')?.value || '').trim().toUpperCase()
                .replace(/[^A-Z0-9]/g, '');
  const d = new Date().toISOString().slice(0, 10);
  return `rs41-nfw-settings_${currentPlatform}${ser ? '_' + ser : ''}_${d}.txt`;
}

function downloadSettings() {
  const cfg = { ...collectConfig(), finderMessage: document.getElementById('finder-message').value };
  const lines = [
    '# ====================================================',
    '#  RS41-NFW settings',
    '#  Platform : ' + currentPlatform,
    '#  Firmware : ' + (formVersion || loadedFwVersion || '(unknown)'),
    '#  Saved    : ' + new Date().toISOString().slice(0, 19).replace('T', ' '),
    '#',
    '#  Load this file back with "Load settings" in the Firmware Builder.',
    '#  Plain text - safe to read and edit by hand.',
    '# ====================================================',
    '',
    'platform = ' + currentPlatform,
    'nfw_version = ' + (formVersion || loadedFwVersion || ''),
    '',
  ];
  const keys = Object.keys(cfg).filter(k => !k.startsWith('_')).sort();
  const width = keys.reduce((w, k) => Math.max(w, k.length), 0);
  for (const k of keys) {
    let v = cfg[k];
    if (Array.isArray(v)) v = v.join(', ');
    else if (typeof v === 'boolean') v = v ? 'true' : 'false';
    else if (/^[\s"'{]|[\s"'};]$/.test(v)) v = `"${v}"`;       // or the reader takes these characters away
    lines.push(k.padEnd(width) + ' = ' + v);
  }
  const blob = new Blob([lines.join('\n') + '\n'], {type: 'text/plain'});
  const a = document.createElement('a');
  a.href = URL.createObjectURL(blob);
  a.download = _settingsFilename();
  document.body.appendChild(a); a.click(); a.remove();
  setTimeout(() => URL.revokeObjectURL(a.href), 4000);
}

// Accepts our own settings file and the config.txt exported after a build. Both are
// simple "key = value" text; sections/comments are ignored and values are cleaned of
// C leftovers (braces, quotes, trailing semicolons) so either file round-trips.
function parseSettingsText(text) {
  const cfg = {};
  for (let raw of text.split(/\r?\n/)) {
    let line = raw.trim();
    if (!line) continue;
    // Board can be given as "platform = X", "Platform : X" or "# Platform : X".
    // Normalise to the two builder families: 4x4/4x5 -> RSM4x4, 4x1/4x2 -> RSM4x2.
    const mp = line.match(/^#?\s*platform\s*[:=]\s*RSM4x([1-5])/i);
    if (mp) { cfg._platform = ('45'.includes(mp[1])) ? 'RSM4x4' : 'RSM4x2'; continue; }
    // Firmware version: "nfw_version = v68" or "# Firmware : v68".
    const mv = line.match(/^#?\s*(?:nfw_version|firmware)\s*[:=]\s*(v?\d+\S*)/i);
    if (mv) { cfg._nfw_version = mv[1]; continue; }
    if (line.startsWith('#') || line.startsWith('[')) continue;
    const eq = line.indexOf('=');
    if (eq < 1) continue;
    const key = line.slice(0, eq).trim();
    if (!/^[A-Za-z_]\w*$/.test(key)) continue;
    let val = line.slice(eq + 1).trim().replace(/;+\s*$/, '').trim();
    val = val.replace(/^\{\s*/, '').replace(/\s*\}$/, '');      // arrays: { .. }
    val = val.replace(/^["']/, '').replace(/["']$/, '');         // quoted strings
    cfg[key] = val;
  }
  return cfg;
}

function loadSettingsFile(input) {
  const file = input.files && input.files[0];
  input.value = '';   // allow re-selecting the same file later
  if (!file) return;
  if (file.size > 512 * 1024) { say(document.getElementById('settings-load-status'), 'This file is too large for a settings file.', false); return; }
  const reader = new FileReader();
  reader.onload = () => loadSettingsText(String(reader.result), file.name);
  reader.readAsText(file);
}

// The settings of an earlier build, asked for by the page of a scanned sonde
async function loadBuildSettings(id, message) {
  const r = await fetch(`/api/job/${id}/config`);
  if (!r.ok) throw new Error('The server does not have these settings any more.');
  const text = await r.text();
  switchApp('fw');
  loadSettingsText(text, 'the build of your sonde');
  document.getElementById('finder-message').value = message;
  setTimeout(() => document.getElementById('settings-load-status').scrollIntoView({ block: 'center' }), 600);
}

function loadSettingsText(text, name) {
  try {
    const cfg = parseSettingsText(text);
    const n = Object.keys(cfg).filter(k => !k.startsWith('_')).length;
    const status = document.getElementById('settings-load-status');
    const setStat = (t, ok) => say(status, t, ok);

    if (!n) { setStat('There are no settings in this file.', false); return; }

    // 1) Version check: refuse a settings file older than the firmware loaded in the builder.
    const fileV = _versionNumber(cfg._nfw_version);
    const builderV = _versionNumber(formVersion || loadedFwVersion);
    if (fileV && builderV && fileV < builderV) {
      setStat(`Not loaded: the file is from v${fileV} and the firmware is v${builderV}. The meaning of settings may have changed, so please enter them again.`, false);
      return;
    }

    // 2) Board conflict: ask to switch to the file's board, or cancel without reading it.
    const fileP = cfg._platform;
    if (lentForm && fileP && fileP !== 'RSM4x4') { setStat(`Not loaded: the file is for the ${fileP}, this sonde has an RSM4x4.`, false); return; }
    if (fileP && fileP !== currentPlatform) {
      const ok = confirm(`These settings are for the ${fileP}, but the ${currentPlatform} is chosen here.\n\nChange to the ${fileP} and load them?`);
      if (!ok) { setStat(`Not loaded, the board stays ${currentPlatform}.`, null); return; }
    }

    // The coefficients of the factory calibration are not among the settings, the number of their sonde is
    const factory = !lentForm && String(cfg.sensorCalibrationMode) === '2' && cfg.boomSerialNumber;
    if (factory) {
      document.getElementById('factory-serial').value = factory;
      factoryCalDirty();
    }

    applyConfigToForm(cfg);   // applies the board (setPlatform) and every field
    configDirty = true;
    if (factory && !factoryCal) setFactoryCalStatus('Load the calibration of this sonde again before compiling.', null);
    if ('finderMessage' in cfg) document.getElementById('finder-message').value = cfg.finderMessage;
    setStat(`${n} settings loaded from ${name}.`
      + ('mainTemperatureCorrectionC' in cfg ? ' The NFW calibration works differently since v78, so its automatic calibrations are on.' : ''), true);
  } catch (e) {
    say(document.getElementById('settings-load-status'), 'The file could not be read: ' + e.message, false);
  }
}

// Init
document.addEventListener('DOMContentLoaded', () => {
  updateCalVisibility();   // sync calibration menu show/hide to default toggle states

  setPlatform('RSM4x4');

  followAddress();

  // star-rating hover preview (restores the chosen value on leave)
  const _sc = document.getElementById('rating-stars');
  if (_sc) {
    _sc.querySelectorAll('.star').forEach(s => s.addEventListener('mouseover', () => _paintStars(+s.dataset.v)));
    _sc.addEventListener('mouseleave', () => _paintStars(_flashRating));
  }

  refreshVerifyState();
  // Re-check the session periodically so the captcha reappears when it ends.
  setInterval(() => { if (authToken && !authValid()) refreshVerifyState(); }, 20000);

  (async function() {
    try {
      const r = await fetch('/api/status');
      const d = await r.json();
      if (d.upload_enabled === false) {
        const ub = document.getElementById('upload-block');
        const ud = document.getElementById('upload-divider');
        if (ub) ub.classList.add('hidden');
        if (ud) ud.classList.add('hidden');
      }
      if (d.ready) {
        const srcLabel = d.source === 'github' ? 'GitHub' : 'uploaded';
        updateFwBadge(d.version || '?', srcLabel);
        setFetchStatus(d.source === 'github'
          ? `Firmware ${d.version || '?'} from GitHub is loaded. The button looks for a newer version.`
          : `Firmware ${d.version || '?'} from an uploaded file is loaded.`, true);
        await loadConfig(true);   // on a slow connection the user may have started already
      } else {
        setFetchStatus('No firmware is loaded yet.', null);
      }
    } catch(e) { /* server not ready yet */ }
  })();

  pollQueue();
  setInterval(pollQueue, 3000);
});
wireUiEvents();
