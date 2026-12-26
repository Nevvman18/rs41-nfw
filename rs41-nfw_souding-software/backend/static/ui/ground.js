// Ground Control: reads what the sonde sends over the cable, says what it is doing and what to do next.
// Three sources end up in the same place, frame(): the $NFW lines, the simple list of values (cable mode 4)
// and the simulated flight. index.html holds the page, this file fills it in.

import { showLast, TrendChart } from './charts.js';
import { MODES, RadioView } from './radio.js';
import { SerialLink } from './serial.js';
import * as settings from './settings.js';

const $ = id => document.getElementById(id);
const root = $('app-gcs');
const make = (tag, props = {}, ...children) => { const el = Object.assign(document.createElement(tag), props); el.append(...children); return el; };
const icon = name => { const s = document.createElementNS('http://www.w3.org/2000/svg', 'svg'), u = document.createElementNS(s.namespaceURI, 'use'); s.setAttribute('class', 'ico'); s.setAttribute('aria-hidden', 'true'); u.setAttribute('href', '#i-' + name); s.append(u); return s; };
const write = (id, text) => { const el = typeof id === 'string' ? $(id) : id; if (el.textContent !== text) el.textContent = text; };
const calm = matchMedia('(prefers-reduced-motion: reduce)');
const DASH = '–';

/* ── What the sonde sends ───────────────────────────────────────────────────────────────────── */
// The fields of a $NFW line, in the order of interfaceHandler() in the firmware
const NFW_FIELDS = [
  null,                               // 0: "NFW" literal
  "nfw_seq",                          // 1
  "isRSM4x2",                         // 2
  "isRSM4x4",                         // 3
  "fwVer",                            // 4
  "millis",                           // 5
  "autoResetEnable",                  // 6
  "buttonMode",                       // 7
  "ledStatusEnable",                  // 8
  "ledAutoDisableHeight",             // 9
  "ubloxGpsAirborneMode",             // 10
  "gpsTimeoutWatchdog",               // 11
  "improvedGpsPerformance",           // 12
  "disableGpsImprovementInFlight",    // 13
  "gpsOperationMode",                 // 14
  "gpsLat",                           // 15
  "gpsLong",                          // 16
  "gpsAlt",                           // 17
  "gpsSats",                          // 18
  "gpsHours",                         // 19
  "gpsMinutes",                       // 20
  "gpsSeconds",                       // 21
  "gpsSpeedKph",                      // 22
  "gpsHdop",                          // 23
  "vVCalc",                           // 24
  "currentGPSPowerMode",              // 25
  "gpsJamWarning",                    // 26
  "radioEnablePA",                    // 27
  "callsign",                         // 28
  "radioTemp",                        // 29
  "pipEnable",                        // 30
  "pipFrequencyMhz",                  // 31
  "pipTimeSyncSeconds",               // 32
  "pipTimeSyncOffsetSeconds",         // 33
  "pipRadioPower",                    // 34
  "horusEnable",                      // 35
  "horusFrequencyMhz",                // 36
  "horusTimeSyncSeconds",             // 37
  "horusTimeSyncOffsetSeconds",       // 38
  "horusPayloadId",                   // 39
  "horusRadioPower",                  // 40
  "horusV3Enable",                    // 41
  "horusV3FrequencyMhz",              // 42
  "horusV3TimeSyncSeconds",           // 43
  "horusV3TimeSyncOffsetSeconds",     // 44
  "horus_v3_callsign",                // 45
  "horusV3RadioPower",                // 46
  "aprsEnable",                       // 47
  "aprsFrequencyMhz",                 // 48
  "aprsTimeSyncSeconds",              // 49
  "aprsTimeSyncOffsetSeconds",        // 50
  "aprsCall",                         // 51
  "aprsComment",                      // 52
  "aprsSsid",                         // 53
  "aprsOperationMode",                // 54
  "aprsRadioPower",                   // 55
  "aprsToneCalibrationMode",          // 56
  "rttyEnable",                       // 57
  "rttyFrequencyMhz",                 // 58
  "rttyTimeSyncSeconds",              // 59
  "rttyTimeSyncOffsetSeconds",        // 60
  "rttyRadioPower",                   // 61
  "morseEnable",                      // 62
  "morseFrequencyMhz",                // 63
  "morseTimeSyncSeconds",             // 64
  "morseTimeSyncOffsetSeconds",       // 65
  "morseRadioPower",                  // 66
  "batV",                             // 67
  "vBatWarnValue",                    // 68
  "batteryCutOffVoltage",             // 69
  "ultraPowerSaveAfterLanding",       // 70
  "maxAlt",                           // 71
  "maxSpeed",                         // 72
  "maxAscentRate",                    // 73
  "maxDescentRate",                   // 74
  "maxMainTemperature",               // 75
  "minMainTemperature",               // 76
  "maxInternalTemp",                  // 77
  "minInternalTemp",                  // 78
  "beganFlying",                      // 79
  "burstDetected",                    // 80
  "hasLanded",                        // 81
  "flightStartClimbThreshold",        // 82
  "burstDetectionThreshold",          // 83
  "lowAltitudeFastTxThreshold",       // 84
  "sensorBoomEnable",                 // 85
  "thermistorTemp",                   // 86
  "mainTemperatureValue",             // 87
  "extHeaterTemperatureValue",        // 88
  "humidityValue",                    // 89
  "pressureValue",                    // 90
  "mainTemperatureScale",             // 91
  "extHeaterTemperatureScale",        // 92
  "autoTemperatureCalibration",       // 93
  "autoTemperatureCalibrationMethod", // 94
  "environmentStartupAirTemperature", // 95
  "autoHumidityModuleTemperatureCorrection", // 96
  "humidityModuleEnable",             // 97
  "zeroHumidityCalibration",          // 98
  "humidityRangeScale",               // 99
  "drySensorCapacitance",             // 100
  "calibrationError",                 // 101
  "extHeaterPwmStatus",               // 102
  "referenceHeaterStatus",            // 103
  "referenceAreaTargetTemperature",   // 104
  "humidityModuleHeating",            // 105
  "sensorBoomMainTempError",          // 106
  "sensorBoomHumidityModuleError",    // 107
  "measurementMode",                  // 108 - 1 = NFW algorithms, 2 = Vaisala factory
  "mcuTemperature",                   // 109 - MCU die temperature (°C)
  "temperatureCheckError",            // 110 - factory-mode temperature CHECK flag
  "humidityCheckError",               // 111 - factory-mode humidity CHECK flag
  "boomSerialNumber",                 // 112 - measurement-boom serial (factory mode), empty otherwise
  "humidityCapacitance",              // 113 - kept for NFW humidity-range calibration
  "pressureMode",                     // 114
  "rpm411InternalTemperature",        // 115
  "RPM411SerialNumber",               // 116
  "rpm411Error",                      // 117
  "seaLevelPressure",                 // 118
  "dataRecorderEnable",               // 119
  "dataRecorderInterval",             // 120
  "dataRecorderFlightNoiseFiltering", // 121
  "recorderInitialized",              // 122
  "err",                              // 123
  "warn",                             // 124
  "ok",                               // 125
  "stage",                            // 126
  // 14 - OIF411 ozone sonde (xdataPortMode = 3)
  "xdataPortMode",                    // 127
  "ozonePumpTemperature",             // 128
  "ozoneCurrentUa",                   // 129
  "ozoneBatteryV",                    // 130
  "ozonePumpCurrentMa",               // 131
  "ozoneExtV",                        // 132
  "ozoneDiagnostics",                 // 133
  "ozoneFwVer",                       // 134
  "ozoneSerial",                      // 135
  "ozoneP3mPa",                       // 136
  "ozonePpb",                         // 137
  "ozoneGroundP0",                    // 138
  "ozoneConnErr",                     // 139 - 1 if no OIF411 frame for >3 s (after first frame)
  "ozoneDbgLen",                      // 140
  "ozoneDbgRaw",                      // 141
  "ozoneRxByteTotal",                 // 142 - total bytes received on xdata RX
  "ozoneFrameTotal",                  // 143 - OIF411 frames successfully parsed
  // 15 - GPS diagnostics (v68 native UBX). Must match the appended NW_ fields
  // in the firmware interfaceHandler(), same order.
  "gpsFixType",                       // 144 - 0 none, 2 2D, 3 3D
  "gpsHAcc",                          // 145 - horizontal accuracy (m)
  "gpsVAcc",                          // 146 - vertical accuracy (m)
  "gpsSAcc",                          // 147 - speed accuracy (m/s)
  "gpsJamInd",                        // 148 - 0..255 CW jamming indicator
  "gpsSpoofState",                    // 149 - 0 unknown,1 none,2 spoofing,3 multiple
  "gpsCfgNak",                        // 150 - GPS config messages rejected
  "gpsUpdateRate",                    // 151 - Hz
  "gpsDynModel",                      // 152 - u-blox dynamic model id
  "gpsTrackProfile",                  // 153 - 0 max sensitivity,1 balanced,2 power save
  "gpsSecondaryGnss",                 // 154 - 0 BeiDou B1C+GLONASS, 1 BeiDou B1I only, 2 GLONASS only
  "gpsQzss",                          // 155 - QZSS enabled
  "gpsSbas",                          // 156 - SBAS enabled
  // 16 - satellites used per constellation + UBX frame errors
  "satGps",                           // 157
  "satGal",                           // 158
  "satBds",                           // 159
  "satGlo",                           // 160
  "satSbas",                          // 161
  "ubxFrameErrors",                   // 162
  "simultaneousGnssSetup",            // 163 - GPS started early (during setup/calibration)
  "gpsResetCounter",                  // 164 - GPS module resets (timeout-watchdog recoveries)
  "gpsPsmState",                      // 165 - M10 power-save state (0 off,3 tracking,4 power-optimized,5 inactive)
  // 17 - measurement corrections
  "solarCorrection",                  // 166 - heating by the sun and the airflow (K), already subtracted from mainTemperatureValue
  "humidityRawValue",                 // 167 - %RH without the lag correction and limits
  "rpm411Pressure",                   // 168 - hPa from the RPM411 without the factor and the filter
];
const NOT_YET = v => v === undefined || v === '';
const TEMP = [1, '°C'], ON = { 0: 'Off', 1: 'On' }, YES = { 0: 'No', 1: 'Yes' };
const MW = { 0: '0.8 mW', 1: '1.6 mW', 2: '3 mW', 3: '6 mW', 4: '12 mW', 5: '25 mW', 6: '50 mW', 7: '100 mW' };

// How a field is shown: either [digits, unit] or the words for its values. Any other field appears as it comes.
const LOOKS = {
  mainTemperatureValue: [2, '°C'], extHeaterTemperatureValue: [1, '°C'], humidityValue: [1, '%'], humidityRawValue: [1, '%'], pressureValue: [2, 'hPa'], rpm411Pressure: [2, 'hPa'], seaLevelPressure: [2, 'hPa'],
  thermistorTemp: TEMP, mcuTemperature: TEMP, radioTemp: [0, '°C'], rpm411InternalTemperature: TEMP, solarCorrection: [2, 'K'], mainTemperatureScale: [4, ''], extHeaterTemperatureScale: [4, ''],
  environmentStartupAirTemperature: TEMP, referenceAreaTargetTemperature: [0, '°C'], maxMainTemperature: TEMP, minMainTemperature: TEMP, maxInternalTemp: [0, '°C'], minInternalTemp: [0, '°C'],
  drySensorCapacitance: [2, 'pF'], humidityCapacitance: [2, 'pF'], humidityRangeScale: [3, ''],
  batV: [2, 'V'], gpsAlt: [0, 'm'], gpsSpeedKph: [1, 'km/h'], vVCalc: [1, 'm/s'], gpsHAcc: [1, 'm'], gpsVAcc: [1, 'm'], gpsSAcc: [2, 'm/s'], gpsHdop: [1, ''], gpsUpdateRate: [0, 'Hz'],
  maxAlt: [0, 'm'], maxSpeed: [0, 'km/h'], maxAscentRate: [1, 'm/s'], maxDescentRate: [1, 'm/s'], flightStartClimbThreshold: [0, 'm'], ledAutoDisableHeight: [0, 'm'],
  ozoneP3mPa: [3, 'mPa'], ozonePpb: [1, 'ppb'], ozoneCurrentUa: [3, 'µA'], ozonePumpTemperature: [1, '°C'], ozoneBatteryV: [2, 'V'], ozonePumpCurrentMa: [1, 'mA'], ozoneExtV: [2, 'V'],
  pressureMode: { 0: 'Off', 1: 'RPM411', 2: 'GPS altitude' }, measurementMode: { 1: 'NFW algorithms', 2: 'Vaisala factory data' },
  gpsOperationMode: { 0: 'Off', 1: 'Always at full power', 2: 'NFW Intelligent GNSS Algorithms' }, currentGPSPowerMode: { 0: 'Off', 1: 'Full power', 2: 'Power saving' },
  gpsFixType: { 0: 'No fix', 1: 'Dead reckoning', 2: '2D fix', 3: '3D fix', 4: 'GNSS and dead reckoning', 5: 'Time only' }, gpsSpoofState: { 0: 'Not known', 1: 'None found', 2: 'Suspected', 3: 'Suspected, several signs' },
  gpsDynModel: { 0: 'Portable', 2: 'Stationary', 3: 'Pedestrian', 4: 'Automotive', 5: 'At sea', 6: 'Airborne, below 1 g', 7: 'Airborne, below 2 g', 8: 'Airborne, below 4 g' },
  gpsTrackProfile: { 0: 'Highest sensitivity', 1: 'Balanced', 2: 'Lowest power' }, gpsSecondaryGnss: { 0: 'BeiDou B1C and GLONASS', 1: 'BeiDou B1I', 2: 'GLONASS' },
  gpsPsmState: { 0: 'Off', 1: 'Allowed', 2: 'Acquiring', 3: 'Tracking', 4: 'Power optimized', 5: 'Inactive' },
  autoTemperatureCalibrationMethod: { 1: 'Entered air temperature', 2: 'Temperature of the board' }, aprsOperationMode: { 1: 'Tracker', 2: 'Weather' },
  buttonMode: { 0: 'Not used', 1: 'Hold to switch off', 2: 'Menu' }, rpm411Error: { 0: 'OK', 1: 'No answer' },
  beganFlying: YES, burstDetected: YES, hasLanded: YES, gpsJamWarning: YES,
};
for (const f of ['ledStatusEnable', 'ubloxGpsAirborneMode', 'improvedGpsPerformance', 'disableGpsImprovementInFlight', 'ultraPowerSaveAfterLanding', 'sensorBoomEnable', 'autoTemperatureCalibration',
  'autoHumidityModuleTemperatureCorrection', 'humidityModuleEnable', 'zeroHumidityCalibration', 'dataRecorderEnable', 'dataRecorderFlightNoiseFiltering', 'recorderInitialized', 'humidityModuleHeating', 'gpsQzss',
  'gpsSbas', 'simultaneousGnssSetup', 'radioEnablePA']) LOOKS[f] = ON;
for (const f of NFW_FIELDS) if (f?.endsWith('RadioPower')) LOOKS[f] = MW;

const decimal = (x, digits) => (+x.toFixed(digits) || 0).toFixed(digits).replace('-', '−');
const grouped = text => text.replace(/\B(?=(\d{3})+$)/g, ' ');       // 31 180

const tel = {};                     // the latest value of every field, as text
const value = key => { const x = parseFloat(tel[key]); return Number.isFinite(x) ? x : null; };
const yes = key => tel[key] === '1';
const PLACE = new Set(['gpsLat', 'gpsLong', 'gpsAlt', 'gpsSpeedKph', 'vVCalc', 'gpsHAcc', 'gpsVAcc', 'gpsSAcc']);
const placed = () => value('gpsLat') !== null && value('gpsLong') !== null && !!(value('gpsLat') || value('gpsLong'));

function show(key, unit = true) {
  const raw = tel[key], look = LOOKS[key];
  if (NOT_YET(raw) || (PLACE.has(key) && !placed())) return DASH;
  if (!look) return raw;
  if (!Array.isArray(look)) return look[raw] ?? raw;
  const x = parseFloat(raw);
  if (!Number.isFinite(x)) return DASH;
  const text = decimal(x, look[0]);
  return (look[0] ? text : grouped(text)) + (unit && look[1] ? ' ' + look[1] : '');
}

/* ── State of the link ──────────────────────────────────────────────────────────────────────── */
let link = null;                    // the SerialLink while a port is in use
let port = 'closed';                // what it reports: open, live (understands the sonde), lost, closed
let speed = 0, openedAt = 0, lastAt = 0, frames = 0;
let flight = null;                  // the simulated flight while it plays
const now = () => performance.now() / 1000;
const live = () => !!flight || port === 'open' || port === 'live';
const quiet = () => !flight && frames > 0 && live() && now() - lastAt > 45;     // a transmission in Morse code takes half a minute

function forget() {                 // before another sonde speaks
  for (const k in tel) delete tel[k];
  frames = 0; lastAt = 0; records.length = 0; clocks.length = 0; path.length = 0;
  Object.values(charts).forEach(c => c.clear());
  clearLog();
}

async function connect() {
  if (link) return link.close();
  stopFlight();
  const next = new SerialLink(line => { lastAt = now(); parse(line); }, linkChanged);
  try {
    await next.open($('gc-speed').value);
    link = next;
  } catch (e) {
    if (e.name !== 'NotFoundError') log('err', `The port could not be opened: ${e.message} Is it in use by another program?`);
  }
  soon();
}

function linkChanged(state, { speed: baud, error }) {
  port = state;
  if (baud) speed = baud;
  if (state === 'open' && !openedAt) openedAt = now();
  if (state === 'closed') { link = null; openedAt = 0; }
  if (state === 'closed' || state === 'lost') settings.unplugged();
  if (state === 'live') log('info', `Receiving at ${baud} baud`);
  if (state === 'lost') log('warn', 'The adapter was unplugged');
  if (error) log('err', `The port could not be opened again: ${error.message}`);
  soon();
}

/* ── Lines from the cable ───────────────────────────────────────────────────────────────────── */
function parse(line) {
  if (line.startsWith('$NFW|')) {
    const star = line.lastIndexOf('*');
    if (star < 0) return;
    let sum = 0;
    for (let i = 1; i < star; i++) sum ^= line.charCodeAt(i);
    if (sum !== parseInt(line.slice(star + 1), 16)) return;
    const parts = line.slice(1, star).split('|'), values = {};
    NFW_FIELDS.forEach((name, i) => { if (name && i < parts.length) values[name] = parts[i]; });
    return frame(values);
  }
  if (line.startsWith('$CFG|')) return settings.receive(line);
  if (line.startsWith('$STG|')) {                 // cable mode 3, until the first $NFW line
    const code = line.slice(5, 7);
    if (/^\d\d$/.test(code)) { tel.stage = code; soon(); }
    return;
  }
  if (/^\w+=.*; state=/.test(line)) return frame(listed(line));
  const m = line.match(/^\[(\w+)\]:\s*(.*)/);
  if (!m) return;
  const tag = m[1].toLowerCase();
  if (tag === 'stage' && /^\d\d$/.test(m[2])) { tel.stage = m[2]; soon(); }
  log(tag, m[2]);
}

// The simple list of values, "Tair=20.10C; RH=43.0%; ...; state=ok": the same readings under plain names
const LIST = {
  Tair: 'mainTemperatureValue', Trh: 'extHeaterTemperatureValue', RH: 'humidityValue', Prpm: 'pressureValue', Pgps: 'pressureValue', Psea: 'seaLevel', Tdew: 'dewPoint',
  Trpm: 'rpm411InternalTemperature', Tmcu: 'mcuTemperature', Tref: 'thermistorTemp', Ubat: 'batV', Crh: 'humidityCapacitance',
  lat: 'gpsLat', lon: 'gpsLong', alt: 'gpsAlt', sats: 'gpsSats', climb: 'vVCalc',
};
const LIST_STAGE = { start: '03', check: '22', gps: '70', cooling: '71', ok: '71', ground: '59', ascent: '59', descent: '59', landed: '59' };

function listed(line) {
  const v = Object.fromEntries(line.split('; ').map(item => { const eq = item.indexOf('='); return [item.slice(0, eq), item.slice(eq + 1)]; }));
  const values = {
    xdataPortMode: '4', stage: v.state === 'ground' && !(parseInt(v.sats, 10) >= 5) ? '50' : LIST_STAGE[v.state] ?? '',
    gpsOperationMode: 'sats' in v ? '2' : '0',    // only there while the receiver is on
    err: v.fault ? '1' : '0', sensorBoomMainTempError: v.fault === 'boom' ? '1' : '0', calibrationError: v.fault === 'check' ? '1' : '0', rpm411Error: v.fault === 'rpm411' ? '1' : '0',
    beganFlying: /ascent|descent|landed/.test(v.state) ? '1' : '0', burstDetected: /descent|landed/.test(v.state) ? '1' : '0', hasLanded: v.state === 'landed' ? '1' : '0',
    pressureMode: 'Prpm' in v ? '1' : 'Pgps' in v ? '2' : '0',
  };
  if (v.refHeatPwr) values.referenceHeaterStatus = String(Math.round(parseFloat(v.refHeatPwr) * 3 / 100));
  if (v.humHeatPwr) values.extHeaterPwmStatus = String(Math.round(parseFloat(v.humHeatPwr) * 5));
  for (const name in LIST) if (name in v) values[LIST[name]] = String(parseFloat(v[name]));      // without the unit
  return values;
}

/* ── One set of values, from any source ─────────────────────────────────────────────────────── */
const records = [], RECORDS = 40000;           // for the CSV file: half a day at one line per second
const clocks = [];                             // sonde's clock minus ours, s: a line arrives late, never early

function frame(values, time) {
  const at = time ?? now();
  Object.assign(tel, values);
  frames++;
  if (time === undefined) {
    if (records.length >= RECORDS) records.splice(0, 1000);
    records.push([Date.now(), values]);
    const s = value('gpsHours') * 3600 + value('gpsMinutes') * 60 + value('gpsSeconds');
    if (value('gpsSats') > 3 && s) { clocks.push(s - Date.now() / 1000 % 86400); if (clocks.length > 20) clocks.shift(); }
  }
  for (const id in SERIES) charts[id].push(at, ...SERIES[id].map(read => read()));
  if (placed() && value('gpsSats') > 2) {
    const last = path[path.length - 1], here = [value('gpsLat'), value('gpsLong')];
    if (!last || last[0] !== here[0] || last[1] !== here[1]) path.push(here);
    if (path.length > 3000) path.splice(0, 500);
  }
  soon();
}

/* ── What the sonde is doing ────────────────────────────────────────────────────────────────── */
const has5 = () => value('gpsSats') >= 5 || tel.stage === '59';
const factory = () => tel.measurementMode === '2';
const STARTING = new Set(['00', '01', '02', '03', '04']), CHECKING = new Set(['11', '12', '13', '15', '20', '21', '22', '23', '25', '26', '27']), HOT = new Set(['20', '21', '22', '23']);

const POOR_BATTERY = 2.75;          // V for two cells: lithium cells are nearly empty below it
// What can be wrong. dark: the red lamp of the sonde does not come on for it
const FAULTS = [
  { on: () => yes('sensorBoomMainTempError') && yes('sensorBoomHumidityModuleError'), title: 'The sensor boom does not answer', hint: 'Switch the sonde off and check that the boom sits straight and all the way in its connector.' },
  { on: () => yes('sensorBoomMainTempError') && !yes('sensorBoomHumidityModuleError'), title: 'The air temperature sensor does not answer', hint: 'Switch the sonde off and check that the boom sits straight and all the way in its connector.' },
  { on: () => yes('sensorBoomHumidityModuleError') && !yes('sensorBoomMainTempError'), title: 'The humidity sensor does not answer', hint: 'Switch the sonde off and check that the boom sits straight and all the way in its connector.' },
  { on: () => yes('temperatureCheckError'), title: 'The two temperature sensors do not agree', hint: 'At start-up they have to be within 3 °C of each other. If the boom is still warm from a heating, let it cool down and restart the sonde.' },
  { on: () => yes('humidityCheckError'), title: 'The humidity sensor did not pass its check', hint: 'It has to get hotter than 115 °C and then read less than 3 %RH. Run the check again, out of the wind. If it fails again, try another boom.' },
  { on: () => yes('calibrationError') && !yes('temperatureCheckError') && !yes('humidityCheckError'), title: 'The calibration failed', hint: 'The log says at which step. Run it again or restart the sonde.' },
  { on: settings.damaged, title: 'The settings saved in the sonde are damaged', hint: 'It works with those it was compiled with. Open “Settings” to see them and to save yours again.' },
  { on: () => yes('rpm411Error'), title: 'The pressure module does not answer', hint: 'Switch the sonde off and check how the RPM411 is plugged in.', guide: 'rpm411' },
  { on: () => value('gpsCfgNak') > 0, dark: true, title: 'The GPS receiver refused a setting', hint: 'Restart the sonde. If it happens again, go back to the default GPS settings in the builder.' },
  { on: () => value('batV') > .5 && value('batV') < POOR_BATTERY && !HOT.has(tel.stage), dark: true, title: 'The batteries are low', hint: 'Use fresh lithium cells for the flight.' },
  { on: () => ozoneCode() & 4, title: 'The ozone pump is too cold', hint: 'Let the instrument warm up to at least 0 °C before the launch.' },
  { on: () => ozoneCode() & 0x400, title: 'The ozone instrument has no battery voltage', hint: 'Check its batteries and their connector.' },
  { on: () => ozoneCode() & ~0x404, title: () => `The ozone instrument reports the code 0x${ozoneCode().toString(16).toUpperCase().padStart(4, '0')}`, hint: 'The manual of the OIF411 explains it.' },
];
const ozoneCode = () => { const c = parseInt(tel.ozoneDiagnostics, 10); return tel.xdataPortMode !== '3' || !Number.isFinite(c) || c === 65535 ? 0 : c; };
const text = t => typeof t === 'function' ? t() : t;

function faults() {
  const list = FAULTS.filter(f => f.on());
  return list.length || !yes('err') ? list : [{ title: 'The sonde reports a fault', hint: 'The log says more.' }];
}

// kind: idle, wait, hot, good, bad or air. step: which of the steps is under way
function situation() {
  const s = tel.stage ?? '', sats = value('gpsSats') ?? 0, bad = faults(), say = (kind, step, title, words, more) => ({ kind, step, title, text: words, ...more });
  if (!flight) {
    if (!('serial' in navigator)) return say('idle', 0, 'This browser cannot read the cable', 'It takes a browser with Web Serial, such as Chrome, Edge or Opera on a computer. The simulated flight below works in any browser.', { offer: 1 });
    if (port === 'closed') return say('idle', 0, 'Connect your sonde', 'Plug in a 3.3 V USB-serial adapter, click Connect and choose its port. Three wires are enough: GND, RX and TX.', { offer: 1 });
    if (port === 'lost') return say('bad', 0, 'The adapter is unplugged', 'Plug it in again and the connection comes back by itself.');
    if (!frames && !s) return now() - openedAt < 12
      ? say('wait', 1, 'Switch the sonde on', 'Hold its button for a moment. The first data arrive within a few seconds.')
      : say('wait', 1, 'Nothing from the sonde yet', 'Is it on? If so, RX and TX are most often swapped: TX of the adapter belongs to RX of the sonde. The firmware also needs a cable mode, see “XDATA port” in the builder.', { wiring: 1 });
    if (quiet()) return say('bad', 1, 'The sonde went silent', 'Nothing has arrived for a while. Is it still switched on, and is the cable in place?');
  }
  if (s === '71') return bad.length ? say('bad', 6, 'The weather station runs with a fault', `${text(bad[0].title)}. The affected values are left out of the reports.`, { faults: bad }) : say('good', 6, 'The weather station is running', 'It measures all the time and reports at the interval set in the builder.');
  if (s === '70') return say('wait', 4, 'The station is finding its position', `Give it a clear view of the sky. After the fix it averages the altitude for two minutes, then the first report goes out. ${sats} of 5 satellites.`);
  if (yes('beganFlying')) {
    const alt = show('gpsAlt'), rate = decimal(Math.abs(value('vVCalc') ?? 0), 1);
    if (yes('hasLanded')) return say('good', 4, 'Landed', `The highest point was ${show('maxAlt')}. The heaters are off now, and the radio keeps sending the position.`);
    if (yes('burstDetected')) return say('air', 3, `${alt}, falling at ${rate} m/s`, 'The balloon has burst and the sonde hangs on its parachute.');
    return say('air', 2, `${alt}, climbing at ${rate} m/s`, 'Position, temperature, humidity and pressure go out over the radio.');
  }
  const hot = value('extHeaterTemperatureValue'), warm = hot > 45 ? `It is at ${decimal(hot, 0)} °C now. ` : '';
  switch (s) {
    case '11': return say('wait', 3, 'Calibrating the temperature', 'The sonde takes the air temperature you entered in the builder as the true one. Keep the boom in still air.');
    case '12': return say('wait', 3, 'Calibrating the temperature', 'The correction follows from the temperature of the board. There is nothing to do.');
    case '13': return say('wait', 3, 'Comparing the temperature sensors', 'The two sensors of the boom have to agree within 3 °C.');
    case '15': return say('wait', 3, 'Matching the temperature sensors', 'The sonde corrects the thermometer of the humidity sensor. Keep the boom in still air.');
    case '20': return say('hot', 3, 'Cleaning the humidity sensor', `The sensor is heated far above 100 °C. ${warm}Do not touch the boom, and keep it away from anything that melts or burns.`);
    case '21': return say('hot', 3, 'Finding the dry point of the humidity sensor', `Above 100 °C the sensor holds no moisture. ${warm}Do not touch the boom. This works indoors, from 0 to 30 °C.`);
    case '22': return say('hot', 3, 'Cleaning the humidity sensor', `The sensor is heated to 138 °C for half a minute. ${warm}Do not touch the boom, and keep it away from anything that melts or burns.`);
    case '23': return say('hot', 3, 'Checking the humidity sensor', `Hot as it is, it has to read less than 3 %RH. ${warm}Do not touch the boom.`);
    case '25': return say('wait', 3, 'Preparing the humidity calibration', 'The sensor has to cool down below 40 °C first.');
    case '26': return say('wait', 3, 'Calibrating the humidity range', 'Hold the boom in air of 100 %RH, for example above boiling water.');
    case '27': return say('good', 3, 'The humidity range is known', 'The sonde switches off. Enter the value in the builder for the next build.');
    case '31': case '32': return bad.length ? say('bad', 4, ...heading(bad)) : sats >= 4 ? say('wait', 4, 'Position found', 'The radio stays quiet a little longer, until the receiver has gathered more satellites.')
      : say('wait', 4, 'Looking for satellites', 'Put the sonde outdoors with a clear view of the sky. The radio pauses meanwhile, because it disturbs the GPS receiver.');
  }
  if (STARTING.has(s) || !s) return say('wait', 2, 'Starting up', 'The sonde sets up the GPS receiver, the radio and the sensor boom.');
  if (bad.length) return say('bad', has5() ? 5 : 4, ...heading(bad));
  if (!has5()) return say('wait', 4, 'Looking for satellites', `Put the sonde outdoors with a clear view of the sky. ${sats} of 5 satellites so far.`);
  if (tel.xdataPortMode === '3' && yes('ozoneConnErr')) return say('good', 6, 'Ready for the ozone instrument', 'Unplug this cable and connect the OIF411 to the same socket before the launch.');
  return say('good', 6, 'Ready to fly', 'Sensors, position and batteries are fine. Unplug the cable, close the case and launch.');

  function heading(list) {
    return list.length === 1 ? [text(list[0].title), list[0].hint, { faults: list }] : [`${list.length} things need your attention`, list.map(f => text(f.title)).join('. ') + '.', { faults: list }];
  }
}

function lamp() {                     // what the LEDs of the sonde do right now
  const s = tel.stage ?? '', high = value('ledAutoDisableHeight');
  if (!live() || !s || quiet() || tel.ledStatusEnable === '0' || (high > 0 && value('gpsAlt') > high)) return 'off';
  if (s === '01' || s === '02' || s === '00') return 'red';
  if (s === '03') return 'orange';
  if (CHECKING.has(s)) return 'blinking';
  if (faults().some(f => !f.dark)) return 'red';
  if (s === '31' || s === '32') return 'orange';
  return has5() || tel.gpsOperationMode === '0' ? 'green' : 'orange';
}

/* ── Charts and tables ──────────────────────────────────────────────────────────────────────── */
const given = key => () => value(key), when = (test, key) => () => test() ? value(key) : NaN;
const boom = () => tel.sensorBoomEnable !== '0' && !yes('sensorBoomMainTempError'), rh = () => tel.sensorBoomEnable !== '0' && tel.humidityModuleEnable !== '0' && !yes('sensorBoomHumidityModuleError');
const measured = () => tel.pressureMode !== '0' && value('pressureValue') > 0, rpm = () => tel.pressureMode === '1', ozone = () => tel.xdataPortMode === '3';
const pane = (label, unit, digits, color, span) => ({ label, unit, digits, color: '--viz-' + color, span });
const AIR = pane('Air temperature', '°C', 2, 'temp'), RH = pane('Humidity', '%', 1, 'hum'), PRES = pane('Pressure', 'hPa', 2, 'pres'), BATT = pane('Battery', 'V', 2, 'volt');
// id of the canvas: its panes. The colour belongs to the quantity, not to the card.
const PANES = {
  'spark-air': [{ ...AIR, span: 2 }], 'spark-rh': [{ ...RH, span: 10 }], 'spark-pres': [{ ...PRES, span: 2 }], 'spark-alt': [pane('Altitude', 'm', 0, 'blue', 20)], 'spark-sats': [pane('Satellites', '', 0, 'aqua', 4)], 'spark-batt': [{ ...BATT, span: .2 }],
  'chart-air': [AIR], 'chart-rh': [RH], 'chart-pres': [PRES], 'chart-module': [pane('Temperature of the humidity sensor', '°C', 1, 'temp')],
  'chart-board': [pane('Temperature of the board', '°C', 1, 'temp')], 'chart-mcu': [pane('Temperature of the processor', '°C', 1, 'temp')], 'chart-radio': [pane('Temperature of the radio', '°C', 0, 'temp')], 'chart-rpm': [pane('Temperature of the RPM411', '°C', 1, 'temp')],
  'chart-batt': [BATT], 'chart-heat': [pane('Heater power', '%', 0, 'power', 100), pane('Humidity sensor', '°C', 1, 'temp')], 'chart-ref': [pane('Heater power', '%', 0, 'power', 100), pane('Board', '°C', 1, 'temp')],
  'chart-alt': [pane('Altitude', 'm', 0, 'blue', 20)], 'chart-climb': [pane('Climb rate', 'm/s', 1, 'aqua', 2)],
  'chart-o3': [pane('Ozone partial pressure', 'mPa', 3, 'ozone')], 'chart-ppb': [pane('Ozone', 'ppb', 1, 'ozone')], 'chart-cell': [pane('Cell current', 'µA', 3, 'ozone')], 'chart-pump': [pane('Pump temperature', '°C', 1, 'temp')],
};
const heatPower = () => value('extHeaterPwmStatus') / 5, refPower = () => value('referenceHeaterStatus') / 3 * 100;
const SERIES = {
  'spark-air': [when(boom, 'mainTemperatureValue')], 'spark-rh': [when(rh, 'humidityValue')], 'spark-pres': [when(measured, 'pressureValue')], 'spark-alt': [when(placed, 'gpsAlt')], 'spark-sats': [given('gpsSats')], 'spark-batt': [given('batV')],
  'chart-air': [when(boom, 'mainTemperatureValue')], 'chart-rh': [when(rh, 'humidityValue')], 'chart-pres': [when(measured, 'pressureValue')], 'chart-module': [when(rh, 'extHeaterTemperatureValue')],
  'chart-board': [given('thermistorTemp')], 'chart-mcu': [given('mcuTemperature')], 'chart-radio': [given('radioTemp')], 'chart-rpm': [when(rpm, 'rpm411InternalTemperature')],
  'chart-batt': [given('batV')], 'chart-heat': [heatPower, given('extHeaterTemperatureValue')], 'chart-ref': [refPower, given('thermistorTemp')],
  'chart-alt': [when(placed, 'gpsAlt')], 'chart-climb': [when(placed, 'vVCalc')],
  'chart-o3': [when(ozone, 'ozoneP3mPa')], 'chart-ppb': [when(ozone, 'ozonePpb')], 'chart-cell': [when(ozone, 'ozoneCurrentUa')], 'chart-pump': [when(ozone, 'ozonePumpTemperature')],
};
const charts = Object.fromEntries(Object.keys(PANES).map(id => [id, new TrendChart($(id), PANES[id], { spark: id.startsWith('spark') })]));

// Tables: [name, field or function, explanation, which sondes have it]
const plus = key => () => NOT_YET(tel[key]) || !placed() ? DASH : '± ' + show(key);
const percent = read => () => { const x = read(); return Number.isFinite(x) && !NOT_YET(tel.extHeaterPwmStatus) ? Math.round(x) + ' %' : DASH; };
const coordinate = (key, a, b) => () => placed() ? `${Math.abs(value(key)).toFixed(5)}° ${value(key) < 0 ? b : a}` : DASH;
const TABLES = {
  'gc-corrections': [
    ['Heating by sun and airflow', 'solarCorrection', 'Already subtracted from the air temperature. Zero on the ground.'],
    ['Humidity before the lag correction', 'humidityRawValue', 'More than 100 % means a wet or iced sensor.'],
    ['RPM411, raw reading', 'rpm411Pressure', 'As the module measures it, before the correction factor and the filter. Divide the pressure of a barometer you trust by this value to get the factor of your module.'],
    ['Pressure comes from', 'pressureMode'], ['Sea-level pressure for the GPS altitude', 'seaLevelPressure', 'Used only when the pressure is worked out from the altitude'],
    ['Capacitance of the humidity sensor', 'humidityCapacitance'],
  ],
  'gc-calibration': [
    ['Calibration', 'measurementMode'], ['Sensor boom', 'sensorBoomEnable'], ['Serial number of the boom', 'boomSerialNumber', '', 'factory'], ['Serial number of the RPM411', 'RPM411SerialNumber'],
    ['Temperature calibration', 'autoTemperatureCalibration', '', 'nfw'], ['Its method', 'autoTemperatureCalibrationMethod', '', 'nfw'], ['Entered air temperature', 'environmentStartupAirTemperature', '', 'nfw'],
    ['Scale of the main thermometer', 'mainTemperatureScale'], ['Scale of the one on the humidity sensor', 'extHeaterTemperatureScale'],
    ['Dry point calibration', 'zeroHumidityCalibration', '', 'nfw'], ['Capacitance of the dry sensor', 'drySensorCapacitance'], ['Range scale', 'humidityRangeScale', '', 'nfw'],
  ],
  'gc-power': [
    ['Warning below', () => value('vBatWarnValue') > 0 ? decimal(value('vBatWarnValue'), 2) + ' V' : NOT_YET(tel.vBatWarnValue) ? DASH : 'Off'], ['Switches itself off below', () => value('batteryCutOffVoltage') > 0 ? decimal(value('batteryCutOffVoltage'), 2) + ' V' : NOT_YET(tel.batteryCutOffVoltage) ? DASH : 'Never'],
    ['Power saving after landing', 'ultraPowerSaveAfterLanding'], ['Button', 'buttonMode'], ['LEDs', 'ledStatusEnable'], ['LEDs go out above', () => value('ledAutoDisableHeight') === 0 ? 'Never' : show('ledAutoDisableHeight')],
    ['Running for', () => { const s = value('millis') / 1000; return s ? s < 5400 ? `${Math.round(s / 60)} min` : `${(s / 3600).toFixed(1)} h` : DASH; }], ['Inside, coldest and warmest', () => NOT_YET(tel.minInternalTemp) ? DASH : `${show('minInternalTemp', false)} to ${show('maxInternalTemp')}`],
  ],
  'gc-place': [
    ['Latitude', coordinate('gpsLat', 'N', 'S')], ['Longitude', coordinate('gpsLong', 'E', 'W')], ['Altitude', 'gpsAlt'], ['Speed', 'gpsSpeedKph'], ['Climb rate', 'vVCalc'],
    ['Accuracy, horizontal', plus('gpsHAcc')], ['Accuracy, vertical', plus('gpsVAcc')], ['Accuracy of the speed', plus('gpsSAcc')], ['pDOP', 'gpsHdop', 'How well the satellites are spread over the sky. Below 2 is very good, above 5 poor.'], ['UTC', utc],
  ],
  'gc-receiver': [
    ['Mode', 'gpsOperationMode'], ['Now', 'currentGPSPowerMode'], ['Tracking profile', 'gpsTrackProfile', '', 'm10'], ['Power saving of the chip', 'gpsPsmState', '', 'm10'], ['Update rate', 'gpsUpdateRate'], ['Dynamic model', 'gpsDynModel'],
    ['Other systems', 'gpsSecondaryGnss', 'In addition to GPS and Galileo', 'm10'], ['QZSS', 'gpsQzss', '', 'm10'], ['SBAS', 'gpsSbas'], ['Radio quiet until the fix', 'improvedGpsPerformance'],
    ['Interference', () => NOT_YET(tel.gpsJamInd) ? DASH : `${tel.gpsJamInd} of 255`, 'Strength of a continuous disturbing signal, as the receiver estimates it', 'm10'], ['Forged signals', 'gpsSpoofState', '', 'm10'],
    ['Position in doubt', 'gpsJamWarning', 'The sonde cannot have got there, or the receiver suspects forged signals'], ['Refused settings', 'gpsCfgNak'], ['Restarts of the receiver', 'gpsResetCounter'],
  ],
  'gc-flight': [
    ['Took off', 'beganFlying'], ['Burst', 'burstDetected'], ['Landed', 'hasLanded'], ['Highest point', 'maxAlt'], ['Fastest climb', 'maxAscentRate'], ['Fastest fall', 'maxDescentRate'], ['Highest speed', 'maxSpeed'],
    ['Air, coldest and warmest', () => NOT_YET(tel.minMainTemperature) ? DASH : `${show('minMainTemperature', false)} to ${show('maxMainTemperature')}`], ['Counts as launched after a climb of', 'flightStartClimbThreshold'],
  ],
  'gc-recorder': [
    ['Callsign', 'callsign'], ['Transmitter', 'radioEnablePA'], ['Data recorder', 'dataRecorderEnable'], ['Recorder pages every', () => value('dataRecorderInterval') ? every(value('dataRecorderInterval') / 1000) : DASH], ['Only while flying', 'dataRecorderFlightNoiseFiltering'],
  ],
  'gc-ozone-rows': [
    ['Current of the cell', 'ozoneCurrentUa'], ['Current of the pump', 'ozonePumpCurrentMa'], ['Batteries of the instrument', 'ozoneBatteryV'], ['External voltage', 'ozoneExtV'], ['Pressure at the launch site', () => value('ozoneGroundP0') > 0 ? decimal(value('ozoneGroundP0'), 1) + ' hPa' : 'Not known yet'],
    ['Serial number', 'ozoneSerial'], ['Firmware of the OIF411', 'ozoneFwVer'],
  ],
};
const every = s => s % 60 ? `${s} s` : `${s / 60} min`;
function utc() { const t = ['gpsHours', 'gpsMinutes', 'gpsSeconds'].map(value); return t.some(x => x > 0) ? t.map(x => String(x ?? 0).padStart(2, '0')).join(':') : DASH; }

const cells = [];                    // [element, function that returns its text]
for (const id in TABLES) for (const [name, source, why, only] of TABLES[id]) {
  const dd = make('dd', { textContent: DASH }), row = make('div', {}, make('dt', { textContent: name }), dd);
  if (why) row.append(make('small', { textContent: why }));
  if (only) row.className = 'only-' + only;
  $(id).append(row);
  cells.push([dd, typeof source === 'function' ? source : () => show(source)]);
}
root.querySelectorAll('[data-f]').forEach(el => cells.push([el, () => show(el.dataset.f, el.dataset.unit !== 'no')]));

/* ── Ground check ───────────────────────────────────────────────────────────────────────────── */
const STEPS = ['Cable', 'Power', 'Start-up', 'Sensors', 'Position', 'Ready'], PHASES = ['Ground check', 'Launch', 'Climb', 'Descent', 'Landing'];
let view = null, viewAsked = false, stepsShown = '';

function drawSteps(at, flying) {
  const list = flying ? PHASES : STEPS, key = list.length + ':' + at;
  if (key === stepsShown) return;
  stepsShown = key;
  $('gc-steps').replaceChildren(...list.map((name, i) => {
    const done = i < at || (flying && at === list.length - 1), li = make('li', { className: done ? 'done' : i === at ? 'now' : '' }, make('i', {}, ...(done ? [icon('check')] : [])), name);
    if (i === at) li.setAttribute('aria-current', 'step');
    return li;
  }));
}

function drawNow() {
  const s = situation(), flying = yes('beganFlying'), hero = $('gc-now');
  hero.dataset.kind = s.kind;
  write('gc-title', s.title); write('gc-text', s.text);
  drawSteps(s.step, flying);
  $('gc-start').hidden = !s.offer; $('gc-start-connect').hidden = !('serial' in navigator);
  $('gc-wiring').hidden = !s.wiring;
  $('gc-log-link').hidden = s.kind !== 'bad' || !s.faults;
  const guide = s.faults?.find(f => f.guide)?.guide;
  $('gc-guide-link').hidden = !guide; $('gc-guide-link').dataset.guide = guide ?? '';

  // the line at the top of every tab
  $('gc-lamp').dataset.kind = s.kind;
  write('gc-state', s.title);
  write('gc-source', flight ? 'Simulated flight' : port === 'closed' ? 'No sonde connected' : [tel.isRSM4x2 === '1' ? 'RSM4x2' : tel.isRSM4x4 === '1' ? 'RSM4x4' : '', (tel.fwVer ?? '').match(/v[\d.]+(-\w+)?/)?.[0] ?? '', speed && port !== 'lost' ? `${speed} baud` : ''].filter(Boolean).join(', '));

  const altitude = placed() ? Math.max(0, value('gpsAlt')) : 150, hot = value('extHeaterTemperatureValue') ?? 0, on = live() && frames > 0 && !quiet();
  view?.set({
    lamp: lamp(), heat: on ? hot : 0, altitude, view: HOT.has(tel.stage) && !flying ? 'boom' : flying && !yes('hasLanded') ? 'air' : 'sonde', flying: flying && !yes('hasLanded'), falling: yes('burstDetected') && !yes('hasLanded'),
    labels: !on || STARTING.has(tel.stage) ? {} : { air: Number.isFinite(SERIES['spark-air'][0]()) ? show('mainTemperatureValue') : '',
      humidity: hot > 45 ? `${decimal(hot, 0)} °C, hot` : Number.isFinite(SERIES['spark-rh'][0]()) ? `${show('humidityValue')}` : '',
      position: value('gpsSats') > 0 ? `${tel.gpsSats} satellites` : '', pressure: rpm() && measured() && !yes('rpm411Error') ? show('pressureValue') : '' },
  });
  if (!view) hero.classList.toggle('pale', document.documentElement.dataset.theme !== 'dark' && altitude < 8000);
}

const TILES = { air: ['mainTemperatureValue', 'spark-air'], rh: ['humidityValue', 'spark-rh'], pres: ['pressureValue', 'spark-pres'], alt: ['gpsAlt', 'spark-alt'], sats: ['gpsSats', 'spark-sats'], batt: ['batV', 'spark-batt'] };
function drawTiles() {
  for (const name in TILES) {
    const [key, spark] = TILES[name], known = Number.isFinite(SERIES[spark][0]()) && !NOT_YET(tel[key]);
    write('tile-' + name, known ? show(key, false) : DASH);
  }
}

// The list next to the commands: state is good, bad, wait or off
function drawChecks() {
  const list = [], add = (state, name, words) => list.push([state, name, words]);
  if (frames) {
    const s = tel.stage ?? '', checking = CHECKING.has(s) || STARTING.has(s);
    if (tel.sensorBoomEnable === '0') add('off', 'Sensor boom', 'Switched off');
    else {
      yes('sensorBoomMainTempError') ? add('bad', 'Air temperature', 'The sensor does not answer') : add('good', 'Air temperature', show('mainTemperatureValue'));
      tel.humidityModuleEnable === '0' ? add('off', 'Humidity', 'Switched off') : yes('sensorBoomHumidityModuleError') ? add('bad', 'Humidity', 'The sensor does not answer') : add('good', 'Humidity', value('extHeaterTemperatureValue') > 45 ? 'Sensor is hot' : show('humidityValue'));
      const failed = yes('calibrationError') || yes('temperatureCheckError') || yes('humidityCheckError');
      if (!NOT_YET(tel.measurementMode)) add(failed ? 'bad' : checking ? 'wait' : 'good', factory() ? 'Start-up check' : 'Calibration', failed ? 'Failed' : checking ? 'Under way' : 'Passed');
    }
    if (tel.pressureMode === '1') yes('rpm411Error') ? add('bad', 'Pressure', 'The RPM411 does not answer') : add('good', 'Pressure', `${show('pressureValue')}, RPM411`);
    else if (tel.pressureMode === '2') add(has5() ? 'good' : 'wait', 'Pressure', has5() ? `${show('pressureValue')}, from the altitude` : 'Needs a GPS fix');
    if (tel.gpsOperationMode === '0') add('off', 'Position', placed() ? 'Fixed, GPS off' : 'GPS off');
    else add(has5() ? 'good' : 'wait', 'Position', has5() ? `${tel.gpsSats ?? DASH} satellites${value('gpsHAcc') ? `, ±${show('gpsHAcc')}` : ''}` : `${value('gpsSats') ?? 0} of 5 satellites`);
    if (value('gpsCfgNak') > 0) add('bad', 'GPS settings', 'Some were refused');
    if (yes('gpsJamWarning')) add('bad', 'GPS position', 'May be false');
    if (value('batV') > .5) add(value('batV') < POOR_BATTERY && !HOT.has(s) ? 'bad' : 'good', 'Batteries', show('batV'));
    if (!NOT_YET(tel.radioEnablePA)) {
      const on = Object.keys(onAir()).map(m => MODES[m].name);
      tel.radioEnablePA === '0' ? add('off', 'Radio', 'Transmitter off') : add(on.length || s === '71' ? 'good' : 'off', 'Radio', on.length ? on.join(', ') : 'No mode is on');
    }
    if (ozone()) ozoneCode() ? add('bad', 'Ozone instrument', 'Reports a fault') : yes('ozoneConnErr') ? add('wait', 'Ozone instrument', 'Not connected') : tel.ozoneDiagnostics === '65535' ? add('wait', 'Ozone instrument', 'No data yet') : add('good', 'Ozone instrument', show('ozoneP3mPa'));
  }
  const key = JSON.stringify(list);
  if (key === drawChecks.key) return;
  drawChecks.key = key;
  const ICON = { good: 'check', bad: 'x', wait: 'ellipsis', off: 'power' };
  $('gc-checks').replaceChildren(...list.map(([state, name, words]) => make('li', { className: state }, make('i', {}, icon(ICON[state])), make('span', { textContent: name }), make('b', { textContent: words }))));
  $('gc-checks-none').hidden = list.length > 0;
}

/* ── Position and radio ─────────────────────────────────────────────────────────────────────── */
const path = [];
let map = null, marker, track;
async function openMap() {
  if (map) { map.invalidateSize(); drawMap(); return; }
  const from = new URL('../vendor/leaflet/', import.meta.url).href;
  if (!window.L) await new Promise((resolve, reject) => document.head.append(make('link', { rel: 'stylesheet', href: from + 'leaflet.css' }), make('script', { src: from + 'leaflet.js', onload: resolve, onerror: reject })));
  if (map) return;                   // the tab was clicked twice
  map = L.map('gc-map', { attributionControl: true, zoomControl: true }).setView([52, 19], 4);
  map.attributionControl.setPrefix(false);
  L.tileLayer('https://{s}.tile.openstreetmap.org/{z}/{x}/{y}.png', { maxZoom: 18, attribution: '© OpenStreetMap contributors' }).addTo(map);
  track = L.polyline([], { color: '#ff6b2c', weight: 3 }).addTo(map);
  drawMap();
}
function drawMap() {
  if (!map) return;
  track.setLatLngs(path);
  if (!placed()) { marker?.remove(); marker = null; return; }
  const at = [value('gpsLat'), value('gpsLong')];
  if (!marker) { marker = L.circleMarker(at, { radius: 7, color: '#fff', weight: 2.5, fillColor: '#ff6b2c', fillOpacity: 1 }).addTo(map); map.setView(at, flight ? 9 : 14); }
  marker.setLatLng(at);
  if (flight && !map.getBounds().pad(-.1).contains(at)) map.panTo(at);
}

const SYSTEMS = [['GPS', 'satGps'], ['Galileo', 'satGal'], ['BeiDou', 'satBds', 'm10'], ['GLONASS', 'satGlo', 'm10'], ['SBAS', 'satSbas']];
const bars = SYSTEMS.map(([name, key, only]) => {
  const bar = make('i'), b = make('b', { textContent: DASH }), row = make('div', { className: only ? 'only-' + only : '' }, make('span', { textContent: name }), make('span', { className: 'bar' }, bar), b);
  $('gc-systems').append(row);
  return () => { const n = value(key); write(b, n === null ? DASH : String(n)); bar.style.width = Math.min(100, (n ?? 0) / 14 * 100) + '%'; };
});

const PREFIX = { pip: 'pip', horusV3: 'horusV3', horusV2: 'horus', aprs: 'aprs', rtty: 'rtty', morse: 'morse' };
function onAir() {
  const modes = {};
  if (tel.radioEnablePA === '0' || tel.stage === '70' || tel.stage === '71') return modes;
  for (const m in PREFIX) if (yes(PREFIX[m] + 'Enable')) modes[m] = { period: value(PREFIX[m] + 'TimeSyncSeconds'), offset: value(PREFIX[m] + 'TimeSyncOffsetSeconds') ?? 0, mhz: value(PREFIX[m] + 'FrequencyMhz') };
  return modes;
}
let air = null, airKey = '';
function drawRadio() {
  const modes = onAir(), key = JSON.stringify(modes);
  if (!air) {
    air = new RadioView($('gc-air'), () => [{ name: 'Sonde', modes: onAir() }]);
    air.clock = () => flight ? Date.UTC(2026, 0, 1, 10) + flight.time * 1000 : Date.now() + (clocks.length ? Math.max(...clocks) * 1000 : 0);
  }
  if (key === airKey) return;
  airKey = key;
  air.lines.style.height = air.height() + 'px'; air.wake();
  const any = Object.keys(modes).length > 0;
  $('gc-air').hidden = !any; $('gc-air-none').hidden = any;
  write('gc-air-none', !frames ? 'The schedule appears here once a sonde is connected.' : tel.stage === '70' || tel.stage === '71' ? 'A weather station does not follow the clock: it sends a report at the interval set in the builder, moved by a random time.' : tel.radioEnablePA === '0' ? 'The transmitter is switched off.' : 'No radio mode is switched on.');
  $('gc-modes').replaceChildren(...Object.keys(PREFIX).filter(m => !NOT_YET(tel[PREFIX[m] + 'Enable']) && !(tel.isRSM4x2 === '1' && (m === 'horusV2' || m === 'rtty'))).map(m => {
    const p = PREFIX[m], on = yes(p + 'Enable'), offset = value(p + 'TimeSyncOffsetSeconds');
    const call = { horusV3: tel.horus_v3_callsign, horusV2: `ID ${tel.horusPayloadId}`, aprs: `${tel.aprsCall}-${tel.aprsSsid}` }[m] ?? tel.callsign;
    const name = make('td', {}, make('i'), MODES[m].name);
    name.firstChild.style.background = `var(${MODES[m].color})`;
    return make('tr', { className: on ? '' : 'off' }, name, ...(on ? [`${value(p + 'FrequencyMhz')?.toFixed(3) ?? DASH} MHz`, `${every(value(p + 'TimeSyncSeconds') ?? 0)}${offset ? `, ${offset} s later` : ''}`, show(p + 'RadioPower'), m === 'pip' ? '' : call ?? ''] : ['Off', '', '', '']).map(t => make('td', { textContent: t })));
  }));
}

/* ── Log ────────────────────────────────────────────────────────────────────────────────────── */
const LINES = 800, entries = [];
let follow = true, onlyFaults = false;
const serious = tag => tag === 'warn' || tag === 'err' || tag === 'error';

let problems = 0;
function log(tag, words, time = new Date().toTimeString().slice(0, 8)) {
  const e = { time, tag, words };
  entries.push(e);
  if (entries.length > 20000) entries.splice(0, 5000);
  for (const [box, most] of [[$('gc-log'), LINES], [$('gc-latest'), 7]]) {
    if (box.id === 'gc-log' && onlyFaults && !serious(tag)) continue;
    box.append(lineOf(e));
    while (box.childElementCount > most) box.firstElementChild.remove();
  }
  if (serious(tag) && !/don't touch/.test(words)) problems++;          // the warning about the hot sensor is part of every start
  $('gc-problems').hidden = !problems; write('gc-problems', String(problems));
  if (follow) toEnd();
}
const lineOf = ({ time, tag, words }) => make('p', { className: serious(tag) ? tag === 'warn' ? 'warn' : 'bad' : tag === 'ok' ? 'good' : '' }, make('span', { textContent: time }), make('span', { textContent: tag }), make('span', { textContent: words }));
const toEnd = () => { const box = $('gc-log'); box.scrollTop = box.scrollHeight; };
function clearLog() { entries.length = problems = 0; $('gc-log').replaceChildren(); $('gc-latest').replaceChildren(); $('gc-problems').hidden = true; follow = true; $('gc-follow').hidden = true; }

function save(name, type, content) {
  const a = make('a', { download: name, href: URL.createObjectURL(new Blob([content], { type })) });
  a.click();
  setTimeout(() => URL.revokeObjectURL(a.href), 5000);
}
const stamp = () => new Date().toISOString().slice(0, 16).replace(/[-:]/g, '').replace('T', '-');
function saveCsv() {
  const names = [...new Set(records.flatMap(([, v]) => Object.keys(v)))], quote = t => /[",\n]/.test(t) ? `"${t.replaceAll('"', '""')}"` : t;
  save(`rs41-nfw-${stamp()}.csv`, 'text/csv', [['time', ...names].join(), ...records.map(([t, v]) => [new Date(t).toISOString(), ...names.map(n => quote(v[n] ?? ''))].join())].join('\n') + '\n');
}

/* ── All values ─────────────────────────────────────────────────────────────────────────────── */
const all = [];
for (const name of NFW_FIELDS) if (name) {
  const b = make('b', { textContent: DASH }), row = make('div', {}, make('span', { textContent: name }), b);
  $('gc-all').append(row);
  all.push([name, b, row]);
}
function drawAll() {
  for (const [name, b] of all) {
    const v = NOT_YET(tel[name]) ? DASH : tel[name];
    if (b.textContent === v) continue;
    const first = b.textContent === DASH;
    b.textContent = v;
    if (!first && !calm.matches) b.animate([{ background: 'color-mix(in srgb, var(--signal) 45%, transparent)' }, { background: 'transparent' }], 700);
  }
}

/* ── Commands ───────────────────────────────────────────────────────────────────────────────── */
async function send(command) {
  if (!link || !(port === 'open' || port === 'live')) return log('warn', 'No sonde is connected');
  // v77 and older add a command to the one still running ("CMD:HUMDEBUGCMD:STOP"). A blank line longer than their buffer clears it.
  try { await link.write(' '.repeat(40) + '\r\n' + command + '\r\n'); log('info', `Sent ${command}`); } catch (e) { log('err', `The command could not be sent: ${e.message}`); }
}
// The sonde misses what arrives during a transmission: repeat it until it answers
async function insist(command, answered) {
  const from = entries.length;
  for (let i = 0; i < 4 && link; i++) {
    await send(command);
    await new Promise(r => setTimeout(r, 1500));
    if (entries.slice(from).some(e => answered.test(e.words) || (e.tag === 'stage' && e.words === '01'))) return;
  }
}
const HEAT = 'The humidity sensor gets hotter than 130 °C. Keep the boom away from your hands and from anything that melts or burns.';
const COMMANDS = {
  humcheck: { title: 'Check the humidity sensor?', html: `The sonde cleans the sensor by heating it and then checks that it reads dry. It takes about a minute. ${HEAT}`, go: () => send('CMD:HUMCHECK') },
  recondition: { title: 'Clean the humidity sensor?', html: `It takes about a minute. ${HEAT}`, go: () => send('CMD:RECONDITION') },
  zerohum: { title: 'Find the dry point again?', html: `The sensor is heated until it holds no moisture, and its capacitance then counts as 0 %RH. ${HEAT}`, go: () => send('CMD:ZEROHUM') },
  tempcal: { title: 'Calibrate the temperature again?', html: 'The sonde compares its sensors with the reference chosen in the builder. The boom must have cooled down.', go: () => send('CMD:TEMPCAL') },
  range: { title: 'Calibrate the humidity range?', html: 'You need air of 100 %RH, for example above hot water. A window with the readings opens as soon as the sonde is ready. The sonde does not transmit until you stop it, or for 30 minutes at most.', go: () => send('CMD:HUMDEBUG') },
  restart: { title: 'Restart the sonde?', html: 'It goes through the whole start-up again, with the check of the sensors.', go: () => insist('CMD:REBOOT', /^Rebooting/) },
  off: { title: 'Switch the sonde off?', html: 'It blinks red three times and is off. To switch it on again, hold its button.', go: () => insist('CMD:SHUTDOWN', /^SHUTDOWN/) },
};
function ask(name) {
  const c = COMMANDS[name];
  showAdvisory({ icon: name === 'off' ? 'power' : name === 'restart' ? 'refresh-cw' : name === 'tempcal' ? 'thermometer' : name === 'range' ? 'droplets' : 'flame', title: c.title, html: c.html, confirmText: { restart: 'Restart', off: 'Switch off' }[name] ?? 'Start', onConfirm: c.go });
}

// The window of the humidity range calibration. The sonde itself keeps the highest value.
let ranging = false, closed = -1e9;
function drawRange() {
  const s = tel.stage, box = $('gc-range');
  // After Stop it takes the sonde a moment to leave these stages
  if ((s === '25' || s === '26') && !ranging && performance.now() - closed > 8000) { ranging = true; box.classList.remove('hidden'); }
  if (!ranging) return;
  if (!['25', '26', '27'].includes(s)) { ranging = false; box.classList.add('hidden'); return; }
  const cap = value('humidityCapacitance'), rh = value('humidityRawValue'), scale = value('humidityRangeScale');
  write('range-cap', cap === null ? DASH : decimal(cap, 2));
  write('range-now', rh === null ? DASH : decimal(rh, 1));
  write('range-scale', s === '25' || scale === null ? DASH : decimal(scale, 3));
  write('range-text', s === '25' ? 'The sensor cools down below 40 °C first. Get the hot water ready meanwhile.' : 'Hold the boom in saturated air, for example above hot water, sensor up, so that no drops form on it. The highest reading counts as 100 %: wait until the scale stops changing. Sensors in order give 0.97 to 1.02.');
  $('range-copy').disabled = s === '25' || !(scale > 0.8 && scale < 1.2);      // firmware up to v77 sends something else in this field
}
function closeRange() {
  ranging = false; closed = performance.now();
  $('gc-range').classList.add('hidden');
  insist('CMD:STOP', /^Stop requested/);
}
function copyRange() {
  const scale = value('humidityRangeScale');
  closeRange();
  switchApp('fw');
  const field = $('cfg-humidityRangeScale');
  field.value = scale.toFixed(3);
  field.dispatchEvent(new Event('change', { bubbles: true }));
  field.scrollIntoView({ block: 'center' });
}

/* ── The simulated flight ───────────────────────────────────────────────────────────────────── */
// The output of the real firmware in a simulator, from power-on to the landing
const START = 400;                   // s, when the balloon goes up
async function startFlight() {
  if (link) await link.close();
  $('gc-play').disabled = true;
  try {
    const r = await fetch(new URL('../demo/flight.json', import.meta.url));
    if (!r.ok) throw new Error(`error ${r.status}`);
    const data = await r.json(), first = {}, names = NFW_FIELDS;
    data.start.forEach((v, i) => { if (names[i]) first[names[i]] = v; });
    const steps = data.frames.map(([t, d]) => [t, Object.fromEntries(Object.entries(d).map(([i, v]) => [names[i], v]))]);
    let alt = 0;
    flight = { first, steps, log: data.log, time: 0, n: 0, l: 0, rate: 10, paused: false, chosen: false, end: steps[steps.length - 1][0], profile: steps.map(([t, d]) => [t, alt = d.gpsAlt === undefined ? alt : parseFloat(d.gpsAlt)]) };
    flight.top = Math.max(...flight.profile.map(p => p[1]));
  } catch (e) { log('err', `The flight could not be loaded: ${e.message}`); return; } finally { $('gc-play').disabled = false; }
  document.documentElement.classList.add('gc-playing');
  $('gc-player').hidden = false;
  $('gc-seek').max = Math.round(flight.end);
  jump(0);
  $('gc-now').scrollIntoView({ block: 'nearest', behavior: calm.matches ? 'auto' : 'smooth' });
  let was = performance.now();
  const step = ms => {
    if (!flight) return;
    const dt = Math.min(.2, (ms - was) / 1000); was = ms;
    if (!flight.paused && !root.classList.contains('hidden')) {
      if (!flight.chosen) pace(flight.time < START - 30 ? 10 : 60, true);       // the start in detail, then in a few minutes to the landing
      flight.time = Math.min(flight.end, flight.time + dt * flight.rate);
      play();
      if (flight.time >= flight.end) pause(true);
    }
    drawPlayer();
    requestAnimationFrame(step);
  };
  requestAnimationFrame(step);
}
function stopFlight() {
  if (!flight) return;
  flight = null;
  document.documentElement.classList.remove('gc-playing');
  $('gc-player').hidden = true;
  forget(); soon();
}
function play() {                    // everything up to flight.time
  const f = flight, clock = t => new Date(Date.UTC(2026, 0, 1, 10) + t * 1000).toISOString().slice(11, 19);
  while (f.n < f.steps.length && f.steps[f.n][0] <= f.time) { const [t, d] = f.steps[f.n++]; d.millis = String(Math.round(t * 1000)); frame(d, t); }
  const lines = [];
  while (f.l < f.log.length && f.log[f.l][0] <= f.time) lines.push(f.log[f.l++]);
  for (const [t, line] of lines.slice(-300)) { const m = line.match(/^\[(\w+)\]:\s*(.*)/); if (m) log(m[1], m[2], clock(t)); }
}
function jump(time) {
  if (time < flight.time || !flight.n) { forget(); flight.n = flight.l = 0; Object.assign(tel, flight.first); drawChecks.key = airKey = ''; }
  flight.time = time;
  play(); soon();
}
function pause(v) { flight.paused = v; $('gc-pause').setAttribute('aria-label', v ? 'Play' : 'Pause'); $('gc-pause').querySelector('use').setAttribute('href', v ? '#i-play' : '#i-pause'); }
function pace(rate, own) { if (flight.rate !== rate || !own) { flight.rate = rate; flight.chosen = !own; } root.querySelectorAll('[data-rate]').forEach(b => b.setAttribute('aria-pressed', +b.dataset.rate === rate)); }

function drawPlayer() {
  const f = flight, c = $('gc-profile'), w = c.clientWidth, h = c.clientHeight, dpr = (devicePixelRatio || 1) * 1.2, css = getComputedStyle(c), ink = n => css.getPropertyValue(n).trim();
  if (!w) return;
  if (c.width !== Math.round(w * dpr)) { c.width = Math.round(w * dpr); c.height = Math.round(h * dpr); }
  const g = c.getContext('2d'), X = t => 5 + t / f.end * (w - 10), Y = a => h - 4 - a / f.top * (h - 10), line = new Path2D();
  g.setTransform(dpr, 0, 0, dpr, 0, 0); g.clearRect(0, 0, w, h);
  f.profile.forEach(([t, a], i) => i ? line.lineTo(X(t), Y(a)) : line.moveTo(X(t), Y(a)));
  const area = new Path2D(line); area.lineTo(X(f.end), h); area.lineTo(X(0), h);
  g.fillStyle = ink('--viz-grid'); g.fill(area);
  g.save(); g.beginPath(); g.rect(0, 0, X(f.time), h); g.clip();
  g.globalAlpha = .28; g.fillStyle = ink('--signal'); g.fill(area); g.globalAlpha = 1; g.strokeStyle = ink('--signal'); g.lineWidth = 2; g.stroke(line); g.restore();
  const i = Math.max(1, f.profile.findIndex(p => p[0] >= f.time)), [t0, a0] = f.profile[i - 1], [t1, a1] = f.profile[i], alt = a0 + (a1 - a0) * Math.min(1, Math.max(0, (f.time - t0) / (t1 - t0 || 1)));
  g.beginPath(); g.arc(X(f.time), Y(alt), 5, 0, 7); g.fillStyle = ink('--signal'); g.strokeStyle = ink('--surface'); g.lineWidth = 2.5; g.fill(); g.stroke();
  const s = Math.round(f.time), clock = `${Math.floor(s / 3600)}:${String(Math.floor(s / 60) % 60).padStart(2, '0')}:${String(s % 60).padStart(2, '0')}`;
  write('gc-clock', clock);
  if (document.activeElement !== $('gc-seek')) $('gc-seek').value = s;
  $('gc-seek').setAttribute('aria-valuetext', `${clock}, ${Math.round(alt)} metres`);
}

/* ── Everything together ────────────────────────────────────────────────────────────────────── */
let due = 0, tab = 'check';
function soon() { due ||= requestAnimationFrame(refresh); }

function refresh() {
  due = 0;
  const offered = !flight && settings.offered();
  if ($('gc-settings-tab').hidden === offered) { $('gc-settings-tab').hidden = !offered; if (!offered && tab === 'settings') return openTab('check'); }
  root.classList.toggle('is-factory', factory()); root.classList.toggle('is-nfw', tel.measurementMode === '1'); root.classList.toggle('is-4x2', tel.isRSM4x2 === '1');
  root.classList.toggle('has-ozone', ozone()); root.classList.toggle('stale', quiet() || (!live() && frames > 0));
  for (const [el, read] of cells) write(el, read());
  drawNow(); drawTiles(); drawChecks(); drawRange();
  write('gc-bar-utc', utc()); write('gc-bar-sats', tel.gpsSats ?? DASH); write('gc-bar-batt', show('batV'));
  write('gc-frames', grouped(String(frames)));
  if (tab === 'gps') { drawMap(); bars.forEach(draw => draw()); }
  if (tab === 'radio') drawRadio();
  if (tab === 'all') drawAll();
  const on = !!link;
  for (const b of root.querySelectorAll('[data-do="connect"]')) { write(b.lastChild, on ? 'Disconnect' : 'Connect'); b.classList.toggle('btn-slate', on); b.classList.toggle('btn-green', !on); }
  root.querySelectorAll('[data-command]').forEach(b => { b.disabled = port !== 'live'; });
  $('gc-csv').hidden = !!flight; $('gc-csv').disabled = !records.length;
}

function age() {                     // once a second: values that stopped coming must not look fresh
  const s = lastAt && !flight ? Math.round(now() - lastAt) : null;
  write('gc-age', flight ? 'Simulated' : s === null ? DASH : s < 3 ? 'Now' : s < 120 ? `${s} s ago` : `${Math.floor(s / 60)} min ago`);
  if (!flight && (openedAt || frames)) soon();
  if (!flight) settings.tick();
}

function openTab(name, focus) {
  tab = name;
  for (const b of root.querySelectorAll('[role="tab"]')) { const on = b.dataset.tab === name; b.setAttribute('aria-selected', on); b.tabIndex = on ? 0 : -1; if (on && focus) b.focus(); if (on) b.scrollIntoView({ block: 'nearest', inline: 'center' }); }
  for (const p of root.querySelectorAll('[role="tabpanel"]')) p.hidden = p.id !== 'gc-' + name + '-panel';
  if (name === 'gps') openMap().catch(() => write('gc-map-note', 'The map could not be loaded.'));
  if (name === 'log') toEnd();
  if (name === 'settings') settings.enter(); else settings.leave();
  if (scrollY > 120) scrollTo(0, 0);
  refresh();
}

const ACTIONS = {
  connect, play: startFlight, stop: stopFlight, pause: () => { if (flight.time >= flight.end) jump(0); pause(!flight.paused); },
  wiring: () => openGuide('cable'), lamps: () => openGuide('start'), guide: b => openGuide(b.dataset.guide), log: () => openTab('log'),
  clear: clearLog, follow: () => { follow = true; $('gc-follow').hidden = true; toEnd(); },
  'save-log': () => save(`rs41-nfw-${stamp()}.log`, 'text/plain', entries.map(e => `${e.time} [${e.tag}] ${e.words}`).join('\n') + '\n'), csv: saveCsv,
  'range-close': closeRange, 'range-copy': copyRange,
};
root.addEventListener('click', e => {
  const b = e.target.closest('button');
  if (!b) return;
  if (b.dataset.tab) openTab(b.dataset.tab);
  else if (b.dataset.do) ACTIONS[b.dataset.do](b);
  else if (b.dataset.command) ask(b.dataset.command);
  else if (b.dataset.rate) pace(+b.dataset.rate);
  else if (b.dataset.span) { showLast(+b.dataset.span); b.parentElement.querySelectorAll('button').forEach(x => x.setAttribute('aria-pressed', x === b)); }
  else if (b.dataset.lines) {
    onlyFaults = b.dataset.lines === 'faults';
    b.parentElement.querySelectorAll('button').forEach(x => x.setAttribute('aria-pressed', x === b));
    $('gc-log').replaceChildren(...entries.filter(x => !onlyFaults || serious(x.tag)).slice(-LINES).map(lineOf)); toEnd();
  }
});
$('gc-tabs').addEventListener('keydown', e => {
  const names = [...root.querySelectorAll('[role="tab"]:not([hidden])')].map(b => b.dataset.tab), i = names.indexOf(tab), to = { ArrowRight: i + 1, ArrowLeft: i - 1, Home: 0, End: names.length - 1 }[e.key];
  if (to === undefined) return;
  e.preventDefault(); openTab(names[(to + names.length) % names.length], true);
});
$('gc-log').addEventListener('scroll', () => { const b = $('gc-log'); follow = b.scrollHeight - b.scrollTop - b.clientHeight < 24; $('gc-follow').hidden = follow; }, { passive: true });
$('gc-seek').addEventListener('input', e => jump(+e.target.value));
$('gc-find').addEventListener('input', e => { const q = e.target.value.trim().toLowerCase(); for (const [name, , row] of all) row.hidden = !name.toLowerCase().includes(q); });
new MutationObserver(soon).observe(document.documentElement, { attributeFilter: ['data-theme'] });
setInterval(age, 1000);

settings.attach({
  tel, write: text => link ? link.write(text) : Promise.reject(new Error('no port')), reopen: baud => link?.reopen(baud), changed: soon,
  connected: () => !flight && (port === 'open' || port === 'live'), flying: () => yes('beganFlying') && !yes('hasLanded'), silent: () => !frames && !!openedAt && now() - openedAt > 6,
});
document.addEventListener('page', ({ detail }) => { if (detail !== 'gcs') settings.leave(); });

// Called whenever the page opens. The model comes last: the page works without it.
export function open() {
  if (tab === 'settings') settings.enter();
  refresh();
  if (viewAsked) return;
  viewAsked = true;
  import('./sonde-view.js').then(m => { view = new m.SondeView($('gc-stage'), $('gc-sky')); $('gc-now').classList.add('ready'); soon(); }).catch(e => console.warn('3D is not available:', e.message));
}
