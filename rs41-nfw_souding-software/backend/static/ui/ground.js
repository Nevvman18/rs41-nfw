// Ground Control: reads what the sonde sends over the cable, says what it is doing and what to do next.
// Three sources end up in the same place, frame(): the $NFW lines, the simple list of values (cable mode 4)
// and the simulated flight. index.html holds the page, this file fills it in.

import { showLast, TrendChart } from './charts.js';
import { help } from './help.js';
import { TrackMap } from './map.js';
import { Player } from './player.js';
import { ABOUT, budget, drawBudget, Supply } from './power.js';
import { MODES, RadioView } from './radio.js';
import { SerialLink } from './serial.js';
import * as settings from './settings.js';
import { isHot } from './sonde.js';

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
  // 18 - NFW Sounding Protocol, only from an RSM4x4
  "soundingEnable",                   // 169
  "soundingFrequencyMhz",             // 170
  "soundingRadioPower",               // 171
  "soundingCallsign",                 // 172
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
  pressureMode: { 0: 'Off', 1: 'RPM411', 2: 'Derived from the altitude' }, measurementMode: { 1: 'NFW algorithms', 2: 'Vaisala factory data' },
  gpsOperationMode: { 0: 'Off', 1: 'Continuous, full power', 2: 'NFW Intelligent GNSS Algorithms' }, currentGPSPowerMode: { 0: 'Off', 1: 'Full power', 2: 'Power saving' },
  gpsFixType: { 0: 'No fix', 1: 'Dead reckoning', 2: '2D fix', 3: '3D fix', 4: 'GNSS and dead reckoning', 5: 'Time only' }, gpsSpoofState: { 0: 'Not available', 1: 'No spoofing', 2: 'Suspected', 3: 'Suspected, multiple indications' },
  gpsDynModel: { 0: 'Portable', 2: 'Stationary', 3: 'Pedestrian', 4: 'Automotive', 5: 'At sea', 6: 'Airborne, below 1 g', 7: 'Airborne, below 2 g', 8: 'Airborne, below 4 g' },
  gpsTrackProfile: { 0: 'Highest sensitivity', 1: 'Balanced', 2: 'Lowest power' }, gpsSecondaryGnss: { 0: 'BeiDou B1C and GLONASS', 1: 'BeiDou B1I', 2: 'GLONASS' },
  gpsPsmState: { 0: 'Off', 1: 'Allowed', 2: 'Acquiring', 3: 'Tracking', 4: 'Power optimized', 5: 'Inactive' },
  autoTemperatureCalibrationMethod: { 1: 'Entered air temperature', 2: 'Circuit board temperature' }, aprsOperationMode: { 1: 'Tracker', 2: 'Weather' },
  buttonMode: { 0: 'Not used', 1: 'Hold to switch off', 2: 'Menu' }, rpm411Error: { 0: 'OK', 1: 'No response' },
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
let flight = null;                  // the simulated flight while it plays, see player
const now = () => performance.now() / 1000;
const live = () => !!flight || port === 'open' || port === 'live';
const quiet = () => !flight && frames > 0 && live() && now() - lastAt > 45;     // a transmission in Morse code takes half a minute

function forget() {                 // before another sonde speaks
  for (const k in tel) delete tel[k];
  frames = 0; lastAt = 0; records.length = 0; clocks.length = 0; path.length = 0;
  Object.values(charts).forEach(c => c.clear());
  supply = new Supply(); bursts = []; power = null;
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
    if (e.name !== 'NotFoundError') log('err', `Port not opened: ${e.message} It may be in use by another program.`);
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
  if (state === 'lost') log('warn', 'Adapter disconnected');
  if (error) log('err', `Port not reopened: ${error.message}`);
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
  countPower(at);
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

const heated = () => isHot(value('extHeaterTemperatureValue'), Number.isFinite(SERIES['spark-air'][0]()) ? value('mainTemperatureValue') : null);
const POOR_BATTERY = 2.75;          // V for two cells: lithium cells are nearly empty below it
// What can be wrong. dark: the red lamp of the sonde does not come on for it
const FAULTS = [
  { on: () => yes('sensorBoomMainTempError') && yes('sensorBoomHumidityModuleError'), title: 'Sensor boom: no signal', hint: 'Switch the radiosonde off and check that the boom is fully seated in its connector.' },
  { on: () => yes('sensorBoomMainTempError') && !yes('sensorBoomHumidityModuleError'), title: 'Air temperature sensor: no signal', hint: 'Switch the radiosonde off and check that the boom is fully seated in its connector.' },
  { on: () => yes('sensorBoomHumidityModuleError') && !yes('sensorBoomMainTempError'), title: 'Humidity sensor: no signal', hint: 'Switch the radiosonde off and check that the boom is fully seated in its connector.' },
  { on: () => yes('temperatureCheckError'), title: 'Temperature sensor check failed', hint: 'At start-up the two temperature sensors of the boom must agree within 3 °C. If the boom is still warm from heating, let it cool down and restart the radiosonde.' },
  { on: () => yes('humidityCheckError'), title: 'Humidity sensor check failed', hint: 'The sensor must exceed 115 °C and then read below 3 %RH. Repeat the check sheltered from the wind. If it fails again, replace the boom.' },
  { on: () => yes('calibrationError') && !yes('temperatureCheckError') && !yes('humidityCheckError'), title: 'Calibration failed', hint: 'The log shows the step that failed. Repeat the calibration or restart the radiosonde.' },
  { on: settings.damaged, title: 'Stored settings corrupted', hint: 'The radiosonde uses the settings of its firmware build instead. Open “Firmware settings” to view them and to store your changes again.' },
  { on: () => yes('rpm411Error'), title: 'Pressure sensor RPM411: no response', hint: 'Switch the radiosonde off and check the connector of the module.', guide: 'rpm411' },
  { on: () => value('gpsCfgNak') > 0, dark: true, title: 'Setting rejected by the GPS receiver', hint: 'Restart the radiosonde. If the fault persists, return to the default GPS settings in the Firmware Builder.' },
  { on: () => value('batV') > .5 && value('batV') < POOR_BATTERY && !HOT.has(tel.stage), dark: true, title: 'Low battery voltage', hint: 'Use new lithium cells for the flight.' },
  { on: () => ozoneCode() & 4, title: 'Ozone pump temperature too low', hint: 'Let the instrument warm up to at least 0 °C before launch.' },
  { on: () => ozoneCode() & 0x400, title: 'Ozone instrument: no battery voltage', hint: 'Check the batteries of the instrument and their connector.' },
  { on: () => ozoneCode() & ~0x404, title: () => `Ozone instrument: diagnostic code 0x${ozoneCode().toString(16).toUpperCase().padStart(4, '0')}`, hint: 'The codes are listed in the OIF411 manual.' },
];
const ozoneCode = () => { const c = parseInt(tel.ozoneDiagnostics, 10); return tel.xdataPortMode !== '3' || !Number.isFinite(c) || c === 65535 ? 0 : c; };
const text = t => typeof t === 'function' ? t() : t;

function faults() {
  const list = FAULTS.filter(f => f.on());
  return list.length || !yes('err') ? list : [{ title: 'Fault reported', hint: 'See the log for details.' }];
}

// kind: idle, wait, hot, good, bad or air. step: which of the steps is under way
function situation() {
  const s = tel.stage ?? '', sats = value('gpsSats') ?? 0, bad = faults(), say = (kind, step, title, words, more) => ({ kind, step, title, text: words, ...more });
  if (!flight) {
    if (!('serial' in navigator)) return say('idle', 0, 'Web Serial not supported', 'The cable connection requires a browser with Web Serial, such as Chrome, Edge or Opera on a computer. The simulated flight works in any browser.', { offer: 1 });
    if (port === 'closed') return say('idle', 0, 'Radiosonde connection', 'Connect the radiosonde through a 3.3 V USB-serial adapter (GND, RX and TX), then select its port.', { offer: 1 });
    if (port === 'lost') return say('bad', 0, 'Adapter disconnected', 'The connection resumes automatically when the adapter is plugged in again.');
    if (!frames && !s) return now() - openedAt < 12
      ? say('wait', 1, 'Waiting for data', 'Switch the radiosonde on with its button. The first data arrive within a few seconds.')
      : say('wait', 1, 'No data received', 'Check that the radiosonde is on and that RX and TX are not swapped: TX of the adapter connects to RX of the radiosonde. The cable mode must be enabled in the firmware, see “XDATA port” in the Firmware Builder.', { wiring: 1 });
    if (quiet()) return say('bad', 1, 'Data interrupted', 'No data received recently. Check that the radiosonde is on and that the cable is connected.');
  }
  if (s === '71') return bad.length ? say('bad', 6, 'Weather station: fault detected', `${text(bad[0].title)}. The affected values are omitted from the reports.`, { faults: bad }) : say('good', 6, 'Weather station in operation', 'Continuous measurement. Reports are transmitted at the interval set in the Firmware Builder.');
  if (s === '70') return say('wait', 4, 'Weather station: acquiring position', `The station needs an unobstructed view of the sky. The altitude is averaged for two minutes, then the first report is transmitted. ${sats} of 5 satellites.`);
  if (yes('beganFlying')) {
    const alt = show('gpsAlt'), rate = decimal(Math.abs(value('vVCalc') ?? 0), 1);
    if (yes('hasLanded')) return say('good', 4, 'Landed', `Maximum altitude ${show('maxAlt')}. The heaters are off, transmission of the position continues.`);
    if (yes('burstDetected')) return say('air', 3, 'Descent', `Altitude ${alt}, descent rate ${rate} m/s. Burst at ${show('maxAlt')}.`);
    return say('air', 2, 'Ascent', `Altitude ${alt}, ascent rate ${rate} m/s.`);
  }
  const hot = value('extHeaterTemperatureValue'), warm = heated() ? `Sensor temperature: ${decimal(hot, 0)} °C. ` : '';
  switch (s) {
    case '11': return say('wait', 3, 'Temperature calibration', 'Reference: the air temperature entered in the Firmware Builder. Keep the boom in still air.');
    case '12': return say('wait', 3, 'Temperature calibration', 'Reference: the temperature of the circuit board. No action is required.');
    case '13': return say('wait', 3, 'Temperature sensor check', 'The two temperature sensors of the boom must agree within 3 °C.');
    case '15': return say('wait', 3, 'Temperature sensor calibration', 'The temperature sensor of the humidity module is matched to the air temperature sensor. Keep the boom in still air.');
    case '20': return say('hot', 3, 'Humidity sensor reconditioning', `The sensor is heated far above 100 °C to remove contamination. ${warm}Do not touch the boom, and keep it away from flammable and heat-sensitive materials.`);
    case '21': return say('hot', 3, 'Zero humidity calibration', `Above 100 °C the sensor holds no moisture, and its capacitance is taken as 0 %RH. ${warm}Do not touch the boom. Perform indoors at 0 to 30 °C.`);
    case '22': return say('hot', 3, 'Humidity sensor reconditioning', `The sensor is heated to 138 °C for 30 seconds to remove contamination. ${warm}Do not touch the boom, and keep it away from flammable and heat-sensitive materials.`);
    case '23': return say('hot', 3, 'Humidity sensor check', `The heated sensor must read below 3 %RH. ${warm}Do not touch the boom.`);
    case '25': return say('wait', 3, 'Humidity range calibration', 'Waiting for the sensor to cool below 40 °C.');
    case '26': return say('wait', 3, 'Humidity range calibration', 'Hold the boom in air at 100 %RH, for example above boiling water.');
    case '27': return say('good', 3, 'Humidity range calibration complete', 'The radiosonde switches off. Enter the value in the Firmware Builder for the next build.');
    case '31': case '32': return bad.length ? say('bad', 4, ...heading(bad)) : sats >= 4 ? say('wait', 4, 'Position acquired', 'Transmission starts as soon as the receiver tracks more satellites.')
      : say('wait', 4, 'Acquiring position', 'The radiosonde needs an unobstructed view of the sky. Transmission is paused, because it interferes with the GPS receiver.');
  }
  if (STARTING.has(s) || !s) return say('wait', 2, 'Start-up', 'Initialization of the GPS receiver, the transmitter and the sensor boom.');
  if (bad.length) return say('bad', has5() ? 5 : 4, ...heading(bad));
  if (!has5()) return say('wait', 4, 'Acquiring position', `The radiosonde needs an unobstructed view of the sky. ${sats} of 5 satellites.`);
  if (heated()) return say('wait', 5, 'Humidity sensor cooling', `The sensor is cooling down after the check. ${warm}Do not touch the boom.`);
  if (tel.xdataPortMode === '3' && yes('ozoneConnErr')) return say('good', 6, 'Ready for the ozone instrument', 'Disconnect this cable and connect the OIF411 to the same socket before launch.');
  return say('good', 6, 'Ready for launch', 'Ground check passed. Disconnect the cable and close the case.');

  function heading(list) {
    return list.length === 1 ? [text(list[0].title), list[0].hint, { faults: list }] : [`${list.length} faults detected`, list.map(f => text(f.title)).join('. ') + '.', { faults: list }];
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
const AIR = pane('Air temperature', '°C', 2, 'temp'), RH = pane('Relative humidity', '%', 1, 'hum'), PRES = pane('Pressure', 'hPa', 2, 'pres'), BATT = pane('Battery voltage', 'V', 2, 'volt');
// id of the canvas: its panes. The colour belongs to the quantity, not to the card.
const PANES = {
  'spark-air': [{ ...AIR, span: 2 }], 'spark-rh': [{ ...RH, span: 10 }], 'spark-pres': [{ ...PRES, span: 2 }], 'spark-alt': [pane('Altitude', 'm', 0, 'blue', 20)], 'spark-sats': [pane('Satellites', '', 0, 'aqua', 4)], 'spark-batt': [{ ...BATT, span: .2 }],
  'chart-air': [AIR], 'chart-rh': [RH], 'chart-pres': [PRES], 'chart-module': [pane('Humidity sensor temperature', '°C', 1, 'temp')],
  'chart-board': [pane('Circuit board temperature', '°C', 1, 'temp')], 'chart-mcu': [pane('Processor temperature', '°C', 1, 'temp')], 'chart-radio': [pane('Transmitter temperature', '°C', 0, 'temp')], 'chart-rpm': [pane('RPM411 temperature', '°C', 1, 'temp')],
  'chart-batt': [BATT], 'chart-heat': [pane('Heating power', '%', 0, 'power', 100), pane('Humidity sensor temperature', '°C', 1, 'temp')], 'chart-ref': [pane('Heating power', '%', 0, 'power', 100), pane('Circuit board temperature', '°C', 1, 'temp')],
  'chart-alt': [pane('Altitude', 'm', 0, 'blue', 20)], 'chart-climb': [pane('Vertical speed', 'm/s', 1, 'aqua', 2)],
  'chart-o3': [pane('Ozone partial pressure', 'mPa', 3, 'ozone')], 'chart-ppb': [pane('Ozone mixing ratio', 'ppb', 1, 'ozone')], 'chart-cell': [pane('Cell current', 'µA', 3, 'ozone')], 'chart-pump': [pane('Pump temperature', '°C', 1, 'temp')],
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
    ['Solar radiation correction', 'solarCorrection', 'Heating of the sensor by sunlight, already subtracted from the air temperature. Zero on the ground.'],
    ['Relative humidity before the lag correction', 'humidityRawValue', 'Values above 100 % indicate a wet or iced sensor.'],
    ['Pressure sensor RPM411, uncorrected', 'rpm411Pressure', 'Reading of the module, before its correction factor and the filter. The correction factor is the pressure of a reference barometer divided by this value.'],
    ['Pressure source', 'pressureMode'], ['Sea-level pressure', 'seaLevelPressure', 'Used only if the pressure is derived from the altitude.'],
    ['Humidity sensor capacitance', 'humidityCapacitance'],
  ],
  'gc-calibration': [
    ['Calibration', 'measurementMode'], ['Sensor boom', 'sensorBoomEnable'], ['Sensor boom serial number', 'boomSerialNumber', '', 'factory'], ['RPM411 serial number', 'RPM411SerialNumber'],
    ['Temperature calibration', 'autoTemperatureCalibration', '', 'nfw'], ['Temperature calibration method', 'autoTemperatureCalibrationMethod', '', 'nfw'], ['Reference air temperature', 'environmentStartupAirTemperature', '', 'nfw'],
    ['Air temperature sensor, scale factor', 'mainTemperatureScale'], ['Humidity sensor temperature, scale factor', 'extHeaterTemperatureScale'],
    ['Zero humidity calibration', 'zeroHumidityCalibration', '', 'nfw'], ['Capacitance at 0 %RH', 'drySensorCapacitance'], ['Humidity range scale', 'humidityRangeScale', '', 'nfw'],
  ],
  'gc-power': [
    ['Low voltage warning', () => value('vBatWarnValue') > 0 ? decimal(value('vBatWarnValue'), 2) + ' V' : NOT_YET(tel.vBatWarnValue) ? DASH : 'Off'], ['Cut-off voltage', () => value('batteryCutOffVoltage') > 0 ? decimal(value('batteryCutOffVoltage'), 2) + ' V' : NOT_YET(tel.batteryCutOffVoltage) ? DASH : 'Off'],
    ['Power saving after landing', 'ultraPowerSaveAfterLanding'], ['Button', 'buttonMode'], ['LEDs', 'ledStatusEnable'], ['LEDs off above', () => value('ledAutoDisableHeight') === 0 ? 'Disabled' : show('ledAutoDisableHeight')],
    ['Operating time', () => { const s = value('millis') / 1000; return s ? s < 5400 ? `${Math.round(s / 60)} min` : `${(s / 3600).toFixed(1)} h` : DASH; }], ['Internal temperature, min. to max.', () => NOT_YET(tel.minInternalTemp) ? DASH : `${show('minInternalTemp', false)} to ${show('maxInternalTemp')}`],
  ],
  'gc-place': [
    ['Latitude', coordinate('gpsLat', 'N', 'S')], ['Longitude', coordinate('gpsLong', 'E', 'W')], ['Altitude (MSL)', 'gpsAlt'], ['Ground speed', 'gpsSpeedKph'], ['Vertical speed', 'vVCalc'],
    ['Horizontal accuracy', plus('gpsHAcc')], ['Vertical accuracy', plus('gpsVAcc')], ['Speed accuracy', plus('gpsSAcc')], ['PDOP', 'gpsHdop', 'Position dilution of precision, from the geometry of the satellites. Below 2 very good, above 5 poor.'], ['UTC', utc],
  ],
  'gc-receiver': [
    ['Mode', 'gpsOperationMode'], ['Current power mode', 'currentGPSPowerMode'], ['Tracking profile', 'gpsTrackProfile', '', 'm10'], ['Power save state of the receiver', 'gpsPsmState', '', 'm10'], ['Update rate', 'gpsUpdateRate'], ['Dynamic model', 'gpsDynModel'],
    ['Additional constellation', 'gpsSecondaryGnss', 'In addition to GPS and Galileo.', 'm10'], ['QZSS', 'gpsQzss', '', 'm10'], ['SBAS', 'gpsSbas'], ['Radio silence until the fix', 'improvedGpsPerformance'],
    ['Jamming indicator', () => NOT_YET(tel.gpsJamInd) ? DASH : `${tel.gpsJamInd} / 255`, 'Strength of a continuous interfering signal, as estimated by the receiver.', 'm10'], ['Spoofing detection', 'gpsSpoofState', '', 'm10'],
    ['Implausible position', 'gpsJamWarning', 'The movement is physically impossible, or the receiver suspects spoofing.'], ['Rejected settings', 'gpsCfgNak'], ['Receiver restarts', 'gpsResetCounter'],
  ],
  'gc-flight': [
    ['Launch detected', 'beganFlying'], ['Burst detected', 'burstDetected'], ['Landing detected', 'hasLanded'], ['Maximum altitude', 'maxAlt'], ['Maximum ascent rate', 'maxAscentRate'], ['Maximum descent rate', 'maxDescentRate'], ['Maximum ground speed', 'maxSpeed'],
    ['Air temperature, min. to max.', () => NOT_YET(tel.minMainTemperature) ? DASH : `${show('minMainTemperature', false)} to ${show('maxMainTemperature')}`], ['Launch detection threshold', 'flightStartClimbThreshold', 'Gain in altitude that counts as a launch.'],
  ],
  'gc-recorder': [
    ['Callsign', 'callsign'], ['Transmitter', 'radioEnablePA'], ['Data recorder', 'dataRecorderEnable'], ['Recording interval', () => value('dataRecorderInterval') ? every(value('dataRecorderInterval') / 1000) : DASH], ['Recording in flight only', 'dataRecorderFlightNoiseFiltering'],
  ],
  'gc-ozone-rows': [
    ['Cell current', 'ozoneCurrentUa'], ['Pump current', 'ozonePumpCurrentMa'], ['Battery voltage', 'ozoneBatteryV'], ['External voltage', 'ozoneExtV'], ['Surface pressure', () => value('ozoneGroundP0') > 0 ? decimal(value('ozoneGroundP0'), 1) + ' hPa' : DASH],
    ['Serial number', 'ozoneSerial'], ['OIF411 firmware', 'ozoneFwVer'],
  ],
};
const every = s => s % 60 ? `${s} s` : `${s / 60} min`;
function utc() { const t = ['gpsHours', 'gpsMinutes', 'gpsSeconds'].map(value); return t.some(x => x > 0) ? t.map(x => String(x ?? 0).padStart(2, '0')).join(':') : DASH; }

const cells = [];                    // [element, function that returns its text]
for (const id in TABLES) for (const [name, source, why, only] of TABLES[id]) {
  const dd = make('dd', { textContent: DASH }), row = make('div', {}, make('dt', {}, name, ...(why ? [help(name, why)] : [])), dd);
  if (only) row.className = 'only-' + only;
  $(id).append(row);
  cells.push([dd, typeof source === 'function' ? source : () => show(source)]);
}
$('gc-budget-title').append(help('Power budget', ABOUT));
root.querySelectorAll('[data-f]').forEach(el => cells.push([el, () => show(el.dataset.f, el.dataset.unit !== 'no')]));

/* ── Ground check ───────────────────────────────────────────────────────────────────────────── */
const STEPS = ['Cable', 'Power', 'Start-up', 'Sensors', 'Position', 'Ready'], PHASES = ['Ground check', 'Launch', 'Ascent', 'Descent', 'Landing'];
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
  write('gc-source', flight ? 'Simulated flight' : port === 'closed' ? 'No radiosonde connected' : [tel.isRSM4x2 === '1' ? 'RSM4x2' : tel.isRSM4x4 === '1' ? 'RSM4x4' : '', (tel.fwVer ?? '').match(/v[\d.]+(-\w+)?/)?.[0] ?? '', speed && port !== 'lost' ? `${speed} baud` : ''].filter(Boolean).join(', '));

  const altitude = placed() ? Math.max(0, value('gpsAlt')) : 150, hot = value('extHeaterTemperatureValue') ?? 0, on = live() && frames > 0 && !quiet();
  view?.set({
    lamp: lamp(), heat: on ? hot : 0, altitude, view: HOT.has(tel.stage) && !flying ? 'boom' : flying && !yes('hasLanded') ? 'air' : 'sonde', flying: flying && !yes('hasLanded'), falling: yes('burstDetected') && !yes('hasLanded'),
    labels: !on || STARTING.has(tel.stage) ? {} : { air: Number.isFinite(SERIES['spark-air'][0]()) ? show('mainTemperatureValue') : '',
      humidity: heated() ? `Heated, ${decimal(hot, 0)} °C` : Number.isFinite(SERIES['spark-rh'][0]()) ? `${show('humidityValue')}` : '',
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
    if (tel.sensorBoomEnable === '0') add('off', 'Sensor boom', 'Disabled');
    else {
      yes('sensorBoomMainTempError') ? add('bad', 'Air temperature', 'No signal') : add('good', 'Air temperature', show('mainTemperatureValue'));
      tel.humidityModuleEnable === '0' ? add('off', 'Relative humidity', 'Disabled') : yes('sensorBoomHumidityModuleError') ? add('bad', 'Relative humidity', 'No signal') : add('good', 'Relative humidity', heated() ? 'Sensor heated' : show('humidityValue'));
      const failed = yes('calibrationError') || yes('temperatureCheckError') || yes('humidityCheckError');
      if (!NOT_YET(tel.measurementMode)) add(failed ? 'bad' : checking ? 'wait' : 'good', factory() ? 'Sensor check' : 'Calibration', failed ? 'Failed' : checking ? 'In progress' : 'Passed');
    }
    if (tel.pressureMode === '1') yes('rpm411Error') ? add('bad', 'Pressure', 'RPM411: no response') : add('good', 'Pressure', `${show('pressureValue')} (RPM411)`);
    else if (tel.pressureMode === '2') add(has5() ? 'good' : 'wait', 'Pressure', has5() ? `${show('pressureValue')} (derived)` : 'Requires a GPS fix');
    if (tel.gpsOperationMode === '0') add('off', 'Position', placed() ? 'Fixed, GPS off' : 'GPS off');
    else add(has5() ? 'good' : 'wait', 'Position', has5() ? `${tel.gpsSats ?? DASH} satellites${value('gpsHAcc') ? `, ±${show('gpsHAcc')}` : ''}` : `${value('gpsSats') ?? 0} of 5 satellites`);
    if (value('gpsCfgNak') > 0) add('bad', 'GPS settings', 'Rejected by the receiver');
    if (yes('gpsJamWarning')) add('bad', 'GPS position', 'Implausible');
    if (value('batV') > .5) add(value('batV') < POOR_BATTERY && !HOT.has(s) ? 'bad' : 'good', 'Battery voltage', show('batV'));
    if (!NOT_YET(tel.radioEnablePA)) {
      const on = Object.keys(onAir()).map(m => MODES[m].name);
      tel.radioEnablePA === '0' ? add('off', 'Transmitter', 'Disabled') : add(on.length || s === '71' ? 'good' : 'off', 'Transmitter', on.length ? on.join(', ') : 'No mode enabled');
    }
    if (ozone()) ozoneCode() ? add('bad', 'Ozone instrument', 'Fault') : yes('ozoneConnErr') ? add('wait', 'Ozone instrument', 'Not connected') : tel.ozoneDiagnostics === '65535' ? add('wait', 'Ozone instrument', 'No data yet') : add('good', 'Ozone instrument', show('ozoneP3mPa'));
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
const map = new TrackMap($('gc-map'));
const drawMap = () => map.draw(path, placed() ? [value('gpsLat'), value('gpsLong')] : null, { zoom: flight ? 9 : 14, follow: !!flight });

const SYSTEMS = [['GPS', 'satGps'], ['Galileo', 'satGal'], ['BeiDou', 'satBds', 'm10'], ['GLONASS', 'satGlo', 'm10'], ['SBAS', 'satSbas']];
const bars = SYSTEMS.map(([name, key, only]) => {
  const bar = make('i'), b = make('b', { textContent: DASH }), row = make('div', { className: only ? 'only-' + only : '' }, make('span', { textContent: name }), make('span', { className: 'bar' }, bar), b);
  $('gc-systems').append(row);
  return () => { const n = value(key); write(b, n === null ? DASH : String(n)); bar.style.width = Math.min(100, (n ?? 0) / 14 * 100) + '%'; };
});

const PREFIX = { pip: 'pip', horusV3: 'horusV3', horusV2: 'horus', aprs: 'aprs', rtty: 'rtty', morse: 'morse', sounding: 'sounding' };
function onAir() {
  const modes = {};
  if (tel.radioEnablePA === '0' || tel.stage === '70' || tel.stage === '71') return modes;
  for (const m in PREFIX) if (yes(PREFIX[m] + 'Enable')) modes[m] = { period: m === 'sounding' ? yes('hasLanded') ? 10 : 1 : value(PREFIX[m] + 'TimeSyncSeconds'), offset: value(PREFIX[m] + 'TimeSyncOffsetSeconds') ?? 0, mhz: value(PREFIX[m] + 'FrequencyMhz') };
  return modes;
}
// The reference area is heated in bursts: what counts is the mean over a minute
let supply = new Supply(), bursts = [], power = null;
function countPower(at) {
  if (tel.isRSM4x4 !== '1' || !frames) return;
  bursts = [...bursts.filter(([t]) => at - t < 60), [at, refPower() || 0]];
  power = budget({ heater: heatPower() || 0, sensor: value('extHeaterTemperatureValue'), reference: bursts.reduce((sum, b) => sum + b[1], 0) / bursts.length, gps: value('gpsOperationMode') ?? 2, saving: value('gpsPsmState') > 2, module: rpm(), boom: boom(),
    modes: Object.entries(onAir()).map(([mode, m]) => ({ mode, power: value(PREFIX[mode] + 'RadioPower') ?? 7, period: m.period })) });
  if (supply.started === null && value('millis') > 0) supply.started = at - value('millis') / 1000;
  supply.add(at, power.total, value('batV'), value('thermistorTemp'));
}
function drawPower() {
  $('gc-budget-none').hidden = !!power;
  if (power) drawBudget($('gc-budget'), power, supply, value('batV')); else $('gc-budget').replaceChildren();
}
let air = null, airKey = '';
function drawRadio() {
  const modes = onAir(), key = JSON.stringify(modes);
  if (!air) {
    air = new RadioView($('gc-air'), () => [{ name: 'Sonde', modes: onAir() }]);
    air.clock = () => flight ? Date.UTC(2026, 0, 1, 10) + player.time * 1000 : Date.now() + (clocks.length ? Math.max(...clocks) * 1000 : 0);
  }
  if (key === airKey) return;
  airKey = key;
  air.lines.style.height = air.height() + 'px'; air.wake();
  const any = Object.keys(modes).length > 0;
  $('gc-air').hidden = !any; $('gc-air-none').hidden = any;
  write('gc-air-none', !frames ? 'Shown once a radiosonde is connected.' : tel.stage === '70' || tel.stage === '71' ? 'A weather station has no fixed time slots: it transmits at the interval set in the Firmware Builder plus a random delay.' : tel.radioEnablePA === '0' ? 'Transmitter disabled.' : 'No radio mode enabled.');
  $('gc-modes').replaceChildren(...Object.keys(PREFIX).filter(m => !NOT_YET(tel[PREFIX[m] + 'Enable']) && !(tel.isRSM4x2 === '1' && (m === 'horusV2' || m === 'rtty'))).map(m => {
    const p = PREFIX[m], on = yes(p + 'Enable'), offset = value(p + 'TimeSyncOffsetSeconds');
    const call = { horusV3: tel.horus_v3_callsign, horusV2: `ID ${tel.horusPayloadId}`, aprs: `${tel.aprsCall}-${tel.aprsSsid}`, sounding: tel.soundingCallsign }[m] ?? tel.callsign;
    const name = make('td', {}, make('i'), MODES[m].name);
    name.firstChild.style.background = `var(${MODES[m].color})`;
    return make('tr', { className: on ? '' : 'off' }, name, ...(on ? [`${value(p + 'FrequencyMhz')?.toFixed(3) ?? DASH} MHz`, `${every(modes[m]?.period ?? value(p + 'TimeSyncSeconds') ?? 0)}${offset ? `, offset ${offset} s` : ''}`, show(p + 'RadioPower'), m === 'pip' ? '' : call ?? ''] : ['Off', '', '', '']).map(t => make('td', { textContent: t })));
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
  if (!link || !(port === 'open' || port === 'live')) return log('warn', 'No radiosonde connected');
  // v77 and older add a command to the one still running ("CMD:HUMDEBUGCMD:STOP"). A blank line longer than their buffer clears it.
  try { await link.write(' '.repeat(40) + '\r\n' + command + '\r\n'); log('info', `Sent ${command}`); } catch (e) { log('err', `Command not sent: ${e.message}`); }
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
const HEAT = 'The humidity sensor is heated to more than 130 °C. Do not touch the boom, and keep it away from flammable and heat-sensitive materials.';
const COMMANDS = {
  humcheck: { title: 'Start the humidity sensor check?', html: `The sensor is reconditioned by heating and must then read dry. Duration: about one minute. ${HEAT}`, go: () => send('CMD:HUMCHECK') },
  recondition: { title: 'Start the humidity sensor reconditioning?', html: `Heating removes contamination from the sensor. Duration: about one minute. ${HEAT}`, go: () => send('CMD:RECONDITION') },
  zerohum: { title: 'Start the zero humidity calibration?', html: `The sensor is heated until it holds no moisture, and its capacitance is then taken as 0 %RH. ${HEAT}`, go: () => send('CMD:ZEROHUM') },
  tempcal: { title: 'Start the temperature calibration?', html: 'The temperature sensors are compared with the reference selected in the Firmware Builder. The boom must have cooled down.', go: () => send('CMD:TEMPCAL') },
  range: { title: 'Start the humidity range calibration?', html: 'This requires air at 100 %RH, for example above hot water. A window with the readings opens when the radiosonde is ready. Transmission is paused until the calibration is stopped, for 30 minutes at most.', go: () => send('CMD:HUMDEBUG') },
  restart: { title: 'Restart the radiosonde?', html: 'The entire start-up is repeated, including the sensor check.', go: () => insist('CMD:REBOOT', /^Rebooting/) },
  off: { title: 'Switch the radiosonde off?', html: 'The LED blinks red three times. Use the button to switch it on again.', go: () => insist('CMD:SHUTDOWN', /^SHUTDOWN/) },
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
  write('range-text', s === '25' ? 'Waiting for the sensor to cool below 40 °C. Prepare the hot water meanwhile.' : 'Hold the boom in saturated air, for example above hot water, with the sensor facing up so that no drops form on it. The highest reading is taken as 100 %RH: wait until the scale stops changing. Typical values: 0.97 to 1.02.');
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
const player = new Player($('gc-player'), { show: play, leave: stopFlight, pace: time => time < START - 30 ? 10 : 60 });       // the start in detail, then in a few minutes to the landing
async function startFlight() {
  if (link) await link.close();
  $('gc-play').disabled = true;
  let profile;
  try {
    const r = await fetch(new URL('../demo/flight.json', import.meta.url));
    if (!r.ok) throw new Error(`error ${r.status}`);
    const data = await r.json(), first = {}, names = NFW_FIELDS;
    data.start.forEach((v, i) => { if (names[i]) first[names[i]] = v; });
    const steps = data.frames.map(([t, d]) => [t, Object.fromEntries(Object.entries(d).map(([i, v]) => [names[i], v]))]);
    let alt = 0;
    profile = steps.map(([t, d]) => [t, alt = d.gpsAlt === undefined ? alt : parseFloat(d.gpsAlt)]);
    flight = { first, steps, log: data.log, n: 0, l: 0 };
  } catch (e) { log('err', `Simulated flight not available: ${e.message}`); return; } finally { $('gc-play').disabled = false; }
  player.start(profile);
  $('gc-now').scrollIntoView({ block: 'nearest', behavior: calm.matches ? 'auto' : 'smooth' });
}
function stopFlight() {
  if (!flight) return;
  flight = null;
  player.stop();
  forget(); soon();
}
function play(time, back) {          // everything up to this time
  const f = flight, clock = t => new Date(Date.UTC(2026, 0, 1, 10) + t * 1000).toISOString().slice(11, 19);
  if (back) { forget(); f.n = f.l = 0; Object.assign(tel, f.first); drawChecks.key = airKey = ''; }
  while (f.n < f.steps.length && f.steps[f.n][0] <= time) { const [t, d] = f.steps[f.n++]; d.millis = String(Math.round(t * 1000)); frame(d, t); }
  const lines = [];
  while (f.l < f.log.length && f.log[f.l][0] <= time) lines.push(f.log[f.l++]);
  for (const [t, line] of lines.slice(-300)) { const m = line.match(/^\[(\w+)\]:\s*(.*)/); if (m) log(m[1], m[2], clock(t)); }
  if (back) soon();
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
  if (tab === 'power') drawPower();
  if (tab === 'radio') drawRadio();
  if (tab === 'all') drawAll();
  const on = !!link;
  for (const b of root.querySelectorAll('[data-do="connect"]')) { b.disabled = !('serial' in navigator); write(b.lastChild, on ? 'Disconnect' : 'Connect'); b.classList.toggle('btn-slate', on); b.classList.toggle('btn-green', !on); }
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
  if (name === 'gps') map.open().then(drawMap).catch(() => write('gc-map-note', 'The map could not be loaded.'));
  if (name === 'log') toEnd();
  if (name === 'settings') settings.enter(); else settings.leave();
  if (scrollY > 120) scrollTo(0, 0);
  refresh();
}

const ACTIONS = {
  connect, play: startFlight,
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
