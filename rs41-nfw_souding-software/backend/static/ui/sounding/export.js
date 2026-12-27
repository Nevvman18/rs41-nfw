// The formats in which a sounding leaves the page. Every function returns a text, or bytes for BUFR.
import { fromOf, geopotential, speedOf } from './flight.js';
import { clean, indices } from './profile.js';

const iso = (t, digits = 23) => new Date(t).toISOString().slice(0, digits);
const text = (x, digits) => x === null || x === undefined || !Number.isFinite(x) ? '' : (+x.toFixed(digits) || 0).toFixed(digits);
const between = (a, b, x) => a === null || b === null ? null : a + (b - a) * x;

/* ── CSV: every frame, with everything in it ────────────────────────────────────────────────── */
const COLUMNS = [
  ['time_utc', x => iso(x.t) + 'Z'], ['frame', x => x.d.number], ['phase', (x, s) => s],
  ['latitude_deg', x => text(x.d.lat, 7)], ['longitude_deg', x => text(x.d.lon, 7)], ['altitude_m', x => text(x.z, 1)],
  ['pressure_hpa', x => text(x.d.pressure, 3)], ['temperature_c', x => text(x.d.air, 2)], ['humidity_percent', x => text(x.d.humidity, 2)], ['dew_point_c', x => text(x.dew, 2)],
  ['wind_speed_ms', (x, s, w) => text(w && speedOf(w), 2)], ['wind_from_deg', (x, s, w) => text(w && fromOf(w), 1)], ['vertical_speed_ms', x => text(x.d.climb, 2)], ['ground_speed_ms', x => text(x.d.altitude === null ? null : x.d.speed, 2)], ['course_deg', x => text(x.d.altitude === null ? null : x.d.heading, 2)],
  ['ozone_mpa', x => text(x.d.ozone?.pressure, 3)], ['ozone_cell_ua', x => text(x.d.ozone?.current, 4)], ['ozone_pump_c', x => text(x.d.ozone?.pump, 2)], ['ozone_pump_v', x => text(x.d.ozone?.battery, 1)], ['ozone_pump_ma', x => text(x.d.ozone?.pumpCurrent, 0)],
  ['gps_time_utc', x => x.d.time === null ? '' : iso(x.d.time) + 'Z'], ['gps_altitude_m', x => text(x.d.altitude, 2)], ['satellites', x => x.d.satellites], ['pdop', x => text(x.d.dop, 1)], ['position_accuracy_m', x => text(x.d.accuracy.place, 1)], ['gps_trusted', x => x.d.usable && !x.d.deceived ? 1 : 0],
  ['pressure_measured', x => x.d.measured ? 1 : 0], ['rpm411_hpa', x => text(x.d.raw.pressure, 3)], ['rpm411_c', x => text(x.d.module, 0)],
  ['temperature_sensor_ohm', x => text(x.d.raw.air, 3)], ['humidity_sensor_c', x => text(x.d.sensor, 2)], ['humidity_sensor_ohm', x => text(x.d.raw.sensor, 3)], ['humidity_sensor_pf', x => text(x.d.raw.humidity, 4)], ['humidity_at_sensor_percent', x => text(x.d.sensorHumidity, 2)], ['humidity_heater_percent', x => x.d.heater],
  ['solar_correction_k', x => text(x.d.inner?.solar, 3)], ['humidity_without_lag_correction_percent', x => text(x.d.inner?.humidity, 2)], ['reference_heater_percent', x => text(x.d.inner?.reference, 0)],
  ['cutout_c', x => text(x.d.inner?.cutout, 2)], ['radio_c', x => text(x.d.inner?.radio, 1)], ['processor_c', x => text(x.d.inner?.processor, 2)],
  ['battery_v', x => text(x.d.battery, 3)], ['electronics_c', x => x.d.inside], ['stage', x => x.d.stage.toString(16).padStart(2, '0')],
  ['received_utc', x => iso(x.at) + 'Z'], ['signal_to_noise_db', x => text(x.snr, 1)], ['corrected_bytes', x => x.wrong ?? '']];
export function toCsv(flight) {
  const { release, top, landed } = flight.phases();
  const phase = i => release === null || i < release ? 'ground' : landed !== null && i >= landed ? 'landed' : top !== null && i > top ? 'descent' : 'ascent';
  const winds = new Map([...flight.levels(), ...flight.levels(true)].map(l => [l.index, l.wind]));
  return [COLUMNS.map(c => c[0]).join(), ...flight.points.map((x, i) => COLUMNS.map(c => c[1](x, phase(i), winds.get(i) ?? null)).join())].join('\n') + '\n';
}

/* ── KML: the way of the sonde, for Google Earth ────────────────────────────────────────────── */
const xml = s => String(s).replace(/[&<>"]/g, c => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' }[c]));
export function toKml(flight, name) {
  const { seen, release, top, landed } = flight.phases(), all = flight.points, at = x => `${x.d.lon.toFixed(6)},${x.d.lat.toFixed(6)},${x.d.altitude.toFixed(0)}`;
  const line = [];
  for (const x of all) if (x.d.lat !== null && x.d.usable && !x.d.deceived && (!line.length || x.t - line.at(-1).t >= 4900)) line.push(x);
  const place = (title, i) => i === null || all[i].d.lat === null ? '' : `<Placemark><name>${title}</name><description>${iso(all[i].t, 19).replace('T', ' ')} UTC, ${Math.round(all[i].d.altitude)} m</description><Point><altitudeMode>absolute</altitudeMode><coordinates>${at(all[i])}</coordinates></Point></Placemark>\n`;
  return `<?xml version="1.0" encoding="UTF-8"?>\n<kml xmlns="http://www.opengis.net/kml/2.2"><Document><name>${xml(name)}</name>
<Style id="way"><LineStyle><color>ff2c6bff</color><width>3</width></LineStyle><PolyStyle><color>332c6bff</color></PolyStyle></Style>
${place(seen ? 'Release' : 'First frame', release)}${place('Burst', top)}${place('Landing', landed)}<Placemark><name>Flight</name><styleUrl>#way</styleUrl><LineString><extrude>1</extrude><altitudeMode>absolute</altitudeMode><coordinates>
${line.map(at).join('\n')}
</coordinates></LineString></Placemark></Document></kml>\n`;
}

/* ── SPC text, which SHARPpy opens ──────────────────────────────────────────────────────────── */
export function toSharppy(levels, name) {
  const all = clean(levels), out = [], none = '-9999.00', put = x => (x === null ? none : x.toFixed(2)).padStart(10);
  // About 900 levels at most, the program gets slow with more. It refuses a height that is not above the last one
  let height = -Infinity;
  for (const l of all) if ((!out.length || l.p < out.at(-1).p * .995) && !(l.z <= height)) { out.push(l); height = l.z ?? height; }
  if (!out.length) return '';
  const rows = out.map(l => [l.p, geopotential(l.z, l.lat ?? 45), l.air, l.dew, l.wind && fromOf(l.wind), l.wind && speedOf(l.wind) * 1.943844].map(put).join(','));
  const [, y, m, d, h, min] = /^\d\d(\d\d)-(\d\d)-(\d\d)T(\d\d):(\d\d)/.exec(iso(out[0].t));
  return `%TITLE%\n ${name.replace(/[^A-Za-z0-9-]/g, '') || 'NFW'}   ${y}${m}${d}/${h}${min}${out[0].lat === null ? '' : ` ${out[0].lat.toFixed(4)},${out[0].lon.toFixed(4)}`}\n\n   LEVEL       HGHT       TEMP       DWPT       WDIR       WSPD\n-------------------------------------------------------------------\n%RAW%\n${rows.join('\n')}\n%END%\n`;
}

/* ── BUFR: the message with which weather services exchange soundings ───────────────────────────
   Edition 4 with the template 3 09 057 of the WMO (high resolution). The position is that of the release,
   identifiers of a station stay empty: only a national service gives them out. */
class Bits {
  constructor() { this.bytes = []; this.bit = 0; }
  put(value, width) { for (let i = width - 1; i >= 0; i--) { if (!(this.bit++ & 7)) this.bytes.push(0); if (Math.floor(value / 2 ** i) % 2) this.bytes[this.bytes.length - 1] |= 128 >> ((this.bit - 1) & 7); } }
  // value * 10^scale - reference, as the tables of the WMO prescribe. null, or what does not fit = all bits set
  number(value, width, scale = 0, reference = 0) {
    const most = 2 ** width - 1, x = value === null || value === undefined || !Number.isFinite(value) ? most : Math.round(value * 10 ** scale) - reference;
    this.put(x < 0 || x > most ? most : x, width);
  }
  letters(value, count) { for (let i = 0; i < count; i++) this.put(value ? (value.charCodeAt(i) || 32) & 127 : 255, 8); }
}
const STANDARD = [1000, 925, 850, 700, 500, 400, 300, 250, 200, 150, 100, 70, 50, 30, 20, 10, 7, 5];
const FLAG = { surface: 1, standard: 2, tropopause: 3, wind: 4, freezing: 16 }, flag = names => names.reduce((s, n) => s + 2 ** (18 - FLAG[n]), 0);

export function toBufr(flight, { frequency = null, solar = null, lag = null, version = '' } = {}) {
  const all = clean(flight.levels()), first = all[0], { seen, top } = flight.phases(), about = indices(all, seen);
  if (!about || first.lat === null) return null;
  // Every second, and in between the standard pressures
  const levels = [];
  for (let i = 0; i < all.length; i++) {
    const b = all[i], a = all[i - 1];
    if (a && b.z - a.z < 1000) for (const p of STANDARD) if (p < a.p && p > b.p) {
      const x = Math.log(a.p / p) / Math.log(a.p / b.p), wind = a.wind && b.wind ? [between(a.wind[0], b.wind[0], x), between(a.wind[1], b.wind[1], x)] : null;
      levels.push({ t: between(a.t, b.t, x), z: between(a.z, b.z, x), lat: between(a.lat, b.lat, x), lon: between(a.lon, b.lon, x), p, air: between(a.air, b.air, x), dew: between(a.dew, b.dew, x), wind, flags: ['standard'] });
    }
    levels.push({ ...b, flags: a || !seen ? [] : ['surface'] });
  }
  const mark = (name, z) => { if (z === null || z === undefined) return; levels.reduce((a, b) => Math.abs(b.z - z) < Math.abs(a.z - z) ? b : a).flags.push(name); };
  mark('wind', about.fastest?.z); mark('tropopause', about.tropopause?.z); mark('freezing', about.freezing);
  if (levels.length > 65000) return null;

  const b = new Bits(), date = new Date(first.t), measured = flight.points[flight.phases().release].d.measured;
  b.number(null, 4); b.number(null, 16); b.number(null, 16); b.letters('', 16);                                          // WIGOS identifier
  b.number(null, 7); b.number(null, 10); b.letters(flight.call || 'NFW', 9); b.number(90, 8);                            // station, mobile identifier, type of the sonde: not in the list
  b.number(solar === null ? null : solar ? 5 : 0, 4); b.number(8, 7); b.number(7, 4);                                    // corrected by the sonde itself; satellite navigation
  b.letters(`NFW ${(flight.id >>> 0).toString(16).toUpperCase().padStart(8, '0')}`, 20); b.number(null, 14); b.number(null, 3); b.letters('', 4);
  b.number(null, 4); b.number(null, 5); b.number(lag === null ? null : lag ? 1 : 0, 5); b.number(null, 6); b.number(frequency, 15, -5);
  for (const width of [6, 5, 12, 4, 4, 13, 10]) b.number(null, width);                                                  // the balloon
  b.number(measured ? 3 : 1, 5); b.number(4, 5); b.number(8, 5); b.number(null, 2); b.number(1, 4);                      // sensors: silicon capacitor or GPS, resistance, heated capacitance
  b.letters(`RS41-NFW ${version}`.trim(), 12); b.number(top === null ? null : 1, 5);
  // 18: this is the time of the release
  b.number(seen ? 18 : null, 5); b.number(date.getUTCFullYear(), 12); b.number(date.getUTCMonth() + 1, 4); b.number(date.getUTCDate(), 6);
  b.number(date.getUTCHours(), 5); b.number(date.getUTCMinutes(), 6); b.number(date.getUTCSeconds(), 6);
  b.number(first.lat, 25, 5, -9000000); b.number(first.lon, 26, 5, -18000000);
  const ground = seen ? first.z : null;
  b.number(ground, 17, 1, -4000); b.number(ground, 17, 1, -4000); b.number(ground, 17, 0, -1000); b.number(null, 4);
  for (const width of [6, 4, 11, 6, 6, 6, 6, 15]) b.number(null, width);                                                // clouds, sea
  b.number(levels.length, 16);
  const start = Math.floor(first.t / 1000) * 1000;
  for (const l of levels) {
    b.number((l.t - start) / 1000, 15, 0, -8192); b.number(flag(l.flags), 18);
    b.number(l.p * 100, 18); b.number(geopotential(l.z, l.lat ?? first.lat), 21, 1, -10000);
    b.number(l.lat === null ? null : l.lat - first.lat, 25, 5, -9000000); b.number(l.lon === null ? null : l.lon - first.lon, 26, 5, -18000000);
    b.number(l.air + 273.15, 16, 2); b.number(l.dew === null ? null : l.dew + 273.15, 16, 2);
    b.number(l.wind ? Math.round(fromOf(l.wind)) || 360 : null, 9); b.number(l.wind && speedOf(l.wind), 12, 1);
  }
  b.number(0, 8);                                                                                                       // no wind shear

  const u = (x, n) => Array.from({ length: n }, (_, i) => Math.floor(x / 256 ** (n - 1 - i)) & 255);
  const one = [...u(22, 3), 0, ...u(65535, 2), ...u(0, 2), 0, 0, 2, 6, 255, MASTER, 0, ...u(date.getUTCFullYear(), 2), date.getUTCMonth() + 1, date.getUTCDate(), date.getUTCHours(), date.getUTCMinutes(), date.getUTCSeconds()];
  const three = [...u(9, 3), 0, ...u(1, 2), 128, 0xC9, 57], four = [...u(4 + b.bytes.length, 3), 0];
  const size = 8 + one.length + three.length + four.length + b.bytes.length + 4, out = new Uint8Array(size);
  out.set([0x42, 0x55, 0x46, 0x52, ...u(size, 3), 4, ...one, ...three, ...four]);
  out.set(b.bytes, size - 4 - b.bytes.length);
  out.set([0x37, 0x37, 0x37, 0x37], size - 4);
  return out;
}
const MASTER = 31;                                          // version of the tables: the oldest one with this template
