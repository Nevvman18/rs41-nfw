// Sends the received positions to SondeHub Amateur, so that the sonde is on the public map. It is off until the user
// switches it on, and the browser sends directly to SondeHub. The fields follow the draft "Amateur Balloon Telemetry
// Format" in the wiki of projecthorus/sondehub-infra.
const ADDRESS = 'https://api.v2.sondehub.org/amateur/telemetry', EVERY = 10000, MOST = 360, KEPT = 'nfwSondehub';      // ms between two positions of a sonde, positions that wait for a connection
const NOBODY = /^(N0CALL|NOCALL|MYCALL)/i;                   // the names in unchanged settings, SondeHub hides them

export const station = text => text.trim().toUpperCase();
export const allowed = call => /^(?=.*\d)[A-Z0-9][A-Z0-9/_-]{2,19}$/.test(call) && !NOBODY.test(call);
// Why a frame is not sent, or ''
export function refused(d) {
  if (!d.call || NOBODY.test(d.call)) return 'The radiosonde transmits without a callsign, so nothing is uploaded.';
  if (d.state.fox || d.state.station) return 'Only flights are uploaded, not a fox hunt transmitter or a weather station.';
  if (d.state.private) return 'Private landing is active, so nothing is uploaded.';
  if (d.lat === null || d.time === null || !d.usable || d.deceived || !d.satellites) return 'Waiting for a reliable GNSS position.';
  return '';
}

const round = (x, digits) => +x.toFixed(digits), utc = ms => new Date(ms).toISOString();
// frequency: MHz the receiver is set to, planned: MHz in the settings of the sonde
export function telemetry({ at, d, snr, offset }, uploader, frequency = null, planned = null) {
  const all = {
    software_name: 'RS41-NFW Sounding', software_version: '1.0', uploader_callsign: uploader, time_received: utc(at),
    payload_callsign: d.call, datetime: utc(d.time), frame: d.number, lat: d.lat, lon: d.lon, alt: d.altitude,
    vel_h: d.speed, vel_v: d.climb, heading: d.heading, sats: d.satellites, batt: d.battery > .5 ? d.battery : null,
    temp: d.inside, ext_temperature: d.air, ext_humidity: d.humidity, ext_pressure: d.pressure === null ? null : round(d.pressure, 2),
    modulation: 'NFW Sounding', baud_rate: 4800, snr: snr === null ? null : round(snr, 1),            // in the bandwidth of the bit rate, 4.8 kHz
    frequency: frequency === null ? null : round(frequency + (offset ?? 0) / 1e6, 4), tx_frequency: planned,
  };
  return Object.fromEntries(Object.entries(all).filter(([, v]) => v !== null && v !== undefined && !Number.isNaN(v)));
}

export class Upload {
  constructor(changed) {
    Object.assign(this, { changed, on: false, call: '', sent: 0, problem: '', waits: '', queue: [], last: new Map(), busy: false, next: 0, failed: 0 });
    try { const k = JSON.parse(localStorage.getItem(KEPT)); if (k) { this.on = k.on === true; this.call = station(String(k.call ?? '')); } } catch { /* nothing was kept */ }
  }
  get ready() { return this.on && allowed(this.call); }
  set(changes) {
    Object.assign(this, changes, { problem: '', failed: 0, next: 0 });
    if (!this.ready) this.queue = [];
    try { localStorage.setItem(KEPT, JSON.stringify({ on: this.on, call: this.call })); } catch { /* not allowed to */ }
    this.changed();
  }
  // Every frame that the receiver of this browser decodes comes here. There is no timer, because a browser slows them down in the background
  add(point, frequency, planned) {
    if (!this.ready) return;
    const { d, at } = point, before = this.last.get(d.id);
    this.waits = refused(d);
    if (!this.waits && !(before && (at - before.at < EVERY - 300 && at >= before.at || d.time === before.time))) {
      this.last.set(d.id, { at, time: d.time });
      this.queue.push(telemetry(point, this.call, frequency, planned));
      this.queue = this.queue.slice(-MOST);
    }
    if (this.queue.length && !this.busy && Date.now() >= this.next) this._send();
  }
  async _send() {
    const part = this.queue;
    this.busy = true; this.queue = [];
    let again = false;
    try {
      const r = await fetch(ADDRESS, { method: 'PUT', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(part), credentials: 'omit', referrerPolicy: 'no-referrer', signal: AbortSignal.timeout(15000) });
      if (r.ok) {                                            // 202: some were refused, or accepted with a remark
        const { errors = [], warnings = [] } = r.status === 200 ? {} : await r.json().catch(() => ({})), remark = errors[0]?.error_message ?? warnings[0]?.warning_message;
        this.sent += part.length - errors.length; this.failed = 0;
        this.problem = remark ? `SondeHub answered: ${String(remark).slice(0, 200)}` : '';
      } else if (r.status >= 500 || r.status === 429) again = true;
      else this.problem = `SondeHub refused the data (error ${r.status}).`;
    } catch { again = true; }
    if (again) {
      this.failed++;
      this.next = Date.now() + EVERY * Math.min(6, this.failed);
      if (this.ready) this.queue = [...part, ...this.queue].slice(-MOST);
      this.problem = 'SondeHub cannot be reached. The upload resumes automatically.';
    }
    this.busy = false;
    this.changed();
  }
}
