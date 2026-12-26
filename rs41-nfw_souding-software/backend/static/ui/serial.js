// Serial connection to the sonde (Web Serial). It outlives what happens on a real bench: the
// noise when the sonde is switched on with the cable attached, a restart of the sonde and an
// unplugged adapter. It also finds the speed of the port by itself.

const SPEEDS = [115200, 9600];     // cable modes 1 and 4, then mode 3
const BUFFER_SIZE = 16384;         // the browser's default of 255 bytes is less than half a $NFW line
const MAX_LINE = 4096;             // longer than any line of the firmware: this is noise
const SONDE_LINE = /^(\$(NFW|STG|CFG)\||\[\w+\]:|\w+=.*; state=)/;

export class SerialLink {
  // onLine(text), onState('open' | 'live' | 'lost' | 'closed', { speed, error })
  constructor(onLine, onState) {
    this.onLine = onLine;
    this.onState = onState;
  }

  // Call it from a click. Throws when the user picks no port or the port is taken.
  async open(speed = 'auto') {
    this.port = await navigator.serial.requestPort();
    this.speeds = speed === 'auto' ? SPEEDS.slice() : [Number(speed)];
    this.wanted = true;
    await this._openPort();
    this._running = this._run();
  }

  async write(text) {
    const writer = this.port.writable.getWriter();
    try { await writer.write(new TextEncoder().encode(text)); } finally { writer.releaseLock(); }
  }

  // The sonde restarts and goes on at another speed. null: not known, find it
  async reopen(speed) {
    this.speeds = speed ? [speed, ...SPEEDS.filter(s => s !== speed)] : SPEEDS.slice();
    this.again = true;
    await this._reader?.cancel().catch(() => {});
  }

  async close() {
    this.wanted = false;
    this._wake?.();
    await this._reader?.cancel().catch(() => {});
    await this._running;
  }

  async _openPort() {
    await this.port.open({ baudRate: this.speeds[0], bufferSize: BUFFER_SIZE });
    this.onState('open', { speed: this.speeds[0] });
  }

  async _run() {
    let error;
    while (this.wanted) {
      const why = await this._read();
      await this.port.close().catch(() => {});
      if (why === 'speed') this.speeds.push(this.speeds.shift());
      if (why === 'lost') {
        this.onState('lost', {});
        await this._pluggedIn();
      }
      for (let tries = 20; this.wanted; tries--) {
        try { await this._openPort(); break; } catch (e) {
          if (!tries) { this.wanted = false; error = e; }
          await new Promise(r => setTimeout(r, 500));     // a port that has just appeared may be busy
        }
      }
    }
    this.onState('closed', { error });
  }

  // Reads until the port is closed ('closed'), disappears ('lost'), runs at another speed ('speed') or is to be opened again ('again').
  async _read() {
    const decoder = new TextDecoder();
    let line = '', text = 0, noise = 0, live = false;
    const wrongSpeed = () => !live && this.speeds.length > 1 && noise >= 64 && noise > text * 0.3;

    // Noise on the line ends the stream with an error, and the port offers a new one. There is
    // no new one when the adapter is gone.
    while (this.wanted && !this.again && this.port.readable) {
      const reader = this._reader = this.port.readable.getReader();
      try {
        for (;;) {
          const { value, done } = await reader.read();
          if (done) break;
          for (const b of value) (b >= 32 && b < 127) || (b >= 9 && b <= 13) ? text++ : noise++;
          const lines = (line + decoder.decode(value, { stream: true })).split('\n');
          line = lines.pop();
          if (line.length > MAX_LINE) line = '';
          for (const l of lines.map(s => s.trim()).filter(Boolean)) {
            if (!live && SONDE_LINE.test(l)) {
              live = true;
              this.onState('live', { speed: this.speeds[0] });
            }
            this.onLine(l);
          }
          if (wrongSpeed()) return 'speed';
        }
      } catch {
        noise += 8;      // a broken character, which is what the wrong speed looks like
        line = '';
        if (wrongSpeed()) return 'speed';
      } finally {
        reader.releaseLock();
        this._reader = null;
      }
    }
    if (this.again) { this.again = false; return 'again'; }
    return this.wanted ? 'lost' : 'closed';
  }

  // Resolves when the same kind of adapter is plugged in, or on close().
  _pluggedIn() {
    const model = p => { const i = p.getInfo(); return `${i.usbVendorId}:${i.usbProductId}`; };
    return new Promise(resolve => {
      const stop = () => {
        navigator.serial.removeEventListener('connect', plugged);
        this._wake = null;
        resolve();
      };
      const plugged = e => {
        if (model(e.target) !== model(this.port)) return;
        this.port = e.target;
        stop();
      };
      this._wake = stop;
      navigator.serial.addEventListener('connect', plugged);
    });
  }
}
