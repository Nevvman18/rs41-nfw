// The RTL-SDR stick on the USB port. It goes on by itself after it was unplugged and put back.
import { RTL2832U_Provider } from '../../vendor/rtlsdr/rtlsdr/rtl2832u.js';
import { BELOW, RATE } from './demod.js';
import { STICKS, UnknownTuner } from './tuners.js';

const SAMPLES = 16384, WAITING = 6;        // 68 ms in every piece, and six of them ordered in advance: the stick itself keeps next to nothing

// Why it does not work, in words that help
function reason(e) {
  const text = `${e?.message ?? e} ${e?.cause?.message ?? ''}`;
  if (/No device selected|NotFoundError/i.test(`${e?.name} ${text}`)) return null;                     // the window was closed
  if (/does not support the WebUSB/i.test(text)) return 'This browser cannot use USB devices. Open the page in Chrome or Edge, on a computer or an Android phone.';
  if (e instanceof UnknownTuner) return `The tuner of this stick${e.tuner ? `, ${e.tuner},` : ''} is not supported. Supported tuners: R820T, R828D, R860, FC0013 and E4000.`;
  const agent = navigator.userAgent, linux = /Linux|X11|CrOS/.test(agent) && !agent.includes('Android');
  if (/Access denied|SecurityError/i.test(`${e?.name} ${text}`)) return agent.includes('Windows')
    ? 'Windows does not allow access to the stick. It requires the WinUSB driver, see “Set up the receiver”.'
    : linux ? 'Linux does not allow access to the stick. Install the package rtl-sdr (sudo apt install rtl-sdr), then unplug the stick and plug it in again.'
    : 'Access to the stick was denied. Unplug it, plug it in again and allow the access.';
  if (/claim|Could not connect/i.test(text)) return `The stick is in use by another program. Close it and connect again.${linux ? ' If no other program is running, unload the TV driver: sudo modprobe -r dvb_usb_rtl28xxu' : agent.includes('Windows') ? ' If no other program is running, the WinUSB driver is missing, see “Set up the receiver”.' : ''}`;
  return `The stick does not respond: ${e?.message ?? e}. Unplug it, plug it in again and connect.`;
}

export class Stick {
  // onSamples(ArrayBuffer), onState('open' | 'lost' | 'closed', message)
  constructor(onSamples, onState) { this.onSamples = onSamples; this.onState = onState; this.jobs = Promise.resolve(); }

  // Call it from a click. Returns false when no stick was chosen, throws with a text for the user
  async open(settings) {
    this.settings = { ...settings };
    if (Stick.busy) throw new Error('The receiver is in use on another page of this site. Disconnect it there first.');
    Stick.busy = true;
    try {
      if (!navigator.usb) throw new Error('This browser does not support the WebUSB API');
      const provider = new RTL2832U_Provider();
      this.device = provider.device = await navigator.usb.requestDevice({ filters: STICKS });
      await this._start(provider);
    } catch (e) {
      const why = reason(e);
      await this.device?.close().catch(() => {});
      Stick.busy = false;
      if (!why) return false;
      throw new Error(why);
    }
    this.wanted = true;
    this._running = this._run();
    return true;
  }

  async _start(provider) {
    const s = this.settings;
    this.radio = await provider.get();
    await this.radio.setSampleRate(RATE);
    await this.radio.setFrequencyCorrection(s.ppm);
    await this.radio.setGain(s.gain);
    await this.radio.setCenterFrequency(s.frequency - BELOW);
    await this.radio.enableBiasTee(s.bias);
    await this.radio.resetBuffer();
  }

  get tuner() { return this.radio?.tuner.constructor.name ?? ''; }

  // One after the other: every change takes several transfers
  set(changes) {
    Object.assign(this.settings, changes);
    this.jobs = this.jobs.then(async () => {
      if (!this.radio) return;
      if ('ppm' in changes) await this.radio.setFrequencyCorrection(changes.ppm);
      if ('gain' in changes) await this.radio.setGain(changes.gain);
      if ('frequency' in changes) await this.radio.setCenterFrequency(changes.frequency - BELOW);
      if ('bias' in changes) await this.radio.enableBiasTee(changes.bias);
    }).catch(() => {});                    // unplugged meanwhile. It gets all settings when it is back
    return this.jobs;
  }

  async _run() {
    while (this.wanted) {
      this.onState('open');
      await this._read();
      if (!this.wanted) break;
      const { radio, device } = this;
      this.radio = null;
      await radio.close().catch(() => {});
      await device.close().catch(() => {});
      this.onState('lost');
      await this._pluggedIn();
    }
    await this.jobs;
    await this.radio?.enableBiasTee(false).catch(() => {});      // no voltage on the antenna socket of a stick that nobody uses
    await this.radio?.close().catch(() => {});
    this.radio = null;
    Stick.busy = false;
    this.onState('closed');
  }

  // Returns when the stick is gone, or when it is no longer wanted
  async _read() {
    const orders = [], order = () => { const p = this.radio.readSamples(SAMPLES); p.catch(() => {}); orders.push(p); };
    try {
      for (let i = 0; i < WAITING; i++) order();
      while (this.wanted) {
        const { data } = await orders.shift();
        order();
        this.onSamples(data);
      }
    } catch { /* unplugged */ }
    await Promise.allSettled(orders);
  }

  async _pluggedIn() {
    while (this.wanted) {
      await new Promise(resolve => { this._wake = resolve; setTimeout(resolve, 1500); });
      if (!this.wanted) return;
      const { vendorId, productId, serialNumber } = this.device;
      const back = (await navigator.usb.getDevices()).find(d => d.vendorId === vendorId && d.productId === productId && d.serialNumber === serialNumber);
      if (!back) continue;
      try {
        const provider = new RTL2832U_Provider();
        this.device = provider.device = back;
        await this._start(provider);
        return;
      } catch { await back.close().catch(() => {}); }
    }
  }

  async close() {
    this.wanted = false;
    this._wake?.();
    await this._running;
  }
}
