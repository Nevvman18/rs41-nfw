// Two tuners of older RTL-SDR sticks for the driver in vendor/rtlsdr, which itself knows the R820T and R828D: Fitipower FC0013
// and Elonics E4000. Both deliver the signal without an intermediate frequency.
//
// Ported from librtlsdr (osmocom.org), GPL-2.0-or-later:
//   tuner_fc0013.c  Copyright (C) 2012 Hans-Frieder Vogt, partially based on driver code (C) 2010 Fitipower Integrated
//                   Technology Inc, modified for librtlsdr (C) 2012 Steve Markgraf
//   tuner_e4k.c     Copyright (C) 2011-2012 Harald Welte, (C) 2012 Sylvain Munaut, (C) 2012 Hoernchen
import { R820T } from '../../vendor/rtlsdr/rtlsdr/r820t.js';
import { R828D } from '../../vendor/rtlsdr/rtlsdr/r828d.js';
import { RTL2832U } from '../../vendor/rtlsdr/rtlsdr/rtl2832u.js';

const nearest = (list, value) => list.reduce((best, x, i) => Math.abs(x - value) < Math.abs(list[best] - value) ? i : best, 0);

class Tuner {
  xtal = RTL2832U.XTAL_FREQ;
  constructor(com) { this.com = com; }
  read(reg) { return this.com.getI2CReg(this.constructor.ADDRESS, reg); }
  write(reg, value) { return this.com.setI2CReg(this.constructor.ADDRESS, reg, value); }
  async change(reg, mask, value) {
    const now = await this.read(reg);
    if ((now & mask) !== value) await this.write(reg, now & ~mask | value);
  }
  // The driver opens the way to the tuner by itself for the gain and the frequency, but not here
  async reached(what) {
    await this.com.openI2C();
    try { await what(); } finally { await this.com.closeI2C(); }
  }
  open() { return this.reached(() => this.init()); }
  async close() {}
  setXtalFrequency(xtal) { this.xtal = xtal; }
  getIntermediateFrequency() { return 0; }
  getMinimumFrequency() { return 0; }
}

/* ── Fitipower FC0013 ───────────────────────────────────────────────────────────────────────── */
export class FC0013 extends Tuner {
  static ADDRESS = 0xc6;
  static CHECK = [0x00, 0xa3];         // register, value
  static START = [0x09, 0x16, 0x00, 0x00, 0x17, 0x02, 0x2a, 0xff, 0x6e, 0xb8, 0x82, 0xfe, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x50, 0x01];       // from register 1 on
  // Below this frequency in Hz: divider of the oscillator, registers 5 and 6
  static DIVIDERS = [
    [37084000, 96, 0x82, 0x00], [55625000, 64, 0x02, 0x02], [74167000, 48, 0x42, 0x00], [111250000, 32, 0x82, 0x02], [148334000, 24, 0x22, 0x00], [222500000, 16, 0x42, 0x02],
    [296667000, 12, 0x12, 0x00], [445000000, 8, 0x22, 0x02], [593334000, 6, 0x0a, 0x00], [950000000, 4, 0x12, 0x02], [Infinity, 2, 0x0a, 0x02],
  ];
  static TRACKS = [[177500000, 0x1c], [184500000, 0x18], [191500000, 0x14], [198500000, 0x10], [205500000, 0x0c], [219500000, 0x08], [299999999, 0x04], [Infinity, 0x1c]];     // up to this frequency
  static GAINS = [-9.9, -7.3, -6.5, -6.3, -6, -5.8, -5.4, 5.8, 6.1, 6.3, 6.5, 6.7, 6.8, 7, 7.1, 17.9, 18.1, 18.2, 18.4, 18.6, 18.8, 19.1, 19.7];      // dB
  static GAIN_CODES = [0x02, 0x03, 0x05, 0x04, 0x07, 0x01, 0x06, 0x0f, 0x0e, 0x0d, 0x0c, 0x0b, 0x0a, 0x09, 0x08, 0x17, 0x16, 0x15, 0x14, 0x13, 0x12, 0x11, 0x10];

  async init() { for (const [i, value] of FC0013.START.entries()) await this.write(i + 1, value); }

  async setFrequency(freq) {
    const half = Math.floor(this.xtal / 2), uhf = freq >= 300000000;
    await this.write(0x1d, await this.read(0x1d) & 0xe3 | FC0013.TRACKS.find(([to]) => freq <= to)[1]);
    await this.write(0x07, await this.read(0x07) & 0xef | (uhf ? 0 : 0x10));                   // filter for VHF
    await this.write(0x14, await this.read(0x14) & 0x1f | (uhf ? 0x40 : 0));

    const [, divider, r5, r6] = FC0013.DIVIDERS.find(([below]) => freq < below), vco = freq * divider;
    const whole = Math.floor(vco / half), rest = vco - whole * half, steps = whole + (rest >= half / 2 ? 1 : 0);
    let pm = steps >> 3, am = steps & 7;
    if (am < 2) { am += 8; pm--; }
    if (pm > 31) { am += 8 * (pm - 31); pm = 31; }
    if (am > 15 || pm < 0x0b) throw new Error(`The FC0013 cannot be tuned to ${freq / 1e6} MHz`);
    let part = Math.floor(Math.floor(rest / 1000) * 32768 / Math.floor(half / 1000));
    if (part >= 16384) part = part + 32768 & 0xffff;                                           // negative, as steps was rounded up
    const fast = vco >= 3060000000;
    let band = r6 | 0x20 | 0x80 | (fast ? 0x08 : 0);                                           // clock output, bandwidth 6 MHz: the least there is
    for (const [i, value] of [am, pm, part >> 8, part & 0xff, r5 | 0x07, band].entries()) await this.write(i + 1, value);
    await this.write(0x11, await this.read(0x11) & 0xfb | (divider === 64 ? 0x04 : 0));

    await this._calibrate();
    await this.write(0x0e, 0x00);
    const reached = await this.read(0x0e) & 0x3f;
    if (fast ? reached > 0x3c : reached < 0x02) {                                              // at the end of its range: the other oscillator
      await this.write(0x06, band ^= 0x08);
      await this._calibrate();
    }
    return freq;
  }
  async _calibrate() { await this.write(0x0e, 0x80); await this.write(0x0e, 0x00); }

  async setAutoGain() {
    await this._manual(false);
    await this.change(0x14, 0x1f, 0x10);                       // the automatic does not touch the first stage. As after the start
  }
  async setManualGain(gain) {
    await this._manual(true);
    await this.change(0x14, 0x1f, FC0013.GAIN_CODES[nearest(FC0013.GAINS, gain)]);
  }
  async _manual(on) {
    await this.change(0x0d, 0x08, on ? 0x08 : 0);
    await this.write(0x13, 0x0a);
  }
}

/* ── Elonics E4000 ──────────────────────────────────────────────────────────────────────────── */
export class E4000 extends Tuner {
  static ADDRESS = 0xc8;
  static CHECK = [0x02, 0x40];
  static START = [
    [0x00, 0x07],                                              // reset, on
    [0x05, 0x00], [0x06, 0x00], [0x7a, 0x96],                  // clock input, no clock output
    [0x7e, 0x01], [0x7f, 0xfe], [0x82, 0x00], [0x86, 0x50], [0x87, 0x20], [0x88, 0x01], [0x9f, 0x7f], [0xa0, 0x07],
    [0x1d, 0x10], [0x1e, 0x04], [0x1f, 0x1a],                  // thresholds and speed of the automatic gain
  ];
  // Register, mask, value
  static SETUP = [
    [0x16, 0x7f, 0x01], [0x17, 0x3f, 0x12],                    // gain of the six stages after the mixer: 6, 0, 0, 0, 9 and 9 dB
    [0x11, 0xff, 0xff], [0x12, 0x3f, 0x1f],                    // the narrowest filters: 1.9, 1.0 and 2.15 MHz
    [0x2d, 0x03, 0], [0x70, 0x03, 0], [0x71, 0x03, 0],         // no correction of the offset that varies with time
  ];
  // Below this frequency in Hz: divider of the oscillator, register 0x0d
  static DIVIDERS = [
    [72400000, 48, 0x0f], [81200000, 40, 0x0e], [108300000, 32, 0x0d], [162500000, 24, 0x0c], [216600000, 16, 0x0b], [325000000, 12, 0x0a], [350000000, 8, 0x09],
    [432000000, 8, 0x03], [667000000, 6, 0x02], [1200000000, 4, 0x01], [Infinity, 2, 0x00],
  ];
  static UHF = [360, 380, 405, 425, 450, 475, 505, 540, 575, 615, 670, 720, 760, 840, 890, 970];                       // MHz, centres of the input filters
  static L = [1300, 1320, 1360, 1410, 1445, 1460, 1490, 1530, 1560, 1590, 1640, 1660, 1680, 1700, 1720, 1750];
  static LNA = [-5, -2.5, 0, 2.5, 5, 7.5, 10, 12.5, 15, 17.5, 20, 25, 30];                                             // dB
  static LNA_CODES = [0, 1, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14];

  async init() {
    await this.read(0x00).catch(() => {});                     // the first access after switching on is not answered
    for (const [reg, value] of E4000.START) await this.write(reg, value);
    await this.setAutoGain();
    for (const change of E4000.SETUP) await this.change(...change);
  }
  close() { return this.reached(() => this.change(0x00, 0x02, 0)); }                           // standby

  async setFrequency(freq) {
    const [, divider, code] = E4000.DIVIDERS.find(([below]) => freq < below), vco = freq * divider;
    const whole = Math.floor(vco / this.xtal), part = Math.floor((vco - whole * this.xtal) * 65536 / this.xtal);
    const got = Math.floor(Math.floor(this.xtal * (whole + part / 65536)) / divider);
    await this.write(0x0d, code);
    await this.write(0x09, whole);
    await this.write(0x0a, part & 0xff);
    await this.write(0x0b, part >> 8);
    const band = got < 140000000 ? 0 : got < 350000000 ? 1 : got < 1135000000 ? 2 : 3;
    await this.write(0x78, band === 3 ? 0 : 3);
    await this.change(0x07, 0x06, 0);                          // without this step there is a gap from 325 to 350 MHz
    await this.change(0x07, 0x06, band << 1);
    await this.change(0x10, 0x0f, band < 2 ? 0 : nearest(band === 2 ? E4000.UHF : E4000.L, got / 1e6));
    return got;
  }

  async setAutoGain() {
    await this.change(0x1a, 0x0f, 0x09);
    await this.change(0x20, 0x01, 0x01);
    await this.change(0x24, 0x07, 0);
  }
  async setManualGain(gain) {
    const mixer = gain > 34 ? 12 : 4;                          // dB
    await this.change(0x1a, 0x0f, 0);
    await this.change(0x20, 0x01, 0);
    await this.change(0x14, 0x0f, E4000.LNA_CODES[nearest(E4000.LNA, gain - mixer)]);
    await this.change(0x15, 0x01, mixer === 12 ? 1 : 0);
  }
}

/* ── Which one is it ────────────────────────────────────────────────────────────────────────── */
export class UnknownTuner extends Error {
  constructor(name) { super('Unsupported tuner'); this.tuner = name; }
}
const answer = (com, address, reg) => com.getI2CReg(address, reg).catch(() => null);           // nobody at this address

RTL2832U._findTuner = async com => {
  for (const type of [R820T, R828D]) { const tuner = await type.maybeInit(com); if (tuner) return tuner; }
  let other = '';
  await com.openI2C();
  try {
    for (const type of [E4000, FC0013]) {
      if (await answer(com, type.ADDRESS, type.CHECK[0]) !== type.CHECK[1]) continue;
      const tuner = new type(com);
      await tuner.init();
      return tuner;
    }
    // These two only get their name. They answer after a reset
    await com.setGpioOutput(4); await com.setGpioBit(4, 1); await com.setGpioBit(4, 0);
    if ((await answer(com, 0xac, 0x01) & 0x7f) === 0x56) other = 'FC2580';
    else if (await answer(com, 0xc6, 0x00) === 0xa1) other = 'FC0012';
  } finally { await com.closeI2C(); }
  await com.releaseInterface();
  throw new UnknownTuner(other);
};

// Vendor and product of the sticks that librtlsdr knows
export const STICKS = Object.entries({
  0x0bda: [0x2832, 0x2838], 0x0413: [0x6680, 0x6f0f], 0x0458: [0x707f],
  0x0ccd: [0x00a9, 0x00b3, 0x00b4, 0x00b5, 0x00b7, 0x00b8, 0x00b9, 0x00c0, 0x00c6, 0x00d3, 0x00d7, 0x00e0],
  0x1554: [0x5020], 0x15f4: [0x0131, 0x0133], 0x185b: [0x0620, 0x0650, 0x0680],
  0x1b80: [0xd393, 0xd394, 0xd395, 0xd397, 0xd398, 0xd39d, 0xd3a4, 0xd3a8, 0xd3af, 0xd3b0],
  0x1d19: [0x1101, 0x1102, 0x1103, 0x1104], 0x1f4d: [0xa803, 0xb803, 0xc803, 0xd286, 0xd803],
}).flatMap(([vendor, products]) => products.map(productId => ({ vendorId: +vendor, productId })));
