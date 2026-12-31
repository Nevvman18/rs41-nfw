// The calibration memory of an RS41, 816 bytes, which the sonde sends in pieces: from bytes to the settings of the
// firmware. The same as rs41_subframe.py does on the server with the data of SondeHub, but in the browser, so nothing
// has to be uploaded. The server gets only the numbers, with the other settings, and checks them again.

import { crc16 } from './sounding/frame.js';

const CHECKED = 800;                                         // bytes under the checksum. The other 16 change all the time
export const genuine = b => (b.length === 816 || b.length === CHECKED) && crc16(b.subarray(2, CHECKED)) === (b[0] | b[1] << 8);

// A saved file, or text that somebody has copied: hexadecimal or Base64. Returns the bytes, throws with a text for the user
export function bytesOf(content) {
  const bytes = new Uint8Array(content), fits = b => b.length === 816 || b.length === CHECKED;
  if (fits(bytes)) return bytes;
  const wrong = new Error(`This is not the calibration memory of an RS41. The file has 816 or 800 bytes, or the same as hexadecimal or Base64 text.`);
  if (bytes.length > 20000 || bytes.some(b => b > 126)) throw wrong;
  const text = String.fromCharCode(...bytes).replace(/[\s,;:]/g, ''), hex = text.replace(/0x/gi, '');
  if (/^([0-9a-f]{2})+$/i.test(hex) && (hex.length === 1632 || hex.length === 1600)) return Uint8Array.from(hex.match(/../g), x => parseInt(x, 16));
  if (/^[A-Za-z0-9+/]+={0,2}$/.test(text) && text.length % 4 === 0) { const b = Uint8Array.from(atob(text), c => c.charCodeAt(0)); if (fits(b)) return b; }
  throw wrong;
}

// { serial, cal, rpm411, mainboard, variant, telemetry } like the answer of the server. Throws with a text for the user
export function calibrationOf(bytes) {
  if (!genuine(bytes)) throw new Error('The checksum of the calibration is wrong, the data are damaged.');
  const view = new DataView(bytes.buffer, bytes.byteOffset, bytes.length), float = at => view.getFloat32(at, true), floats = (at, n) => Array.from({ length: n }, (_, i) => float(at + 4 * i));
  const text = (at, n) => { const s = String.fromCharCode(...bytes.subarray(at, at + n)).replace(/\0+$/, '').trim(); return /^[A-Za-z0-9][A-Za-z0-9 ._+/-]{0,23}$/.test(s) ? s : null; };
  const serial = text(0x0D, 8), t = floats(0x4D, 3), pT = floats(0x5D, 2), tu = floats(0x125, 3), pU = floats(0x135, 2), u = floats(0x75, 2), matrix = floats(0x7D, 42), hp = floats(0x2A6, 3), ht = floats(0x2BA, 12), processor = float(0x255);
  const cal = {
    factoryRefResistorLow: float(0x3D), factoryRefResistorHigh: float(0x41), factoryRefCapLow: float(0x45), factoryRefCapHigh: float(0x49),
    factoryTaylorT0: t[0], factoryTaylorT1: t[1], factoryTaylorT2: t[2], factoryCalT: float(0x59), factoryPolyT0: pT[0], factoryPolyT1: pT[1],
    factoryTaylorTU0: tu[0], factoryTaylorTU1: tu[1], factoryTaylorTU2: tu[2], factoryCalTU: float(0x131), factoryPolyTrh0: pU[0], factoryPolyTrh1: pU[1],
    factoryCalibU0: u[0], factoryCalibU1: u[1], factoryMatrixU: matrix,
    cpuTempSensorVoltageAt25degC: processor >= .8 && processor <= 2.2 ? processor : 1.424,
  };
  const between = (x, low, high) => x >= low && x <= high;
  if (!/^[A-Z]\d{7}$/.test(serial ?? '') || !Object.values(cal).flat().every(x => Number.isFinite(x) && Math.abs(x) < 1e38) || !between(cal.factoryRefResistorLow, 600, 900) || !between(cal.factoryRefResistorHigh, 1000, 1300)
    || !between(cal.factoryRefCapLow, -5, 5) || !between(cal.factoryRefCapHigh, 40, 55) || !between(cal.factoryCalT, .5, 2) || !between(cal.factoryCalibU0, 30, 60)) throw new Error('These are not the calibration values of an RS41.');
  // The same in every RS41 so far, and in the firmware already: taken over only when they are complete
  if ([...hp, ...ht].every(Number.isFinite) && hp.some(x => x) && Math.max(...hp.map(Math.abs)) < 1 && Math.max(...ht.map(Math.abs)) < 1000) Object.assign(cal, { factoryCorHp: hp, factoryCorHt: ht });
  // The pressure module of an RS41-SGP: the barometer of the station over its reading, before the first launch
  const module = text(0x243, 8), reading = float(0x210), station = float(0x214), factor = Math.round(station / reading * 1e5) / 1e5;
  const rpm411 = /^[A-Z]\d{7}$/.test(module ?? '') && between(reading, 300.001, 1099.999) && between(station, 300.001, 1099.999) && between(factor, .99, 1.01) ? { module, factor } : null;
  return { serial, cal, rpm411, mainboard: text(0x222, 10), variant: text(0x218, 10), telemetry: {} };
}
