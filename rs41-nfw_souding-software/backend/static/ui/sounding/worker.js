// The receiver runs here, apart from the page: drawing a chart must not cost a frame.
import { Demodulator } from './demod.js';
import { FactoryDemodulator, Look } from './factory.js';

let demodulator = null;
const tell = (what, details) => postMessage({ what, ...details });
onmessage = ({ data }) => {
  if (data.frequency) demodulator = new (data.factory ? FactoryDemodulator : Demodulator)(tell, data.frequency);      // and again when the stick was tuned
  else if (data.look) demodulator = new Look(tell, data.look, data.pieces);        // what is there around this frequency?
  else if (data.samples && demodulator) {
    demodulator.behind = Math.max(0, Date.now() - data.at) / 1000;               // the pieces wait here when the computer is busy
    demodulator.push(new Uint8Array(data.samples));
  }
};
