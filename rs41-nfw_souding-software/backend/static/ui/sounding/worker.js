// The receiver runs here, apart from the page: drawing a chart must not cost a frame.
import { Demodulator } from './demod.js';

let demodulator = null;
const tell = (what, details) => postMessage({ what, ...details });
onmessage = ({ data }) => {
  if (data.frequency) demodulator = new Demodulator(tell, data.frequency);      // and again when the stick was tuned
  else if (data.samples) demodulator?.push(new Uint8Array(data.samples));
};
