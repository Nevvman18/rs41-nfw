// The picture at the top of Ground Control: the sonde on the cable, in the sky it is really in. Its lamp
// shines like the one of the sonde, the humidity sensor glows when it is hot, and the readings stand
// next to the sensors they come from. While nothing changes nothing is drawn.

import { shine, Sky } from './sky.js';
import { calm, Stage } from './stage.js';
import { createParachute, createSonde, FLIGHT_BEND, ledDot, LOOSE_BEND, STICK_END } from './models.js';
import { Color, CylinderGeometry, Group, Mesh, MeshBasicMaterial, Vector3 } from '../vendor/three/three.js';

const clamp = (x, a = 0, b = 1) => Math.min(b, Math.max(a, x)), mix = (a, b, k) => a + (b - a) * k;
const smooth = (a, b, x) => { const t = clamp((x - a) / (b - a)); return t * t * (3 - 2 * t); };
const VIEWS = {
  sonde: { eye: [23, 6.6, 65], look: [0, 4.3, 0] },
  boom: { eye: [3.4, 16.4, 25], look: [-.4, 14.4, 6] },
  air: { eye: [26, -5, 74], look: [0, 5, 0] },
};

export class SondeView {
  // host: the element for the model, canvas: the one for the sky behind it. Throws without WebGL.
  constructor(host, canvas) {
    this.host = host; this.canvas = canvas;
    this.state = { lamp: 'off', heat: 0, altitude: 150, view: 'sonde', flying: false, falling: false, labels: {} };
    this.night = this.dark(); this.altitude = 150; this.high = 0;
    const stage = this.stage = new Stage(host, { fov: 30 }), rig = this.rig = new Group();
    stage.lazy = true;
    const sonde = this.sonde = Stage.solid(createSonde());
    rig.add(sonde); stage.scene.add(rig);
    this.chip = sonde.getObjectByName('chip');
    this.chip.material.emissive = new Color(0xff5a1c);

    // the lamp of the board, and its light in the opening of the label
    const { board } = sonde.userData.parts, { red, green } = board.userData.leds;
    this.lamps = [red, green].map((led, i) => {
      const glow = ledDot(i ? 0x35ff70 : 0xff3a22, led.position.x, led.position.y, led.position.z + 1.05);
      glow.scale.setScalar(1.7);
      board.add(glow);
      return [led, glow];
    });

    const string = this.string = new Mesh(new CylinderGeometry(.045, .045, 60, 6), new MeshBasicMaterial({ color: 0xe9e6db }));
    string.position.copy(STICK_END).y += 30.5;
    this.chute = createParachute(11, .8);
    this.chute.position.copy(STICK_END).y += 17.8;
    rig.add(string, this.chute);

    this.pins = {};
    stage.view(VIEWS.sonde.eye, VIEWS.sonde.look, 0);
    stage.onFrame = (dt, time) => this.move(dt, time);
    try { this.sky = new Sky(canvas); } catch { /* the painted background of the page stays */ }
    new MutationObserver(() => stage._wake()).observe(document.documentElement, { attributeFilter: ['data-theme'] });
    sonde.userData.ready.then(() => stage._wake(), e => console.warn(e.message));
  }

  dark() { return document.documentElement.dataset.theme === 'dark' ? 1 : 0; }

  // Any part of the state. labels: { air, humidity, position, pressure }, a text or nothing
  set(values) {
    const was = this.state;
    this.state = { ...was, ...values };
    if (JSON.stringify(was) === JSON.stringify(this.state)) return;
    if (this.state.view !== was.view) { const v = VIEWS[this.state.view]; this.stage.view(v.eye, v.look, 2); }
    this.write();
    this.stage._wake();
  }

  // The words stay left, or on a narrow screen below
  write() {
    const { labels } = this.state, narrow = this.host.clientWidth < 720, parts = this.sonde.userData.parts, k = narrow ? .6 : 1;
    const places = {
      air: [this.sonde.getObjectByName('temperature'), 84, -26],
      humidity: [this.sonde.getObjectByName('humidity'), -64, this.state.view === 'boom' ? 60 : 34],
      position: [() => this.rig.localToWorld(new Vector3(1.4, 6.6, 0)), 96, 10],
      pressure: [parts.rpm411.userData.module, 104, 44],
    };
    for (const name in places) {
      const text = labels[name], [at, dx, dy] = places[name];
      let pin = this.pins[name];
      if (pin && !text) { pin.el.remove(); this.stage.pins.splice(this.stage.pins.indexOf(pin), 1); delete this.pins[name]; continue; }
      if (!text) continue;
      pin ??= this.pins[name] = this.stage.label(at, text, { dx, dy });
      pin.dx = dx * k; pin.dy = dy * k;
      if (pin.text.textContent !== text) pin.text.textContent = text;
      pin.el.classList.toggle('hot', name === 'humidity' && this.state.heat > 60);
    }
  }

  // Returns false when the picture will not change on its own
  move(dt, time) {
    const { state: s, stage } = this, still = calm.matches, w = this.canvas.clientWidth, h = this.canvas.clientHeight, narrow = w < 720;      // on a phone the model stands above the words
    const dark = this.dark(), step = still ? 1 : dt / 1.2;
    this.night = clamp(this.night + Math.sign(dark - this.night) * step, Math.min(dark, this.night), Math.max(dark, this.night));
    const d = s.altitude - this.altitude, near = Math.abs(d) < 3;
    this.altitude = near || still ? s.altitude : this.altitude + d * (1 - Math.exp(-dt * 3));
    const up = s.flying ? 1 : 0;
    this.high = still ? up : clamp(this.high + Math.sign(up - this.high) * dt / 1.6, Math.min(up, this.high), Math.max(up, this.high));

    const air = smooth(0, 1, this.high);
    stage.shift = narrow ? 0 : .4; stage.lift = narrow ? .02 : 0; stage.zoomOut = narrow ? .98 : 1;
    this.string.visible = this.sonde.userData.parts.stick.visible = s.view !== 'boom';
    this.chute.visible = s.falling;
    if (s.falling) this.string.visible = false;
    this.sonde.userData.bend(...FLIGHT_BEND.map((x, n) => mix(LOOSE_BEND[n], x, s.view === 'boom' ? .35 : 1)));
    if (!still) this.rig.rotation.set(Math.sin(time * .83) * .03 * air, Math.sin(time * .21) * .35 * air, Math.sin(time * .67) * .045 * air);

    const on = { red: 'r', orange: 'rg', green: 'g', blinking: still || time % .55 < .3 ? 'rg' : '' }[s.lamp] ?? '';
    this.lamps[0].forEach(o => { o.visible = on.includes('r'); });
    this.lamps[1].forEach(o => { o.visible = on.includes('g'); });
    this.chip.material.emissiveIntensity = 2.1 * smooth(45, 135, s.heat);
    shine(stage, smooth(0, 1, this.night), this.altitude / 1000);

    // white words on a dark sky, dark ones on a pale sky
    this.canvas.parentElement.classList.toggle('pale', this.night < .5 && this.altitude < 8000);

    const key = [w, h, this.night.toFixed(2), this.altitude.toFixed(0), up && Math.floor(time * 8)].join();
    if (this.sky && key !== this.key && w && h) {
      this.key = key;
      const scale = Math.min(1.25, devicePixelRatio || 1), c = this.canvas, W = Math.round(w * scale), H = Math.round(h * scale);
      if (c.width !== W || c.height !== H) { c.width = W; c.height = H; }
      this.sky.look({ altitude: this.altitude, night: smooth(0, 1, this.night), horizon: mix(.74, .84, smooth(0, 9000, this.altitude)), fov: (narrow ? 62 : 38) * Math.PI / 180, time });
    }
    return up > 0 || this.high > 0 || this.night !== dark || !near || s.lamp === 'blinking' && !still;
  }
}
