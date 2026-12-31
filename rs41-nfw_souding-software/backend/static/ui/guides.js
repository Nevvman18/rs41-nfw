// Step-by-step instructions with moving models. A guide is a list of steps; a step is a text, a place
// for the camera and the state of the scene. The state is always complete, so any step can be opened
// on its own, and the player moves from one to the next.

import { demo } from './radio.js';
import { calm, Stage } from './stage.js';
import {
  createAntenna, createBalloon, createCoax, createDriver, createJumper, createLaptop, createParachute, createPhone, createReceiver, createRing, createSonde, createStlink, createTweezers, createUart, FLIGHT_BEND, LATCHES, LOOSE_BEND, onBoard, pinPosition, PINS, STICK_END,
} from './models.js';
import { Color, CylinderGeometry, Group, Mesh, MeshBasicMaterial, MeshStandardMaterial, PlaneGeometry, SRGBColorSpace, TextureLoader, Vector3 } from '../vendor/three/three.js';

const $ = id => document.getElementById(id);
const clamp = (x, a = 0, b = 1) => Math.min(b, Math.max(a, x)), mix = (a, b, k) => a + (b - a) * k;
const smooth = (a, b, x) => { const t = clamp((x - a) / (b - a)); return t * t * (3 - 2 * t); };
const ASSETS = new URL('../', import.meta.url).href;

// A movement with several stops. keys: [[time, ...values]]; between them the values follow one smooth curve that never overshoots
// and stands still only where a value turns round, so that a tool does not stop and go.
function track(keys, t) {
  const last = keys.length - 1;
  let i = 1;
  while (i < last && keys[i][0] < t) i++;
  const a = keys[i - 1], b = keys[i], h = b[0] - a[0], u = clamp((t - a[0]) / h), u2 = u * u, u3 = u2 * u;
  const slope = (k, c) => {
    if (k < 1 || k >= last) return 0;
    const l = (keys[k][c] - keys[k - 1][c]) / (keys[k][0] - keys[k - 1][0]), r = (keys[k + 1][c] - keys[k][c]) / (keys[k + 1][0] - keys[k][0]);
    return l * r > 0 ? 2 * l * r / (l + r) : 0;
  };
  return a.slice(1).map((from, n) => { const c = n + 1; return (2 * u3 - 3 * u2 + 1) * from + (u3 - 2 * u2 + u) * h * slope(i - 1, c) + (3 * u2 - 2 * u3) * b[c] + (u3 - u2) * h * slope(i, c); });
}
// The tools of “Open the case”. driver: 0 away, 1 in the left window, 2 levered, 3 in the right one, 4 levered, 5 away; values: from the left
// window to the right one, up, out, how far the handle leans to the right, how far the left and the right side of the plate are up
const DRIVER = [[0, 0, 1.8, 9, .1, 0, 0], [.62, 0, .16, .9, -.08, 0, 0], [1, 0, 0, 0, -.12, 0, 0], [2, 0, 0, .02, .8, 1, 0], [2.3, .12, .16, 1.3, .3, 1, 0], [2.72, .88, .16, 1.3, .05, 1, 0], [3, 1, 0, 0, .12, 1, 0], [4, 1, 0, .02, -.8, 1, 1], [5, 1, 1.8, 9, -.1, 1, 1]];
// pry: the same tool at the clip of the stick. 0 away, 1 under the clip, 2 levered, 3 away; values: down, out, slope of the handle, the clip is loose
const PRY = [[0, 2.4, 8, .62, 0], [.62, .5, .5, .8, 0], [1, 0, 0, .85, 0], [2, 0, 0, .42, 1], [3, 3, 8, .5, 1]];
// tweezers: 0 away, 1 at the lower clip, 2 squeezed, 3 away; values: up, out, closed
const TWEEZERS = [[0, 1.6, 8, 0], [.6, .2, 1.1, 0], [1, 0, 0, 0], [2, 0, 0, 1], [3, 1.6, 8, 0]];

// A place on the back of the board, in pixels of its photo (see createBoard)
const behind = (px, py, z = -.2) => onBoard(69 + (px - 72) / .9978, 629 - (py - 223) / .9926, z);

// ── Scene: the sonde on the bench ──────────────────────────────────────────────────────────────
// State. 0 = in its place, 1 = taken off, 2 = out of the picture: stick, clips, front, back, cells, module. In detail: low = the lower
// clip on its way out, plate = 1: the upper plate leaves, pry, tweezers, driver: see above. lean: 0 = the strip stands as it likes, 1 = bent for the flight. tool: 0..1 the programmer or the adapter arrives, wires:
// how many are connected. pin: numbers to point at. led: what the lamp does. heat: the humidity sensor. mark: the sharper photo of the marking.
const CLOSED = { stick: 0, clips: 0, low: 0, tweezers: 0, plate: 0, driver: 0, pry: 0, front: 0, back: 0, cells: 0, module: 0, lean: 1, tool: 0, wires: 0, heat: 0, train: 0, rise: 0, mark: 0, led: 'off', pin: null };
const OPEN = { ...CLOSED, stick: 1, clips: 1, front: 2, back: 2, lean: 0 }, FREE = { ...CLOSED, stick: 1, pry: 3, lean: 0 };

const WIRE = { GND: 0x3c434d, SWCLK: 0xf0b429, SWDIO: 0x2f7fe6, '3.3V': 0xe23b2e, TX: 0xf0782d, RX: 0x35a853 };

const FOOT = new Vector3(0, 7.9, -.6);                 // where the stick turns while its clip is lifted
function bench(stage, { rpm411 = true, tool = null, wires = [], train = false, serial = 'X1234567', hands = false } = {}) {
  const sonde = Stage.solid(createSonde({ serial, rpm411, sticker: false })), parts = sonde.userData.parts, rig = new Group();
  rig.add(sonde);
  stage.scene.add(rig);
  const s = { sonde, parts, rig, defaults: CLOSED, ready: sonde.userData.ready };
  const chip = sonde.getObjectByName('chip'), { lamp } = parts.board.userData;
  chip.material.emissive = new Color(0xff5a1c);

  // the programmer or the adapter under the connector, its pins up, the label to the camera behind the sonde
  const lines = [];
  if (tool) {
    const t = s.tool = Stage.solid(tool === 'stlink' ? createStlink() : createUart());
    t.rotation.set(Math.PI / 2, 0, 0);
    const holder = new Group();
    holder.add(t); holder.rotation.y = Math.PI;
    holder.position.set(1.2, -14.6, -1.38);
    s.holder = holder;
    rig.add(holder);
    rig.updateMatrixWorld(true);
    const up = new Vector3(0, 1, 0), down = new Vector3(0, -1, 0);
    for (const [name, pin] of wires) {
      const w = createJumper(t.localToWorld(t.userData.pins[name].clone()), up, sonde.worldToLocal(parts.board.localToWorld(pinPosition(pin))), down, WIRE[name], -.2);
      rig.add(w); lines.push(w);
    }
  }
  const rings = [], tweezers = hands && Stage.solid(createTweezers()), driver = hands && Stage.solid(createDriver());
  if (hands) { rig.add(tweezers, driver); driver.rotation.order = 'YXZ'; }

  const mark = new Mesh(new PlaneGeometry(2.894, 1.785), new MeshStandardMaterial({ transparent: true, roughness: .5 }));
  mark.position.set(.0595, -3.812, -.0535); mark.rotation.y = Math.PI;
  mark.visible = false; mark.receiveShadow = true;
  parts.board.add(mark);

  if (train) {
    const line = (y0, y1) => { const m = new Mesh(new CylinderGeometry(.07, .07, y1 - y0, 6), new MeshBasicMaterial({ color: 0xf1eee4 })); m.position.set(STICK_END.x, (y0 + y1) / 2, STICK_END.z); return m; };
    s.balloon = createBalloon(34); s.balloon.position.set(STICK_END.x, 236, STICK_END.z);
    s.chute = createParachute(13, 0); s.chute.position.set(STICK_END.x, 128, STICK_END.z);
    s.train = new Group();
    s.train.add(s.balloon, s.chute, line(STICK_END.y + .4, 109), line(130, 197));
    rig.add(s.train);
  }

  s.apply = (p, time) => {
    const still = calm.matches, off = (v, a, b) => smooth(a, b, v);
    // the way out: first off the sonde, then to the side
    parts.front.position.set(-13.5 * off(p.front, .35, 1) - 34 * off(p.front, 1, 2), 0, 9 * off(p.front, 0, .6) - 7 * off(p.front, .5, 1));
    parts.back.position.set(13.5 * off(p.back, .35, 1) + 34 * off(p.back, 1, 2), 0, -9 * off(p.back, 0, .6) + 7 * off(p.back, .5, 1));
    parts.holder.position.set(8.6 * off(p.cells, .35, 1), 0, 6.5 * off(p.cells, 0, .6) - 4.5 * off(p.cells, .5, 1));
    if (parts.rpm411) parts.rpm411.position.set(-6.4 * off(p.module, .4, 1), 0, -4.6 * off(p.module, 0, .6));
    parts.front.visible = p.front < 1.99; parts.back.visible = p.back < 1.99;
    // the stick: its clip comes loose, then it slides out of the back
    const [under, away, slope, loose] = track(PRY, p.pry), tilt = .08 * Math.max(loose, smooth(0, .12, p.stick)), pull = clamp((p.stick - .06) / .94), { stick } = parts;
    stick.rotation.x = tilt; stick.position.set(0, FOOT.y - FOOT.y * Math.cos(tilt) + FOOT.z * Math.sin(tilt), FOOT.z - FOOT.z * Math.cos(tilt) - FOOT.y * Math.sin(tilt) - 22 * pull ** 1.7);
    stick.visible = p.stick < .995;
    // the lower clip leaves through the back, squeezed so that its hooks pass
    const [rise, out, closed] = track(TWEEZERS, p.tweezers), low = Math.max(p.low, p.clips), squeezed = Math.max(closed, smooth(0, .3, low)) * .1, pushed = 5.5 * smooth(0, 1, low);
    parts.lowclip.scale.x = 1 - squeezed; parts.lowclip.position.set(LATCHES.low.x * squeezed, -2.6 * smooth(.45, 1, low), -pushed);
    parts.lowclip.visible = low < .995;
    // the upper plate comes up on one side, then on the other, and off
    const [side, above, ahead, leant, first, second] = track(DRIVER, p.driver), gone = Math.max(p.plate, p.clips), left = Math.max(first, smooth(0, .3, p.clips)), right = Math.max(second, smooth(.2, .5, p.clips));
    const one = .2 * (left - right), [hinge] = LATCHES.hinge, off3 = smooth(0, 1, gone);
    parts.plate.rotation.y = one;
    parts.plate.position.set(hinge.x - hinge.x * Math.cos(one) - hinge.z * Math.sin(one), 1.5 * off3, hinge.z - hinge.z * Math.cos(one) + hinge.x * Math.sin(one) + .42 * right + 6 * off3);
    parts.plate.visible = gone < .995;
    if (hands) {
      tweezers.visible = p.tweezers > .01 && p.tweezers < 2.99; tweezers.rotation.set(1.22, 0, 0);
      tweezers.position.copy(LATCHES.low); tweezers.position.y += rise; tweezers.position.z += out - Math.min(.8, pushed);
      tweezers.userData.grip(closed);
      const prying = p.pry > .01 && p.pry < 2.99;
      driver.visible = prying || (p.driver > .01 && p.driver < 4.99);
      if (prying) { driver.position.copy(LATCHES.stick); driver.position.y -= under; driver.position.z -= away; driver.rotation.set(-Math.PI + slope, 0, 0); }
      else { driver.position.lerpVectors(LATCHES.left, LATCHES.right, side); driver.position.y += above; driver.position.z += ahead; driver.rotation.set(1.42, leant, 0); }
    }
    sonde.userData.bend(...FLIGHT_BEND.map((x, n) => mix(LOOSE_BEND[n], x, p.lean)));

    if (p.mark > 0 && !mark.material.map) {
      mark.material.map = new TextureLoader().load(ASSETS + 'models/board-mark.webp');
      mark.material.map.colorSpace = SRGBColorSpace; mark.material.map.anisotropy = 8;
      mark.material.needsUpdate = true;
    }
    mark.visible = p.mark > .01; mark.material.opacity = p.mark;

    if (s.tool) {
      s.holder.visible = p.tool > .01;
      s.holder.position.y = -14.6 - 22 * (1 - smooth(0, 1, p.tool));
      lines.forEach((w, i) => { const k = clamp(p.wires - i); w.visible = k > .01; w.userData.grow(smooth(0, 1, k)); });
    }
    const pins = p.pin ? [p.pin].flat() : [];
    while (rings.length < pins.length) { const r = createRing(0xff6b2c, .17); parts.board.add(r); rings.push(r); }
    rings.forEach((r, i) => {
      r.visible = i < pins.length;
      if (!r.visible) return;
      const at = pinPosition(pins[i]);
      r.position.copy(at).y -= .06;
      r.rotation.x = Math.PI / 2;
      r.scale.setScalar(still ? 1 : 1 + .16 * Math.sin(time * 5 - i));
    });

    const beat = still ? 1 : time % 1 < .5, five = still ? 1 : time % 4 < 1.5 && time % .3 < .16;
    lamp.set(p.led === 'wait' ? beat ? 'orange' : 'off' : p.led === 'five' ? five ? 'green' : 'off' : p.led, p.front < .5);
    chip.material.emissiveIntensity = p.heat * (still ? 1.4 : 1.3 + .7 * Math.sin(time * 2));

    if (s.train) {
      s.train.visible = p.train > .01;
      s.train.position.y = 90 * (1 - smooth(0, 1, p.train));
      const e = p.rise;
      rig.position.y = 150 * e * e;
      rig.rotation.set(still ? 0 : Math.sin(time * .9) * .03 * p.train, still ? 0 : Math.sin(time * .3) * .25 * e, still ? 0 : Math.sin(time * .7) * .035 * p.train);
    }
  };
  return s;
}

// ── The guides ─────────────────────────────────────────────────────────────────────────────────
// steps: { title, text, steps: [text], table: [[...]] (the first row is the head), after: more steps, more: [[colour, text]], note, warn, eye, look, set, labels: scene => [[place, text, dx, dy]] }
const pinLabel = n => s => [n].flat().map((k, i) => [() => s.parts.board.localToWorld(pinPosition(k)), `${k}  ${PINS[k]}`, i % 2 ? -50 : 64, i % 2 ? 70 : 30]);
const onPart = (s, at) => () => s.parts.board.localToWorld(at.clone());

const GUIDES = {
  open: {
    title: 'Open the case', about: 'Two latches, a pair of tweezers and a small screwdriver.',
    build: stage => bench(stage, { hands: true }),
    steps: [
      { title: 'What holds the case together', text: 'A white plate at the top of the front and a small clip under the label. You need pointed tweezers and a small flat screwdriver.', eye: [10, 5, 48], look: [0, .6, 0], set: { ...CLOSED, lean: 0 },
        labels: s => [[() => LATCHES.left.clone().setX(-.9), 'Upper plate', -80, -30], [() => LATCHES.low.clone(), 'Lower clip', -80, 40]] },
      { title: 'Lift the clip of the stick', text: 'The stick of the unwinder sits in the back of the case. Its clip is in the long slot at the top edge. Lift it with a fingernail or with the screwdriver.', eye: [-9, 4, -24], look: [-.4, 6.6, -1.6], set: { ...CLOSED, lean: 0, pry: 2 }, time: 2.6 },
      { title: 'Pull out the stick', text: 'Pull it towards you, firmly and with care. It slides out of the back, not upwards.', eye: [-24, 12, -44], look: [0, 6, -2], set: { ...CLOSED, lean: 0, pry: 3, stick: 1 }, time: 2.6 },
      { title: 'Squeeze the lower clip', text: 'Look for the small window under the label. Put one tip of the tweezers on each side and squeeze the two white hooks towards each other.', eye: [-5, -5.2, 15], look: [-.3, -5.4, .8], set: { ...FREE, tweezers: 2 }, time: 2.4 },
      { title: 'Push it out', text: 'Keep squeezing and push. The clip leaves through the back of the case.', eye: [-15, -13, -19], look: [0, -5.2, -1], set: { ...FREE, tweezers: 2, low: .72 },
        labels: s => [[() => s.parts.lowclip.localToWorld(LATCHES.low.clone().setZ(-1.9)), 'Lower clip', 70, 40]] },
      { title: 'Release one side of the plate', text: 'Put the screwdriver into the outer end of a window of the upper plate. Lean the handle towards the middle of the plate: the blade pushes the latch inwards and the edge of the plate outwards. It takes some force.', eye: [-6, 12.4, 14], look: [-.7, 6.8, 1.2], set: { ...FREE, tweezers: 3, low: 1, driver: 2 }, time: 3 },
      { title: 'Release the other side', text: 'Do the same in the second window. The plate comes off.', eye: [4, 12.4, 14], look: [-.7, 6.8, 1.2], set: { ...FREE, tweezers: 3, low: 1, driver: 4 }, time: 3.2,
        warn: 'Lever against the plastic, not against the foam: it dents easily.' },
      { title: 'Lift the front off', text: 'Lay the sonde on its back and lift the front straight up. The board, the sensor boom and the antenna stay in the back half.', eye: [26, 8, 44], look: [0, 0, 0], set: { ...FREE, tweezers: 3, low: 1, driver: 5, plate: 1, front: .5 }, time: 2.2 },
      { title: 'Take out the board', text: 'It lies loose in the back half. Hold it by its edges and guide the sensor boom out between the two latches.', eye: [24, 8, 44], look: [0, 0, 0], set: { ...FREE, tweezers: 3, low: 1, driver: 5, plate: 1, front: 2, back: .5 }, time: 2,
        warn: 'Do not pull on the sensor boom or the antenna, and do not touch the sensors at its end.' },
      { title: 'Close it again', text: 'Lay the strip into its slot and put the halves together. Press the plate on until both latches click, then push the lower clip in from the back.', eye: [22, 6, 52], look: [0, 1, 0], set: { ...CLOSED, lean: 0, stick: 1 }, plain: true, time: 2.4 },
    ],
  },
  sonde: {
    title: 'Inside the sonde', about: 'The case, the board, the sensors and the connectors.',
    build: stage => bench(stage),
    steps: [
      { title: 'The RS41', text: 'The foam case holds the electronics and two AA cells. The strip on top carries the sensors, the wire below is the antenna.', eye: [24, 6, 58], look: [0, 2.5, 0], set: CLOSED,
        labels: s => [[s.sonde.getObjectByName('humidity'), 'Sensor boom', -50, -20], [() => new Vector3(-1.5, -12, 0), 'Antenna', 60, 30], [() => STICK_END.clone().setY(15), 'Stick of the unwinder', 60, -10]] },
      { title: 'Open the case', text: 'A plastic plate at the top and a clip at the bottom hold the two halves together. The guide “Open the case” shows how to release them.', eye: [40, 10, 46], look: [0, 0, 0], set: { ...CLOSED, stick: 1, clips: 1, lean: 0, front: .5, back: .5 } },
      { title: 'Batteries', text: 'Two AA cells in series, 3 V. Use lithium cells (FR6): they keep working in the cold of the stratosphere.', eye: [9, 3, 38], look: [0, -.4, 0], set: { ...OPEN, back: 0 },
        labels: s => [[() => s.parts.holder.localToWorld(new Vector3(.8, .6, 1.6)), '2 × AA, 3 V', 76, -60]] },
      { title: 'Front of the board', text: 'The processor runs the firmware, its clock comes from the 24 MHz oscillator. The button and the LEDs sit under the label of the case.', eye: [-5, 2, 32], look: [.6, -.4, 0], set: { ...OPEN, back: 0, cells: 1 },
        labels: s => [[onPart(s, onBoard(776, 426, .2)), 'Processor', -90, -40], [onPart(s, onBoard(755, 515, .15)), '24 MHz oscillator', -70, 60], [onPart(s, onBoard(1311, 607, .16)), 'LEDs', -60, 46], [onPart(s, onBoard(1297, 246, .3)), 'Button', 70, 40]] },
      { title: 'Back of the board', text: 'Here are the GNSS receiver with its antenna and the radio. The coil switches the sonde on when an NFC phone comes near.', eye: [5, 3, -32], look: [0, -.4, 0], set: { ...OPEN, module: 1 },
        labels: s => [[onPart(s, behind(84, 420)), 'GNSS antenna', 70, -30], [onPart(s, behind(234, 494)), 'GNSS receiver', -70, -20], [onPart(s, behind(940, 364)), 'Radio', 80, 20], [onPart(s, behind(1250, 420, -.06)), 'NFC coil', 90, 50]] },
      { title: 'Sensors', text: 'The temperature sensor is at the very end of the strip. The humidity sensor has a thermometer and a heater of its own, so that it stays free of ice.', eye: [6, 20, 28], look: [-.6, 16.6, 1.8], set: { ...CLOSED, stick: 1, lean: 0 },
        labels: s => [[s.sonde.getObjectByName('temperature'), 'Temperature', 70, -30], [s.sonde.getObjectByName('humidity'), 'Humidity', 76, 30]] },
      { title: 'Connectors', text: 'The 10-pin XDATA connector takes the programmer, the serial cable and the ozone interface. The black one in the middle takes the RPM411 pressure module.', eye: [-6, -8, -34], look: [0, -1.4, 0], set: { ...OPEN, module: 1 },
        labels: s => [[onPart(s, pinPosition(5)), 'XDATA', 70, 40], [onPart(s, behind(625, 562, -.25)), 'RPM411', -80, -40]] },
    ],
  },
  board: {
    title: 'Find the board model', about: 'The last digit of the marking decides which firmware fits.',
    build: stage => bench(stage),
    steps: [
      { title: 'Turn the board over', text: 'Open the case and look at the back of the board, the side without the batteries.', eye: [8, 4, -33], look: [0, 0, 0], set: OPEN },
      { title: 'Read the marking', text: 'It is printed inside the coil at the lower end of the board and starts with RSM.', eye: [.06, -3.9, -10], look: [.06, -3.95, 0], set: { ...OPEN, module: 1, mark: 1 } },
      { title: 'The last digit counts', text: 'The board in the picture is an RSM425, so it is an RSM4x5.', more: [['#4da3ff', '4 or 5: choose RSM4x4 / RSM4x5'], ['#f0b429', '1 or 2: choose RSM4x2 / RSM4x1']], eye: [2.6, -4.6, -8], look: [.06, -3.95, 0], set: { ...OPEN, module: 1, mark: 1 },
        warn: 'The two generations have different processors. The firmware for one does not run on the other.' },
    ],
  },
  serial: {
    title: 'Find the serial number', about: 'With it the builder loads the factory calibration of your sonde.',
    build: stage => bench(stage, { serial: 'X1234567' }),
    steps: [
      { title: 'On the sensor boom', text: 'The number is printed along the silver strip: a letter and seven digits.', eye: [4.4, 13, 14], look: [-.8, 12.2, 1.2], set: { ...CLOSED, stick: 1, lean: 0 } },
      { title: 'On the case', text: 'The label on the front shows the same number, as long as the boom and the case belong together.', eye: [5, -5.6, 21], look: [.4, -5, 1], set: CLOSED,
        warn: 'The calibration belongs to the sensors. If the numbers differ, use the one on the boom.' },
      { title: 'Enter it in the builder', text: 'The builder downloads the calibration that receivers of SondeHub collected while the sonde flew with its factory firmware. If nobody received the sonde, the builder can receive the calibration from it with an RTL-SDR, before you flash it.', eye: [26, 8, 58], look: [0, 3, 0], set: CLOSED },
    ],
  },
  rpm411: {
    title: 'Fit the pressure module', about: 'The RPM411 plugs into the back of the board.',
    build: stage => bench(stage),
    steps: [
      { title: 'Open the back', text: 'Switch the sonde off. Release the two latches of the case, see “Open the case”, and take the back half off.', eye: [-22, 6, -44], look: [0, 0, 0], set: { ...CLOSED, stick: 1, clips: 1, lean: 0, back: 1, module: 1 } },
      { title: 'Find the connector', text: 'It is the black one in the middle of the back.', eye: [-7, 2, -25], look: [0, .8, 0], set: { ...CLOSED, stick: 1, clips: 1, lean: 0, back: 2, module: 1 },
        labels: s => [[onPart(s, behind(625, 562, -.25)), 'Connector', 76, 46]] },
      { title: 'Plug it in', text: 'The label of the module faces the board, the sensor faces you. The module lies across the board. Press it down evenly.', eye: [-9, 5, -24], look: [0, .8, 0], set: { ...CLOSED, stick: 1, clips: 1, lean: 0, back: 2 },
        labels: s => [[s.parts.rpm411.userData.module, 'RPM411', 90, -70]] },
      { title: 'Close the case', text: 'In the builder choose the RPM411 as the pressure mode. Then compare the reading in Ground Control with the pressure at your altitude, not reduced to sea level: it should agree to about 1 hPa.', eye: [-24, 6, -58], look: [0, 1, 0], set: CLOSED },
    ],
  },
  stlink: {
    title: 'Connect the ST-Link', about: 'Four wires to the XDATA connector, then flash from the browser.',
    build: stage => bench(stage, { tool: 'stlink', wires: [['GND', 1], ['SWCLK', 8], ['SWDIO', 9], ['3.3V', 4]] }),
    steps: [
      { title: 'What you need', text: 'An ST-Link V2 or V3, also one of the inexpensive copies, and four jumper wires with sockets.', eye: [-8, -10, -38], look: [.4, -7.4, 0], set: { ...OPEN, front: 0, cells: 0, tool: 1 },
        labels: s => [[() => s.tool.localToWorld(new Vector3(0, .4, .8)), 'ST-Link', 80, 30], [onPart(s, pinPosition(5)), 'XDATA', 80, -40]] },
      { title: 'Know which pin is 1', text: 'Hold the back of the board towards you with the connector down. The cut-out faces you; the odd pins are on that side, pin 1 nearest to the middle of the board.', eye: [.3, -12.4, -6.6], look: [1.2, -5.7, -.4], set: { ...OPEN, pin: [1, 9] }, labels: pinLabel([1, 9]),
        warn: 'The pins are 2 mm apart, not 2.54 mm. Single jumper wires hold well enough.' },
      { title: 'GND', text: 'Connect GND of the ST-Link to pin 1. Pin 10 is GND as well.', eye: [-4.6, -12, -19], look: [.9, -8.5, -.4], set: { ...OPEN, tool: 1, wires: 1, pin: 1 }, labels: pinLabel(1) },
      { title: 'SWCLK', text: 'The clock goes to pin 8. Some programmers call it CLK.', eye: [-4.6, -12, -19], look: [.9, -8.5, -.4], set: { ...OPEN, tool: 1, wires: 2, pin: 8 }, labels: pinLabel(8) },
      { title: 'SWDIO', text: 'The data line goes to pin 9. Some programmers call it DIO.', eye: [-4.6, -12, -19], look: [.9, -8.5, -.4], set: { ...OPEN, tool: 1, wires: 3, pin: 9 }, labels: pinLabel(9) },
      { title: 'Power from the ST-Link', text: 'If it supplies 3.3 V with at least 200 mA, take both batteries out and connect 3.3 V to pin 4.', eye: [-4.6, -12, -19], look: [.9, -8.5, -.4], set: { ...OPEN, tool: 1, wires: 4, pin: 4 }, labels: pinLabel(4),
        warn: 'Never connect 3.3 V while the batteries are in.' },
      { title: 'Or power from the batteries', text: 'Leave pin 4 open, put both cells in and switch the sonde on with its button.', eye: [22, -7, 44], look: [0, -6, 0], set: { ...OPEN, back: 0, tool: 1, wires: 3 },
        labels: s => [[() => s.parts.holder.localToWorld(new Vector3(.8, .6, 1.6)), '2 × AA', 76, -60], [onPart(s, onBoard(1297, 246, .3)), 'Button', 70, 30]] },
      { title: 'Flash', text: 'Compile the firmware, click “Flash the sonde” and select the ST-Link in the window of the browser. The protection of the factory firmware is removed automatically.', eye: [-16, -8, -46], look: [0, -6, 0], set: { ...OPEN, front: 0, tool: 1, wires: 4 },
        warn: 'WebUSB works in Chrome, Edge and Opera on a computer.' },
    ],
  },
  cable: {
    title: 'Connect the serial cable', about: 'Three wires for Ground Control.',
    build: stage => bench(stage, { tool: 'uart', wires: [['GND', 1], ['TX', 2], ['RX', 3]] }),
    steps: [
      { title: 'A 3.3 V adapter', text: 'Any USB-UART adapter with 3.3 V levels will do. On many of them the voltage is set with a jumper.', eye: [-8, -10, -38], look: [.4, -7.4, 0], set: { ...OPEN, front: 0, tool: 1 },
        warn: 'Signals of 5 V can destroy the processor.', labels: s => [[() => s.tool.localToWorld(new Vector3(0, .2, .6)), 'USB-UART', 80, 30], [onPart(s, pinPosition(5)), 'XDATA', 80, -40]] },
      { title: 'GND', text: 'GND of the adapter goes to pin 1.', eye: [-4.6, -12, -19], look: [.9, -8.5, -.4], set: { ...OPEN, tool: 1, wires: 1, pin: 1 }, labels: pinLabel(1) },
      { title: 'TX to RX', text: 'TX of the adapter goes to pin 2, where the sonde receives.', eye: [-4.6, -12, -19], look: [.9, -8.5, -.4], set: { ...OPEN, tool: 1, wires: 2, pin: 2 }, labels: pinLabel(2) },
      { title: 'RX to TX', text: 'RX of the adapter goes to pin 3, where the sonde transmits.', eye: [-4.6, -12, -19], look: [.9, -8.5, -.4], set: { ...OPEN, tool: 1, wires: 3, pin: 3 }, labels: pinLabel(3) },
      { title: 'Power', text: 'The sonde runs on its two AA cells. Cleaning the humidity sensor takes up to 0.6 A for a minute, more than most adapters supply.', eye: [22, -7, 44], look: [0, -6, 0], set: { ...OPEN, back: 0, tool: 1, wires: 3 },
        labels: s => [[() => s.parts.holder.localToWorld(new Vector3(.8, .6, 1.6)), '2 × AA', 76, -60]] },
      { title: 'Open Ground Control', text: 'Click Connect and choose the adapter. The speed is 115200 baud with the combined log and telemetry, and 9600 baud in the ozone mode.', eye: [-16, -8, -46], look: [0, -6, 0], set: { ...OPEN, front: 0, tool: 1, wires: 3 } },
    ],
  },
  start: {
    title: 'Start and LED signals', about: 'What the LED shows during start-up and before the launch.',
    build: stage => bench(stage),
    steps: [
      { title: 'Switch it on', text: 'Press the button under the power symbol briefly, or hold a phone with NFC against the lower part of its back. The LED lights up red.', eye: [5, -6, 24], look: [0, -4.6, 1], set: { ...CLOSED, led: 'red' } },
      { title: 'Blinking orange: calibration', text: 'The sonde cleans the humidity sensor at 145 °C and measures its zero.', eye: [15, 10, 40], look: [-.6, 4, 2], set: { ...CLOSED, led: 'wait', heat: 1 },
        warn: 'Do not touch the sensors until a minute after the blinking has stopped.', labels: s => [[s.sonde.getObjectByName('humidity'), 'Very hot', 70, -20]] },
      { title: 'Five green blinks: ready', text: 'The start-up is finished and transmission begins.', eye: [5, -6, 24], look: [0, -4.6, 1], set: { ...CLOSED, led: 'five' } },
      { title: 'Orange: waiting for satellites', text: 'Fewer than five satellites are in use. Put the sonde outdoors with a free view of the sky.', eye: [5, -6, 24], look: [0, -4.6, 1], set: { ...CLOSED, led: 'orange' } },
      { title: 'Green: ready for launch', text: 'Position and sensors are fine. Above 1000 m the LED goes out to save energy.', eye: [5, -6, 24], look: [0, -4.6, 1], set: { ...CLOSED, led: 'green' } },
      { title: 'Red: a fault', text: 'A sensor, the pressure module, the calibration or the battery. Ground Control names the cause.', eye: [5, -6, 24], look: [0, -4.6, 1], set: { ...CLOSED, led: 'red' } },
    ],
  },
  slots: {
    title: 'Plan the transmissions', about: 'Time slots, frequencies and several sondes.', flat: true,
    steps: [
      { title: 'Everything follows the clock', text: 'Each mode has an interval. The sonde takes the time from the satellites and transmits at the same seconds of every minute.', on: ['horusV3'], offer: ['horusV3', 'aprs'], second: false },
      { title: 'Several modes', text: 'They take turns. Every mode has a frequency and an interval of its own; try the buttons.', on: ['horusV3', 'aprs'], offer: ['horusV3', 'aprs', 'rtty', 'pip'], second: false },
      { title: 'NFW Sounding Protocol', text: 'It has no time slots. It sends one frame per second and waits while another mode transmits. For a complete profile use it alone or give the other modes long intervals.', on: ['horusV3', 'aprs', 'sounding'], offer: ['horusV3', 'aprs', 'sounding'], second: false,
        note: 'The frequency has to be at least 15 kHz away from the other modes and from other sondes.' },
      { title: 'Two sondes on one frequency', text: 'Give the second sonde another offset. With 7 seconds between them the packets never meet.', on: ['horusV3', 'second'], offer: ['horusV3', 'aprs'] },
      { title: 'Leave room', text: 'A mode can only start when the one before it has finished. Morse takes about half a minute, so the others have to wait.', on: ['horusV3', 'aprs', 'morse'], offer: ['horusV3', 'aprs', 'morse'], second: false,
        warn: 'If there is not enough time for all packets, some of them are left out.' },
    ],
  },
  launch: {
    title: 'Prepare the launch', about: 'From the last check to letting go.', sky: true,
    build: stage => bench(stage, { train: true }),
    steps: [
      { title: 'Outdoors, LED green', text: 'Switch the sonde on in the open and wait for the green light. Compare temperature and pressure with a station nearby.', eye: [6, -3, 30], look: [0, -2.6, 1], set: { ...CLOSED, lean: 0, led: 'green' } },
      { title: 'Bend the sensor boom', text: 'Bend the strip forward by about 45°, so that the air flows freely past the sensors.', eye: [40, 14, 26], look: [0, 9, 2], set: { ...CLOSED, led: 'green' },
        labels: s => [[s.sonde.getObjectByName('humidity'), '45°', 70, 20]] },
      { title: 'Free the antenna', text: 'The wire has to hang straight down. Do not shorten, wind up or cover it.', eye: [20, -9, 50], look: [0, -9, 0], set: { ...CLOSED, led: 'green' }, labels: () => [[() => new Vector3(-1.45, -15, 0), 'Antenna', 70, 20]] },
      { title: 'Tie it together', text: 'Balloon, parachute, unwinder, sonde. The unwinder lets out its string slowly after the launch and brings the sonde out of the wake of the balloon.', eye: [120, 60, 560], look: [0, 122, 0], set: { ...CLOSED, train: 1 },
        labels: s => [[() => s.balloon.getWorldPosition(new Vector3()), 'Balloon', 150, -20], [() => s.chute.getWorldPosition(new Vector3()), 'Parachute', 110, 10], [() => s.rig.localToWorld(new Vector3(0, 0, 0)), 'Sonde', 90, 20]],
        warn: 'Drawn shorter than it is. Follow the aviation rules of your country and ask for the permission it requires.' },
      { title: 'Let go', text: 'Hold the sonde until the balloon pulls the string tight, then release it. The sonde detects the flight, the burst and the landing by itself.', eye: [150, -10, 700], look: [0, 220, 0], set: { ...CLOSED, train: 1, rise: 1 } },
    ],
  },
  receiver: {
    title: 'Set up the receiver', about: 'RTL-SDR, antenna and driver for the Sounding Protocol page.',
    build: receiverScene, away: 1.15,
    steps: [
      { title: 'Receiver and antenna', text: 'The NFW Sounding Protocol is received with an RTL-SDR stick (RTL2832U with an R820T, R828D, R860, FC0013 or E4000 tuner) and a vertically polarised antenna for the 70 cm band, 430 to 440 MHz. The browser needs WebUSB: Chrome or Edge on Windows, macOS, Linux and Android.', eye: [34, 4, 74], look: [6, -4, 0], set: { laptop: 0 },
        labels: s => [[() => s.antenna.localToWorld(new Vector3(0, 12, 0)), 'Antenna', 80, -10], [() => s.stick.localToWorld(new Vector3(0, .6, 0)), 'RTL-SDR stick', 60, -70]] },
      { title: 'Antenna for the 70 cm band', text: 'Any vertical antenna for 430 to 440 MHz is suitable, also one for 2 m and 70 cm. A quarter-wave ground plane antenna is easy to build: a vertical element of 16.4 cm and four radials of 17.2 cm, inclined downwards by 45°. The inner conductor of the cable goes to the element, its screen to the radials.', eye: [30, 16, 56], look: [0, 6, 0], set: { laptop: 0 },
        note: 'It covers the whole band, so the frequency of the radiosonde can be chosen freely. With a telescopic dipole set both arms to 16 cm and mount it vertically.',
        labels: s => [[() => s.antenna.localToWorld(new Vector3(0, 13, 0)), '16.4 cm', 80, -10], [() => s.antenna.localToWorld(new Vector3(6.5, -6.6, 6.5)), '17.2 cm', 80, 20]] },
      { title: 'Location of the antenna', text: 'Mount it outdoors, as high as possible and with a free view to the horizon: at a distance of 200 km a radiosonde at 20 km altitude is only 5° above it. Buildings, trees and closed windows attenuate the signal.', eye: [-26, -26, 66], look: [0, 2, 0], set: { laptop: 0 },
        note: 'With more than about 10 m of cable, use a preamplifier at the antenna. The bias tee in the receiver settings can supply it.' },
      { title: 'Driver', text: 'Required once per computer:', more: [['#4da3ff', 'Windows: open Zadig, select “Bulk-In, Interface (Interface 0)” and replace its driver with WinUSB'], ['#35c06a', 'Linux: install the package rtl-sdr (sudo apt install rtl-sdr), which grants access and disables the TV driver, then restart'], ['#f0b429', 'macOS and Android: no driver required']],
        eye: [22, -9, 27], look: [11, -20, 5], set: { laptop: 0 } },
      { title: 'Connect', text: 'Plug in the stick, open Sounding Protocol, click “Connect receiver” and select the stick in the window of the browser. It is usually listed as RTL2838UHIDIR or Bulk-In, Interface.', eye: [20, 6, 66], look: [24, -12, 0], set: { laptop: 1 },
        warn: 'Close other programs that use the stick, because only one can use it at a time.' },
      { title: 'Frequency and gain', text: 'Set the frequency from the Firmware Builder, 437.700 MHz by default. Deviations of up to ±40 kHz are corrected automatically. The tab Receiver shows the spectrum, the signal-to-noise ratio and the corrected bytes of each frame.', eye: [31, -4, 44], look: [31, -11, 0], set: { laptop: 1 },
        note: 'If a strong transmitter is nearby, or during tests next to the radiosonde, set a fixed low gain.' },
    ],
  },
  ozone: {
    title: 'Ozone sounding', about: 'An ECC ozone sensor with the OIF411 interface.',
    build: ozoneScene, away: 1.3,
    steps: [
      { title: 'What flies', text: 'A foam box with the pump, the ozone cell and the OIF411. The radiosonde is mounted on its side and connected with the XDATA cable.', eye: [-56, 14, 44], look: [-1, 3, 0], set: { ghost: 0, run: 0, fill: 0 } },
      { title: 'Settings', text: 'In the builder set the cable port to mode 3 and the pressure to mode 1, the RPM411. The pump efficiency depends on the pressure, so the pressure has to be right.', eye: [-46, 6, 52], look: [-1, -1, 4], set: { ghost: .35, run: 0, fill: 0 },
        labels: s => [[s.at(9, 0, 113), 'XDATA cable', 90, 40]] },
      { title: 'Solutions: what you need', text: 'The four salts in reagent grade: potassium iodide KI (about 150 g), potassium bromide KBr, sodium dihydrogen phosphate NaH₂PO₄·H₂O and disodium hydrogen phosphate Na₂HPO₄·12H₂O. Also double-distilled water, a scale that shows 0.01 g, a 1 litre measuring flask, a dark 1 litre bottle, a 100 ml bottle and two 5 ml syringes, marked “cathode” and “anode”.',
        note: 'Wear gloves and safety glasses.', eye: [-44, 12, 24], look: [-3, 2, 1], set: { ghost: 1, run: 0 } },
      { title: 'Cathode solution, 1 litre', steps: ['Pour 500 ml of distilled water into the measuring flask.', 'Add the salts in this order. Shake after each one until it is completely dissolved:'],
        table: [['', 'SPC-6A', 'EN-SCI'], ['KI', '10.00 g', '5.00 g'], ['KBr', '25.00 g', '12.50 g'], ['NaH₂PO₄·H₂O', '1.25 g', '0.63 g'], ['Na₂HPO₄·12H₂O', '5.00 g', '2.50 g']],
        after: ['Fill up with distilled water to exactly 1000 ml and shake again.', 'Pour the solution into the dark bottle. Write the type and the date on it.'],
        note: 'SPC-6A: 1 % KI, full buffer. EN-SCI: 0.5 % KI, half buffer. For less, divide everything by the same number.', eye: [-44, 12, 24], look: [-3, 2, 1], set: { ghost: 1, run: 0 } },
      { title: 'If the label names another hydrate', text: 'The phosphates are sold with different amounts of crystal water. Weigh out this instead:',
        table: [['', 'SPC-6A', 'EN-SCI'], ['NaH₂PO₄·2H₂O', '1.41 g', '0.71 g'], ['NaH₂PO₄, anhydrous', '1.09 g', '0.54 g'], ['Na₂HPO₄·7H₂O', '3.74 g', '1.87 g'], ['Na₂HPO₄·2H₂O', '2.49 g', '1.24 g'], ['Na₂HPO₄, anhydrous', '1.98 g', '0.99 g']],
        note: 'One of the first two and one of the last three, for 1 litre.', eye: [-44, 12, 24], look: [-3, 2, 1], set: { ghost: 1, run: 0 } },
      { title: 'Anode solution, 50 ml', steps: ['Pour 50 ml of the finished cathode solution into the 100 ml bottle.', 'Add 125 g of KI, close the bottle and shake it for several minutes. It gets cold.', 'Let it warm up to room temperature and shake once more.', 'Crystals must remain at the bottom: only then is the solution saturated. If none are left, add more KI.'],
        note: 'For the sensor use the clear liquid above the crystals.', eye: [-44, 12, 24], look: [-3, 2, 1], set: { ghost: 1, run: 0 } },
      { title: 'Storage', text: 'Keep both bottles closed, in the dark and at 20 to 25 °C. Prepare new solutions after a few months, and at once if one turns yellow: that is iodine. A flight needs about 15 ml of the cathode solution and 3 ml of the anode solution.',
        warn: 'Never use one syringe for both solutions. A trace of the anode solution in the cathode spoils the measurement.', eye: [-44, 12, 24], look: [-3, 2, 1], set: { ghost: 1, run: 0 } },
      { title: 'Fill the cathode', text: '3.0 cm³ of cathode solution, then wait 2 minutes, so that the bridge between the two chambers soaks it up.', eye: [-40, 9, 16], look: [-3, 2, 1], set: { ghost: 1, run: 0 }, labels: s => [[s.at(-44, 34, 17), 'Ozone cell', 90, 70]] },
      { title: 'Fill the anode', text: '1.5 cm³ of the same solution, saturated with KI.', eye: [-40, 9, 16], look: [-3, 2, 1], set: { ghost: 1, run: 0 }, labels: s => [[s.at(-44, 34, 17), 'Ozone cell', 90, 70]] },
      { title: 'Measure the pump', text: 'Take the time the pump needs for 100 ml of air with a soap bubble flow meter. Enter it in seconds in the builder.', eye: [-30, 14, 30], look: [-1, 6, 0], set: { ghost: 1, run: 1 }, labels: s => [[s.at(-4, 122, 14), 'Pump', 80, -70]] },
      { title: 'Measure the background current', text: 'Let the pump draw air without ozone through the filter until the current settles. WMO/ASOPOS recommends less than 0.05 µA. Enter it in the builder.', eye: [-46, 8, 34], look: [-2, 3, 0], set: { ghost: 1, run: 1 }, labels: s => [[s.at(-44, 60, -22), 'OIF411', -80, -60]] },
      { title: 'Close the box and fly', text: 'The sonde transmits the partial pressure and the mixing ratio of ozone. The data recorder adds cell current, pump temperature and battery voltage.', eye: [-60, 12, 48], look: [-1, 3, 0], set: { ghost: 0, run: 1 } },
    ],
  },
};
Object.assign(GUIDES, {
  nfc: {
    title: 'Read the sonde with a phone', about: 'State, position, measurements and settings over NFC, without an app.',
    build: phoneScene,
    steps: [
      { title: 'The coil', text: 'The board has a coil for the 13.56 MHz field of a phone, at its lower end. The firmware answers like an NFC tag and sends a web address that contains the current data of the sonde.', eye: [6, -4, -32], look: [0, -2.4, 0], set: OPEN,
        note: 'With the boards RSM4x4 and RSM4x5. On an RSM4x2 a phone can only switch the sonde on.', labels: s => [[onPart(s, behind(1150, 420, -.06)), 'NFC coil', 90, 40]] },
      { title: 'Prepare the phone', text: 'Switch the sonde on, and unlock the screen of the phone. An iPhone XS, XR or newer reads tags at any time. On Android, NFC has to be switched on in the settings.', eye: [-24, 2, -52], look: [0, -5, -2], set: { ...CLOSED, lean: 0, led: 'green', phone: .55 },
        note: 'Remove thick or metal cases.' },
      { title: 'iPhone: the top edge', text: 'Hold the upper end of the phone flat against the lower part of the back of the sonde. Keep it still for two or three seconds.', eye: [-22, -3, -50], look: [0, -6.5, -2], set: { ...CLOSED, lean: 0, led: 'green', phone: 1, page: 1, field: 1 },
        labels: s => [[s.coil, 'NFC coil', 100, -70]] },
      { title: 'Android: the middle of the back', text: 'Most Android phones have their antenna in the middle of the back, some closer to the camera. Place this spot on the lower part of the sonde. If nothing happens, move the phone slowly by a centimetre or two.', eye: [-22, 0, -50], look: [0, -4.5, -2], set: { ...CLOSED, lean: 0, led: 'green', phone: 1, higher: 1, page: 1, field: 1 },
        labels: s => [[s.coil, 'NFC coil', 120, -60]] },
      { title: 'Open the page', text: 'An iPhone shows a message at the top: tap it. Android opens the browser. The page shows the state of the sonde, its position on a map, the measurements, faults, transmissions and settings. Read the sonde again to update it.', eye: [-10, -8, -38], look: [0, -10, -4], set: { ...CLOSED, lean: 0, led: 'green', phone: .9, page: 2 },
        note: 'The data are in the address behind the #. The browser does not send this part to the server.' },
      { title: 'When it works', text: 'Before the launch and after the landing, for as long as the sonde is switched on. It is off in flight. A phone can also switch the sonde on, like the button.', eye: [-26, 4, -50], look: [0, -4, -1], set: { ...CLOSED, lean: 0, led: 'green', phone: .55, page: 2 },
        note: 'In the Firmware Builder, section NFC, you can add a message for the person who finds the sonde.' },
    ],
  },
});
const ORDER = ['sonde', 'open', 'board', 'serial', 'slots', 'stlink', 'cable', 'start', 'nfc', 'launch', 'receiver', 'rpm411', 'ozone'];

// The phone comes from behind, where the coil is. phone: 1 = it touches the case, higher: 0 = with its top edge at the coil, 1 = with its middle, field: 1 = they talk
const COIL = new Vector3(0, -4.3, -1), TOUCH = -2.78;
function phoneScene(stage) {
  const s = bench(stage), phone = Stage.solid(createPhone()), waves = [0, 1, 2].map(() => { const w = createRing(0x6db4ff, 1); s.rig.add(w); return w; }), { apply } = s;
  phone.rotation.y = Math.PI;
  s.rig.add(phone);
  s.defaults = { ...s.defaults, phone: 0, higher: 0, page: 0, field: 0 };
  s.coil = () => new Vector3(COIL.x, COIL.y, TOUCH - .5);
  s.apply = (p, time) => {
    apply(p, time);
    const away = 1 - p.phone;
    phone.visible = p.phone > .01;
    phone.position.set(-20 * away, mix(-10.2, -4.3, p.higher) - 3 * away, TOUCH - 16 * away);
    phone.rotation.set(0, Math.PI - .5 * away, 0);
    phone.userData.screen(clamp(p.page, 0, 2));
    waves.forEach((w, i) => {
      const k = calm.matches ? (i + .5) / 3 : (time * .55 + i / 3) % 1;
      w.visible = p.field > .5; w.position.set(COIL.x, COIL.y, TOUCH - .46); w.scale.setScalar(.7 + 2.6 * k); w.material.opacity = .85 * (1 - k) * smooth(.5, 1, p.field);
    });
  };
  return s;
}

// The antenna on its mast, the stick beside it, the computer comes from the right until its socket holds the stick
function receiverScene(stage) {
  const rig = new Group(), antenna = Stage.solid(createAntenna()), stick = Stage.solid(createReceiver()), laptop = Stage.solid(createLaptop());
  antenna.position.set(0, 4, 0);
  stick.rotation.y = Math.PI / 2; stick.position.set(12, -20, 5);
  const coax = Stage.solid(createCoax([[0, 2.6, 1.25], [0, -4, 1.3], [0, -13, 1.35], [.6, -18.4, 2.2], [3.4, -20.2, 4.2], [6.4, -20, 5], [8, -20, 5]]));
  rig.add(antenna, stick, coax, laptop);
  stage.scene.add(rig);
  return { defaults: { laptop: 0 }, antenna, stick, apply(p) { laptop.visible = p.laptop > .01; laptop.position.set(31.9 + 46 * (1 - p.laptop), -20, 5); } };
}

function ozoneScene(stage) {
  const s = { defaults: { ghost: 0, run: 0, sonde: 1 } }, rig = new Group();
  stage.scene.add(rig);
  s.ready = import('./ozone.js').then(async ({ createOzone, at }) => {
    const o = createOzone(), sonde = Stage.solid(createSonde({}));
    s.at = (...v) => () => o.localToWorld(at(...v));
    await Promise.all([o.userData.ready, sonde.userData.ready]);
    sonde.userData.parts.stick.visible = false;
    rig.add(Stage.solid(o), sonde);
    s.ozone = o;
  });
  let turned = 0, last = 0;
  s.apply = (p, time) => {
    if (!s.ozone) return;
    turned += (time - last) * p.run; last = time;
    s.ozone.userData.ghost(p.ghost);
    s.ozone.userData.run(calm.matches ? .5 : turned);
  };
  return s;
}

// ── The player ─────────────────────────────────────────────────────────────────────────────────
class Player {
  constructor(id) {
    this.guide = GUIDES[id]; this.id = id;
    const root = this.root = $('guide'), g = this.guide;
    this.before = document.activeElement;
    root.innerHTML = `<div class="stage-host"></div><div class="flat hidden"><div class="h-panel"></div></div>
      <div class="top"><h2 id="guide-title"></h2><button type="button" aria-label="Close"><svg class="ico" viewBox="0 0 24 24" aria-hidden="true"><path d="M18 6 6 18"/><path d="m6 6 12 12"/></svg></button></div>
      <div class="side"><div class="steps"></div><div class="words" aria-live="polite"></div>
        <div class="nav"><button type="button" class="cta quiet back">Back</button><button type="button" class="cta next">Next</button></div></div>`;
    root.classList.toggle('sky', !!g.sky);
    root.querySelector('h2').textContent = g.title;
    root.querySelector('.top button').onclick = () => this.leave();
    root.querySelector('.back').onclick = () => this.go(this.n - 1);
    root.querySelector('.next').onclick = () => this.n + 1 < g.steps.length ? this.go(this.n + 1) : this.leave();
    this.dots = g.steps.map((s, i) => {
      const b = Object.assign(document.createElement('button'), { type: 'button', title: s.title, onclick: () => this.go(i) });
      b.setAttribute('aria-label', `Step ${i + 1}: ${s.title}`);
      return b;
    });
    root.querySelector('.steps').append(...this.dots);
    root.classList.remove('hidden');
    document.documentElement.classList.add('guide-open');
    this.keys = e => {
      if (e.key === 'Escape') this.leave();
      else if (e.key === 'ArrowRight') this.go(this.n + 1);
      else if (e.key === 'ArrowLeft') this.go(this.n - 1);
      else if (e.key === 'Tab') this.hold(e);
      else return;
      e.stopPropagation();
    };
    addEventListener('keydown', this.keys, true);
    // On a phone the drawing gets what the card below leaves
    const card = root.querySelector('.side');
    this.sized = new ResizeObserver(() => root.style.setProperty('--card', `${card.offsetHeight}px`));
    this.sized.observe(card);

    if (!g.flat) {
      try {
        this.stage = new Stage(root.querySelector('.stage-host'), { fov: 30 });
        this.stage.wheel = true;
        this.scene = g.build(this.stage);
        this.now = this.from = this.to = { ...this.scene.defaults };
        this.stage.onFrame = (dt, t) => this.frame(dt, t);
        this.scene.ready?.then(() => { if (!this.closed) { this.stage.warm(); this.point(); } }, e => console.warn(e.message));
      } catch (e) { this.stage?.destroy(); this.stage = null; console.warn('3D is not available:', e.message); }
    }
    this.place = () => {
      const narrow = innerWidth <= 860, st = this.stage;
      if (!st) return;
      st.shift = narrow ? 0 : Math.min(.36, 265 / innerWidth) + (g.away ? .06 : 0); st.lift = narrow ? .42 : 0; st.zoomOut = (narrow ? 1.45 : 1.06) * (g.away || 1);
      st._wake?.(true);
    };
    addEventListener('resize', this.place); this.place();
    this.go(0);
    root.querySelector('.next').focus({ preventScroll: true });
  }

  // The keyboard stays in the window
  hold(e) {
    const all = [...this.root.querySelectorAll('button:not(:disabled)')], i = all.indexOf(document.activeElement), next = all[(i + (e.shiftKey ? -1 : 1) + all.length) % all.length];
    e.preventDefault(); next.focus();
  }

  go(n) {
    const { steps, flat } = this.guide;
    if (n < 0 || n >= steps.length || n === this.n) return;
    const s = steps[n], first = this.n === undefined, far = s.plain || Math.abs(n - this.n) > 1;
    this.n = n;
    this.dots.forEach((b, i) => { b.classList.toggle('done', i <= n); i === n ? b.setAttribute('aria-current', 'step') : b.removeAttribute('aria-current'); });
    this.root.querySelector('.back').disabled = n === 0;
    this.root.querySelector('.next').textContent = n + 1 < steps.length ? 'Next' : 'Done';
    const el = (tag, text, cls) => Object.assign(document.createElement(tag), { textContent: text, className: cls ?? '' }), words = this.root.querySelector('.words');
    const list = document.createElement('ul');
    for (const [color, text] of s.more ?? []) { const li = document.createElement('li'), i = document.createElement('i'); i.style.setProperty('--c', color); li.append(i, text); list.append(li); }
    const doing = (items = [], start = 1) => { if (!items.length) return []; const ol = Object.assign(document.createElement('ol'), { start }); ol.append(...items.map(t => el('li', t))); return [ol]; };
    const table = document.createElement('table');
    (s.table ?? []).forEach((row, i) => { const tr = document.createElement('tr'); tr.append(...row.map((t, k) => { const cell = el(i && k ? 'td' : 'th', t); if (!i || !k) cell.scope = i ? 'row' : 'col'; return cell; })); table.append(tr); });
    words.replaceChildren(el('h3', s.title), ...(s.text ? [el('p', s.text)] : []), ...doing(s.steps), ...(s.table ? [table] : []), ...doing(s.after, (s.steps?.length ?? 0) + 1), ...(s.more ? [list] : []), ...(s.note ? [el('p', s.note)] : []), ...(s.warn ? [el('p', s.warn, 'warn')] : []));
    if (!calm.matches && !first) words.animate([{ opacity: 0, transform: 'translateY(8px)' }, { opacity: 1, transform: 'none' }], { duration: 320, easing: 'cubic-bezier(.2,.7,.2,1)' });

    if (flat) return this.flat(s);
    if (!this.stage) return;
    this.from = { ...this.now }; this.to = { ...this.scene.defaults, ...s.set };
    if (far) for (const tool of ['pry', 'tweezers', 'driver']) this.from[tool] = this.to[tool];      // the tools do not repeat the steps in between
    this.k = first || calm.matches ? 1 : 0; this.length = s.time ?? 1.5;
    this.stage.view(s.eye, s.look, first ? 0 : 1.5);
    this.stage.clearLabels();
    clearTimeout(this.later);
    this.later = setTimeout(() => this.point(), first || calm.matches ? 60 : this.length * 700);
  }

  // Labels, once the camera has arrived
  point() {
    if (this.closed || !this.stage) return;
    this.stage.clearLabels();
    const s = this.guide.steps[this.n], narrow = innerWidth <= 860;
    try { for (const [at, text, dx, dy] of s.labels?.(this.scene) ?? []) this.stage.label(at, text, narrow ? { dx: dx * .6, dy: dy * .7 } : { dx, dy }); } catch { /* the model is still on its way */ }
  }

  frame(dt, time) {
    if (this.k < 1) {
      this.k = Math.min(1, this.k + dt / this.length);
      const e = smooth(0, 1, this.k);
      this.now = Object.fromEntries(Object.entries(this.to).map(([n, v]) => [n, typeof v === 'number' && typeof this.from[n] === 'number' ? mix(this.from[n], v, e) : v]));
    } else this.now = this.to;
    this.scene.apply(this.now, time, dt);
    // the light comes along, so that the side in the picture is never in the shade
    const { camera, sun } = this.stage, y = Math.atan2(camera.position.x, camera.position.z) - .55, size = this.guide.steps[this.n].set.train ? 9 : 1;
    sun.position.set(Math.sin(y) * 27 * size, 22 * size, Math.cos(y) * 27 * size);
  }

  flat(s) {
    const box = this.root.querySelector('.flat'), host = document.createElement('div');
    box.classList.remove('hidden');
    host.className = 'radio-demo';
    box.firstElementChild.replaceChildren(host);
    demo(host, s);
  }

  leave() {
    if (history.state?.guide) history.back(); else { close(); if (location.hash.startsWith('#guides/')) history.replaceState(null, '', location.pathname + location.search + '#guides'); }
  }

  destroy() {
    this.closed = true;
    clearTimeout(this.later);
    removeEventListener('keydown', this.keys, true); removeEventListener('resize', this.place);
    this.sized.disconnect();
    this.stage?.destroy();
    this.root.classList.add('hidden'); this.root.replaceChildren();
    document.documentElement.classList.remove('guide-open');
    this.before?.focus?.({ preventScroll: true });
  }
}

let player;
export function close() { player?.destroy(); player = null; }
export function show(id) {
  if (!GUIDES[id]) return;
  close();
  if (location.hash !== `#guides/${id}`) history.pushState({ guide: id }, '', `${location.pathname}${location.search}#guides/${id}`);
  player = new Player(id);
  return player;
}

export function list() {
  const host = $('guide-list');
  if (host.childElementCount) return;
  for (const id of ORDER) {
    const g = GUIDES[id], b = document.createElement('button');
    b.type = 'button'; b.className = 'g-card';
    b.innerHTML = `<span class="frame"><img class="thumb" src="${ASSETS}guides/${id}.webp" width="640" height="400" loading="lazy" alt=""></span><span class="text"><h2></h2><p></p></span>`;
    b.querySelector('h2').textContent = g.title; b.querySelector('p').textContent = g.about;
    b.onclick = () => show(id);
    host.append(b);
  }
}
