// 3D models for the home page and the guides, built in code from measurements and the photos in
// hw/photos. Lengths are in centimetres. The sonde hangs the way it flies: y is up along the
// body (sensor boom at the top, antenna at the bottom), z points out of the front with the label.

import {
  BoxGeometry, BufferAttribute, BufferGeometry, CanvasTexture, CapsuleGeometry, CatmullRomCurve3, Color, CylinderGeometry, DoubleSide, ExtrudeGeometry, Group,
  LatheGeometry, Mesh, MeshBasicMaterial, MeshPhysicalMaterial, MeshStandardMaterial, Path, PlaneGeometry, RepeatWrapping, RoundedBoxGeometry, Shape,
  ShapeGeometry, SphereGeometry, SRGBColorSpace, TextureLoader, TorusGeometry, TubeGeometry, Vector2, Vector3,
} from '../vendor/three/three.js';

const MODELS = new URL('../models/', import.meta.url).href;
const loader = new TextureLoader();
const photos = {};

function photo(name) {
  return photos[name] ??= new Promise((resolve, reject) => loader.load(MODELS + name, t => {
    t.colorSpace = SRGBColorSpace; t.anisotropy = 8; resolve(t);
  }, undefined, reject));
}

export const plain = (color, roughness = .6, metalness = 0, more) => new MeshStandardMaterial({ color, roughness, metalness, ...more });
export const M = {
  plastic: plain(0xeeeeea, .5),
  silver:  plain(0xc9ccd0, .34, .95),
  gold:    plain(0xe8c98a, .27, 1),
  steel:   plain(0xb5b9be, .28, 1),
  cell:    plain(0xc9ccd1, .22, 1),
  board:   plain(0x0b6b39, .55),
  chip:    plain(0x17191b, .55),
  cream:   plain(0xe6dfc6, .55),
  ceramic: plain(0xeceae4, .4),
  black:   plain(0x1a1c1f, .5),
  wire:    plain(0x8d9299, .45, .6),
  string:  plain(0xf1efe6, .8),
  rubber:  plain(0x7d868a, .9),
};

export function mesh(geometry, material, x = 0, y = 0, z = 0) {
  const m = new Mesh(geometry, material);
  m.position.set(x, y, z);
  return m;
}
export const box = (w, h, d, material, x, y, z, r = 0) => mesh(r ? new RoundedBoxGeometry(w, h, d, 3, r) : new BoxGeometry(w, h, d), material, x, y, z);
export const tube = (points, radius, material, segments = 48) =>
  mesh(new TubeGeometry(new CatmullRomCurve3(points.map(p => p.isVector3 ? p : new Vector3(...p))), segments, radius, 10), material);

// A texture drawn on a canvas, w x h in pixels
export function drawn(w, h, paint) {
  const c = document.createElement('canvas');
  c.width = w; c.height = h;
  const t = new CanvasTexture(c);
  const run = () => { const g = c.getContext('2d'); g.clearRect(0, 0, w, h); g.save(); paint(g, w, h); g.restore(); t.needsUpdate = true; };
  t.colorSpace = SRGBColorSpace; t.anisotropy = 8;
  run();
  document.fonts?.ready.then(run);       // again, with the fonts of the page
  return t;
}

// ── Circuit board ──────────────────────────────────────────────────────────────────────────────
// Positions on it are pixels of the 1500 px wide photo rsm425_front.jpg: 110 px are 1 cm, measured
// on the pins of the connector, which are 2 mm apart.
const SCALE = 110;
const DEEP = -.78;                                              // cm, the board and what sits on it lie this much deeper than the origin
export const onBoard = (px, py, z = 0) => new Vector3((427 - py) / SCALE, (755 - px) / SCALE, z);

const OUTLINE = [[69, 253], [410, 227], [441, 226], [441, 256], [450, 264], [465, 264], [474, 256], [474, 226], [1034, 225], [1034, 255],
  [1043, 263], [1060, 263], [1069, 255], [1069, 225], [1441, 225], [1441, 355], [1390, 355], [1382, 363], [1382, 629], [1069, 629],
  [1069, 600], [1060, 592], [1043, 592], [1034, 600], [1034, 629], [474, 629], [474, 600], [465, 591], [450, 591], [441, 600], [441, 629],
  [410, 627], [69, 602]];
// The gap that keeps the heat of the reference resistors away from the rest, measured on the back
const ISLAND = [[106.5, 293], [219, 293], [219, 316], [207, 316], [207, 304.6], [117, 304.6], [117, 366], [207, 366], [207, 341.5], [219, 341.5], [219, 377.5], [106.5, 377.5]];
// [left, top, right, bottom, height in cm, material of the sides]
const FRONT_PARTS = [[727, 375, 825, 478, .14], [522, 399, 568, 447, .32, 'cream'], [263, 438, 296, 609, .24, 'cream'], [1266, 227, 1328, 264, .32],
  [736, 500, 775, 531, .09, 'steel'], [1018, 535, 1045, 560, .16, 'gold'], [1300, 596, 1322, 607, .08, 'cream'], [1300, 609, 1322, 620, .08, 'cream'],
  [475, 428, 511, 459, .1], [528, 516, 557, 541, .13], [597, 501, 626, 526, .13]];
const BACK_PARTS = [[274, 276, 319, 331, .13], [383, 386, 432, 437, .13], [366, 313, 393, 346, .1], [212, 471, 256, 517, .1], [919, 342, 962, 387, .1],
  [177, 513, 205, 537, .09, 'steel'], [78, 400, 91, 440, .1, 'cream'], [579, 536, 672, 588, .18]];

function photoUv(geometry, back) {
  const p = geometry.attributes.position, uv = geometry.attributes.uv;
  for (let i = 0; i < p.count; i++) {
    let px = 755 - SCALE * p.getY(i), py = 427 - SCALE * p.getX(i);
    if (back) { px = 72 + (px - 69) * .9978; py = 223 + (629 - py) * .9926; }
    uv.setXY(i, (px - 60) / 1390, 1 - (py - 215) / 425);
  }
  return geometry;
}

export function createBoard() {
  const g = new Group(), at = ([x, y]) => { const v = onBoard(x, y); return new Vector2(v.x, v.y); };
  const shape = new Shape(OUTLINE.map(at));
  for (const [x, y] of [[500, 251], [500, 602], [1331, 427]]) {
    const c = at([x, y]), hole = new Path();
    hole.absarc(c.x, c.y, .095, 0, Math.PI * 2, true);
    shape.holes.push(hole);
  }
  shape.holes.push(new Path(ISLAND.map(([x, y]) => at([69 + (x - 72) / .9978, 629 - (y - 223) / .9926]))));
  const slab = mesh(new ExtrudeGeometry(shape, { depth: .1, bevelEnabled: false }), M.board, 0, 0, -.05);
  const front = new MeshStandardMaterial({ roughness: .5 }), back = new MeshStandardMaterial({ roughness: .5 });
  photo('board-l412-front.webp').then(t => { front.map = t; front.needsUpdate = true; });
  photo('board-l412-back.webp').then(t => { back.map = t; back.needsUpdate = true; });
  const f = mesh(photoUv(new ShapeGeometry(shape), false), front, 0, 0, .051);
  const b = mesh(photoUv(new ShapeGeometry(shape), true), back, 0, 0, -.051);
  back.side = DoubleSide;
  g.add(slab, f, b);

  const part = ([l, t, r, bt, h, side = 'chip'], isBack) => {
    if (isBack) [l, r, t, bt] = [69 + (l - 72) / .9978, 69 + (r - 72) / .9978, 629 - (bt - 223) / .9926, 629 - (t - 223) / .9926];
    const a = onBoard(l, bt), c = onBoard(r, t), w = Math.abs(c.x - a.x), hh = Math.abs(a.y - c.y), x = (a.x + c.x) / 2, y = (a.y + c.y) / 2, s = isBack ? -1 : 1;
    const top = mesh(photoUv(new PlaneGeometry(w, hh).translate(x, y, 0), isBack), isBack ? back : front, 0, 0, s * (.05 + h + .001));
    g.add(box(w, hh, h, M[side], x, y, s * (.05 + h / 2)), top);
  };
  FRONT_PARTS.forEach(p => part(p, false));
  BACK_PARTS.forEach(p => part(p, true));

  g.add(createXdata());
  const led = onBoard(1311, 607, .16);
  const lamp = g.userData.lamp = createLamp();
  lamp.position.copy(led);
  g.add(lamp);
  const solder = onBoard(1331, 604);
  g.add(mesh(new CapsuleGeometry(.12, .6, 4, 12), M.steel, solder.x, solder.y, -.12));
  return g;
}

// The red and the green LED next to each other; both at once give orange. The light is drawn with a
// white-hot middle and a wide halo of the pure colour, so that it also shows on the white case.
// set(colour, inCase): 'red', 'green', 'orange' or 'off'; in the case it shines through the opening of the label.
const LAMP = { red: ['#ffd9cf', '#ff1f0a'], green: ['#dcffe2', '#00e23c'], orange: ['#fff3cf', '#ff9a00'] };
const lampMaps = {};
function lampMap(name) {
  return lampMaps[name] ??= drawn(256, 256, (g, w) => {
    const [core, pure] = LAMP[name], rgb = pure.slice(1).match(/../g).map(x => parseInt(x, 16)).join(), rgba = a => `rgba(${rgb},${a})`;
    const r = g.createRadialGradient(w / 2, w / 2, 0, w / 2, w / 2, w / 2);
    r.addColorStop(0, '#fff'); r.addColorStop(.07, core); r.addColorStop(.13, rgba(1)); r.addColorStop(.22, rgba(.86)); r.addColorStop(.42, rgba(.42)); r.addColorStop(.7, rgba(.13)); r.addColorStop(1, rgba(0));
    g.fillStyle = r; g.fillRect(0, 0, w, w);
  });
}
function createLamp() {
  const g = new Group(), light = () => new MeshBasicMaterial({ transparent: true, depthWrite: false, toneMapped: false });
  const chips = [-.06, .06].map(x => mesh(new SphereGeometry(.05, 12, 8), new MeshBasicMaterial({ toneMapped: false }), x, 0, 0));
  const halo = mesh(new PlaneGeometry(3.4, 3.4), light(), 0, 0, .02);
  halo.renderOrder = 3; halo.castShadow = halo.receiveShadow = false;
  g.add(...chips, halo);
  g.visible = false;
  g.set = (name, inCase) => {
    g.visible = name in LAMP;
    halo.position.z = inCase ? 1.05 - DEEP : .02;
    halo.material.depthTest = !inCase;    // it also shines on the edge of the case above the label
    if (!g.visible || g.shows === name) return;
    g.shows = name;
    chips[0].visible = name !== 'red'; chips[1].visible = name !== 'green';
    chips[0].material.color.set(LAMP.green[1]); chips[1].material.color.set(LAMP.red[1]);
    halo.material.map = lampMap(name); halo.material.needsUpdate = true;
  };
  return g;
}

// ── XDATA connector ────────────────────────────────────────────────────────────────────────────
// Lies on the back of the board at its lower end and opens downwards. The cut-out of the shroud
// faces away from the board; the odd pins are on that side, 1 is nearest to the middle of the board.
export const PINS = { 1: 'GND', 2: 'XDATA_RX', 3: 'XDATA_TX', 4: '+3V_MCU', 5: 'V_Boost', 6: 'VBAT', 7: 'MCU_RST', 8: 'SWCLK', 9: 'SWDIO', 10: 'GND' };
const XDATA = { px: 1441, py: 290, z: -.36 };
export function pinPosition(n) {                 // tip of the pin, in coordinates of the board
  const row = n % 2 ? -.1 : .1, col = Math.ceil(n / 2) - 3, c = onBoard(XDATA.px, XDATA.py);
  return new Vector3(c.x + col * .2, c.y + .12, XDATA.z + row);
}
function createXdata() {
  const g = new Group(), c = onBoard(XDATA.px, XDATA.py), len = .62;
  const wall = (w, d, x, z) => g.add(box(w, len, d, M.cream, c.x + x, c.y + len / 2, XDATA.z + z));
  wall(1.36, .07, 0, .265);                                        // next to the board
  wall(.47, .07, -.445, -.265); wall(.47, .07, .445, -.265);       // the cut-out is between these
  wall(.07, .6, -.645, 0); wall(.07, .6, .645, 0);
  g.add(box(1.36, .12, .6, M.cream, c.x, c.y + len - .06, XDATA.z));
  for (let n = 1; n <= 10; n++) {
    const p = pinPosition(n);
    g.add(box(.055, .5, .055, M.gold, p.x, p.y + .25, p.z), box(.05, .35, .05, M.steel, p.x, p.y + .72, p.z));
  }
  g.name = 'xdata';
  return g;
}

// ── RPM411 pressure module ─────────────────────────────────────────────────────────────────────
// Lies across the board, plugged into its back. The side with the pressure sensor faces away from
// the board (+z here), the label and the connector towards it. Pixels are those of the photos when
// they are 1500 wide; the module is 34.8 mm long.
const RPM_CHIPS = [[198, 185, 322, 306, .11], [453, 177, 537, 231, .11], [576, 180, 660, 232, .11], [903, 177, 990, 231, .11], [356, 364, 440, 418, .11], [155, 381, 191, 447, .1], [206, 510, 271, 635, .13]];
const RPM_SMALL = [[135, 77, 193, 110], [357, 104, 384, 158], [357, 173, 384, 230], [408, 158, 433, 216], [145, 180, 171, 235], [145, 249, 171, 305], [371, 257, 431, 284], [371, 294, 431, 322],
  [487, 272, 545, 301], [601, 275, 659, 304], [916, 274, 975, 303], [795, 175, 821, 238], [463, 355, 490, 413], [272, 386, 330, 413], [307, 429, 334, 490], [70, 470, 110, 568, .12], [124, 487, 150, 554],
  [365, 542, 406, 640, .12], [321, 534, 347, 598], [422, 541, 449, 603], [257, 651, 316, 680], [409, 710, 470, 739], [952, 664, 978, 726], [1027, 664, 1054, 726]];
const RPM_BELOW = [[1092, 66, 1130, 143, .12], [1145, 94, 1169, 155], [1143, 234, 1166, 295], [1415, 484, 1440, 547], [1295, 590, 1360, 615], [1370, 590, 1424, 615], [1333, 628, 1425, 677, .12], [99, 38, 135, 140, .1], [53, 64, 78, 120]];
export function createRpm411() {
  const g = new Group(), K = 431, W = 1500 / K, H = 770 / K, X = px => (px - 750) / K, Y = py => (385 - py) / K;
  const top = new MeshStandardMaterial({ roughness: .5 }), can = new MeshStandardMaterial({ roughness: .3, metalness: .95 }), bottom = new MeshStandardMaterial({ roughness: .5 });
  photo('rpm411-top.webp').then(t => { for (const m of [top, can]) { m.map = t; m.needsUpdate = true; } });
  photo('rpm411-bottom.webp').then(t => { bottom.map = t; bottom.needsUpdate = true; });
  const uv = geo => {                                                    // the photo, seen from straight above
    const p = geo.attributes.position, a = geo.attributes.uv;
    for (let i = 0; i < p.count; i++) a.setXY(i, .5 + p.getX(i) / W, .5 + p.getY(i) / H);
    return geo;
  };
  const cut = .15, s = new Shape([[-W / 2, -H / 2], [W / 2 - cut, -H / 2], [W / 2, -H / 2 + cut], [W / 2, H / 2], [-W / 2, H / 2]].map(p => new Vector2(...p)));
  for (const [px, py] of [[73, 259], [1327, 719]]) { const hole = new Path(); hole.absarc(X(px), Y(py), .078, 0, Math.PI * 2, true); s.holes.push(hole); }
  const below = new Group();                                             // what is on the side of the label
  below.rotation.x = Math.PI;
  g.add(mesh(new ExtrudeGeometry(s, { depth: .1, bevelEnabled: false }), M.board, 0, 0, -.05), mesh(uv(new ShapeGeometry(s)), top, 0, 0, .051), below);
  const under = new ShapeGeometry(new Shape(s.getPoints().map(p => new Vector2(p.x, -p.y))));
  below.add(mesh(uv(under), bottom, 0, 0, .051));
  const block = (where, face, [l, t, r, b, h = .07], sides) => {
    const w = (r - l) / K, d = (b - t) / K, x = (X(l) + X(r)) / 2, y = (Y(t) + Y(b)) / 2;
    where.add(box(w, d, h, sides, x, y, .05 + h / 2), mesh(uv(new PlaneGeometry(w, d).translate(x, y, 0)), face, 0, 0, .051 + h));
  };
  RPM_CHIPS.forEach(c => block(g, top, c, M.chip));
  RPM_SMALL.forEach(c => block(g, top, c, M.steel));
  RPM_BELOW.forEach(c => block(below, bottom, c, M.steel));

  // the sensor: a metal can on a plate of white ceramic
  block(g, top, [1019, 231, 1414, 627, .1], M.ceramic);
  const [sx, sy] = [X(1216), Y(430)];
  const dome = new LatheGeometry([[.455, 0], [.455, .035], [.44, .05], [.42, .052], [.413, .07], [.413, .22], [.402, .262], [.375, .29], [.34, .3], [0, .3]].map(p => new Vector2(...p)), 72).rotateX(Math.PI / 2).translate(sx, sy, 0);
  g.add(mesh(uv(dome), can, 0, 0, .15));
  // the 15 pF reference in the case of a crystal, held down by two brackets
  const lying = (l, t, r, b, h, round) => mesh(uv(new RoundedBoxGeometry((r - l) / K, (b - t) / K, h, 6, round).translate((X(l) + X(r)) / 2, (Y(t) + Y(b)) / 2, 0)), can, 0, 0, .06 + h / 2);
  g.add(lying(676, 350, 915, 658, .32, .115), lying(662, 338, 684, 664, .345, .02));
  for (const [t, b] of [[341, 350], [658, 667]]) g.add(box(188 / K, (b - t) / K, .19, M.steel, X(812), (Y(t) + Y(b)) / 2, .145));
  for (const py of [422, 583]) g.add(tube([[X(548), Y(py), .075], [X(600), Y(py), .08], [X(630), Y(py), .15], [X(668), Y(py), .17]], .021, M.gold, 16));

  // under it: a screening can with the label, and the connector
  const shield = box(901 / K, 739 / K, .2, M.silver, X(596), Y(376), .15, .02);
  const label = drawn(724, 584, (c, w, h) => {
    c.fillStyle = '#f1f1ee'; c.beginPath(); c.roundRect(0, 0, w, h, 14); c.fill();
    c.translate(w, 0); c.rotate(Math.PI / 2); c.fillStyle = '#16181a';                     // printed across
    const text = (str, x, y, size) => { c.font = `700 ${size}px Inter, sans-serif`; c.fillText(str, x, y); };
    text('RPM411', 88, 122, 96); text('Serial no.', 116, 548, 72); text('X1234567', 88, 650, 84);
    let seed = 29; const n = 18, cell = 13.2;
    for (let j = 0; j < n; j++) for (let i = 0; i < n; i++) {
      seed = seed * 16807 % 2147483647;
      if (i === 0 || j === n - 1 || (i === n - 1 ? j % 2 : j === 0 ? i % 2 === 0 : seed % 100 < 50)) c.fillRect(170 + i * cell, 195 + j * cell, cell + .5, cell + .5);
    }
  });
  below.add(shield, mesh(new PlaneGeometry(901 / K, 727 / K), new MeshStandardMaterial({ map: label, transparent: true, roughness: .42 }), X(595), Y(369), .252));
  block(below, bottom, [1203, 249, 1373, 527, .1], M.black); block(below, bottom, [1240, 262, 1340, 518, .15], M.black);
  return g;
}

// ── Batteries ──────────────────────────────────────────────────────────────────────────────────
// Two lithium AA cells in a frame of clear plastic, clipped to the front of the board.
export function createBattery() {
  const g = new Group(), label = drawn(1536, 1536, (c, w, h) => {
    const base = c.createLinearGradient(0, 0, 0, h);
    base.addColorStop(0, '#dfe2e6'); base.addColorStop(.5, '#cfd3d8'); base.addColorStop(1, '#d9dce0');
    c.fillStyle = base; c.fillRect(0, 0, w, h);
    const along = (u, paint) => { c.save(); c.translate(u * w, h); c.rotate(-Math.PI / 2); paint(); c.restore(); };   // x from - to +, y around
    along(.25, () => {
      const wave = (color, d) => {
        c.fillStyle = color; c.beginPath(); c.moveTo(330 - d * 3, 214); c.bezierCurveTo(640, 250 + d, 1010, 210 + d, 1540, 300 + d); c.lineTo(1540, -150 - d);
        c.bezierCurveTo(1440, -30 - d, 1330, 118 - d, 1060, 158 - d); c.bezierCurveTo(820, 196 - d, 560, 196 - d, 330 - d * 3, 214); c.fill();
      };
      wave('#f4f6f8', 14); wave('#5f8fd0', 7); wave('#1d3f8f', 0);
      c.font = 'italic 800 268px Inter, sans-serif'; c.letterSpacing = '-9px'; c.textBaseline = 'alphabetic'; c.lineJoin = 'round';
      c.strokeStyle = '#f7f8f9'; c.lineWidth = 26; c.strokeText('Energizer', 110, 92); c.fillStyle = '#121519'; c.fillText('Energizer', 110, 92);
      c.letterSpacing = '4px'; c.font = 'italic 700 62px Inter, sans-serif'; c.fillStyle = '#1d3f8f'; c.fillText('ULTIMATE', 120, -176); c.fillStyle = '#4d545d'; c.fillText('LITHIUM', 470, -176);
      c.letterSpacing = '0px'; c.fillStyle = '#121519'; c.font = '700 74px Inter, sans-serif'; c.fillText('+', 1440, -180); c.fillText('–', 34, 180);
    });
    along(.75, () => {
      c.fillStyle = '#23272d'; c.font = '800 128px Inter, sans-serif'; c.fillText('AA', 120, -50); c.font = '700 58px Inter, sans-serif'; c.fillText('FR6  1.5 V', 340, -50);
      c.fillStyle = 'rgba(35,39,45,.55)';
      [[120, 980], [120, 1100], [120, 860], [120, 1040], [120, 620]].forEach(([x, end], i) => { let seed = i * 77 + 9; for (let q = x; q < end;) { seed = seed * 16807 % 2147483647; const len = 26 + seed % 74; c.fillRect(q, 6 + i * 36, len, 13); q += len + 14; } });
    });
  });
  const wrap = new MeshStandardMaterial({ map: label, roughness: .27, metalness: .8 }), end = (points, material) => mesh(new LatheGeometry(points.map(p => new Vector2(...p)), 56), material);
  g.add(mesh(new CylinderGeometry(.722, .722, 4.36, 56, 1, true), wrap, 0, -.2, 0));
  g.add(end([[.722, 1.98], [.722, 2.0], [.68, 2.05], [.672, 2.1], [.68, 2.15], [.718, 2.2], [.722, 2.3], [.7, 2.36], [.64, 2.385], [.42, 2.385], [.4, 2.4], [.28, 2.4], [.275, 2.5], [.25, 2.525], [0, 2.525]], M.cell));
  g.add(end([[0, -2.5], [.5, -2.5], [.56, -2.47], [.64, -2.47], [.7, -2.44], [.722, -2.38]], M.cell));
  return g;
}

// A strip of sheet metal along points [y, z], width across x
function spring(points, width, material, thick = .035) {
  const line = new CatmullRomCurve3(points.map(([y, z]) => new Vector3(y, z, 0)), false, 'centripetal').getPoints(60), out = [], back = [];
  line.forEach((p, i) => {
    const d = line[Math.min(i + 1, 60)].clone().sub(line[Math.max(i - 1, 0)]).normalize().multiplyScalar(thick / 2);
    out.push(new Vector2(p.x - d.y, p.y + d.x)); back.unshift(new Vector2(p.x + d.y, p.y - d.x));
  });
  const m = mesh(new ExtrudeGeometry(new Shape([...out, ...back]), { depth: width, bevelEnabled: false }).translate(0, 0, -width / 2), material);
  m.rotation.set(Math.PI / 2, Math.PI / 2, 0);                          // [y, z, width] to y, z, x
  return m;
}

export function createHolder() {
  const g = new Group(), cells = new Group();
  [[.75, 0], [-.75, Math.PI]].forEach(([x, turn]) => {
    const cell = createBattery();
    cell.position.set(x, .09, .92); cell.rotation.set(0, turn ? 1.45 : -1.45, turn);
    cells.add(cell);
    const pad = spring([[3.22, .062], [3.22, .95], [3.16, 1.24], [2.98, 1.32], [2.8, 1.22], [2.72, .98], [2.63, .82], [2.7, .62]], .56, M.gold);
    const clamp = spring([[-2.72, .5], [-2.56, .74], [-2.5, .95], [-2.62, 1.2], [-2.78, 1.32], [-2.95, 1.26], [-3.06, 1.05], [-3.08, .5]], .56, M.steel);
    pad.position.x = clamp.position.x = x;
    g.add(pad, clamp);
  });
  g.add(box(2.06, .035, .62, M.steel, 0, -3.09, .62));                  // joins the two cells
  g.add(cells);
  g.userData.cells = cells;
  loadParts().then(parts => { const frame = mesh(parts.holder, clear(), 0, 0, 0); frame.renderOrder = 2; frame.name = 'frame'; g.add(frame); }, () => {});
  return g;
}

// ── Enclosure ──────────────────────────────────────────────────────────────────────────────────
// The foam halves, the plastic clips and the stick of the unwinder come from sonde.bin. They were
// measured on photographs of a sonde. Every vertex also carries how much of the sky it can see.
// The file packs well: it holds differences to the vertex before, bytes of one kind next to each other.
const parcels = {};
export function loadParts(file = 'sonde.bin') {
  return parcels[file] ??= fetch(MODELS + file).then(r => { if (!r.ok) throw new Error(`${file}: ${r.status}`); return r.arrayBuffer(); }).then(buffer => {
    const b = new Uint8Array(buffer), n = new DataView(buffer).getUint32(0, true), parts = {};
    let at = 4 + n;
    for (const { name, v, t, min, size } of JSON.parse(new TextDecoder().decode(b.subarray(4, at)))) {
      const p = new Float32Array(v * 3), nr = new Float32Array(v * 3), shade = new Float32Array(v), index = new Uint16Array(t * 3), g = parts[name] = new BufferGeometry();
      for (let k = 0; k < 3; k++, at += v * 2) for (let i = 0, x = 0; i < v; i++) { x = x + b[at + i] + (b[at + v + i] << 8) & 65535; p[i * 3 + k] = min[k] + x / 65535 * size; }
      for (let k = 0; k < 3; k++, at += v) for (let i = 0, x = 0; i < v; i++) { x = x + b[at + i] << 24 >> 24; nr[i * 3 + k] = x / 127; }
      for (let i = 0; i < v; i++) shade[i] = b[at + i] / 255;
      at += v;
      for (let i = 0, next = 0; i < t * 3; i++) { const back = b[at + i] + (b[at + t * 3 + i] << 8); index[i] = next - back; if (!back) next++; }
      at += t * 6;
      g.setAttribute('position', new BufferAttribute(p, 3)); g.setAttribute('normal', new BufferAttribute(nr, 3)); g.setAttribute('shade', new BufferAttribute(shade, 1));
      g.setIndex(new BufferAttribute(index, 1));
    }
    return parts;
  });
}

// White parts in the shade of others. Foam also gets its skin: flat cells with thin seams, projected
// from three sides, depth tells how clearly they show. marks: a picture of what the mould presses into
// the inside of a part, seen along z, see mould(). even: white all around, without shadows; the light only
// models the form a little, and the grain of the foam stays.
export function shaded(material, skin, marks = null, depth = .3, even = false) {
  material.userData.even = even;
  material.onBeforeCompile = s => {
    if (skin) s.uniforms.skin = { value: skin };
    if (marks) s.uniforms.marks = { value: marks };
    s.vertexShader = s.vertexShader.replace('#include <common>', '#include <common>\nattribute float shade; varying float vShade; varying vec3 vAt, vOut;')
      .replace('#include <begin_vertex>', '#include <begin_vertex>\nvShade = shade; vAt = position; vOut = normal;');
    const put = (chunk, code) => { s.fragmentShader = s.fragmentShader.replace(`#include <${chunk}>`, `#include <${chunk}>\n${code}`); };
    s.fragmentShader = s.fragmentShader.replace('#include <common>', `#include <common>\nvarying float vShade; varying vec3 vAt, vOut;${skin || marks ? ' uniform sampler2D skin, marks; uniform mat3 normalMatrix;' : ''}`);
    if (skin) {
      put('map_fragment', `vec3 side = pow(abs(normalize(vOut)), vec3(8.)); side /= side.x + side.y + side.z;
        vec3 sx = texture2D(skin, vAt.zy / 2.3).xyz, sy = texture2D(skin, vAt.xz / 2.3).xyz, sz = texture2D(skin, vAt.xy / 2.3).xyz;
        vec3 tilt = vec3(0., sx.y - .5, sx.x - .5) * side.x + vec3(sy.x - .5, 0., sy.y - .5) * side.y + vec3(sz.xy - .5, 0.) * side.z;
        float cell = sx.z * side.x + sy.z * side.y + sz.z * side.z;
        cell = mix(1., cell, ${depth.toFixed(2)}); diffuseColor.rgb *= mix(vec3(.86, .88, .905), vec3(1.), cell);`);
      put('normal_fragment_maps', 'normal = normalize(normal + normalMatrix * tilt * ' + (.62 * depth).toFixed(3) + ');');
    }
    if (marks) put('normal_fragment_maps', `if (vOut.z * ${marks.userData.front ? '-1.' : '1.'} > .8) {
        vec2 px = vec2(1. / 512., 1. / 1280.), at = vec2(vAt.x / 5.952 + .5, (vAt.y + 7.313) / 15.28);
        float a = texture2D(marks, at + vec2(px.x, 0.)).r - texture2D(marks, at - vec2(px.x, 0.)).r, b = texture2D(marks, at + vec2(0., px.y)).r - texture2D(marks, at - vec2(0., px.y)).r;
        normal = normalize(normal + normalMatrix * vec3(a, b, 0.) * ${marks.userData.front ? '-.6' : '.6'});
      }`);
    // light bounces between white walls, so the corners stay brighter than their view of the sky
    put('aomap_fragment', `float bounced = max(vShade, ((vShade * 1.504 - 3.674) * vShade + 3.17) * vShade);
      ${even ? `vec3 sunny = vec3(0.), around = vec3(0.);
      #if NUM_DIR_LIGHTS > 0
        sunny = mix(vec3(dot(directionalLights[0].color, vec3(.2126, .7152, .0722))), directionalLights[0].color, .35) * mix(.78, 1., .5 + .5 * dot(normal, directionalLights[0].direction));
        ${skin ? 'sunny *= 1. + dot(normalMatrix * tilt, directionalLights[0].direction) * ' + (1.2 * depth).toFixed(3) + ';' : ''}
      #endif
      #ifdef USE_ENVMAP
        around = mix(getIBLIrradiance(normal), getIBLIrradiance(-normal), .38);
      #endif
      reflectedLight.directDiffuse = vec3(0.); reflectedLight.directSpecular *= .4; reflectedLight.indirectSpecular *= .5 * vShade;
      reflectedLight.indirectDiffuse = diffuseColor.rgb * RECIPROCAL_PI * (sunny + around) * mix(.8, 1., bounced) * mix(.61, .69, smoothstep(.1, .95, dot(normal, normalize(vViewPosition))));` : `
      reflectedLight.indirectDiffuse *= bounced; reflectedLight.indirectSpecular *= vShade; reflectedLight.directDiffuse *= mix(.35, 1., bounced);`}`);
  };
  material.customProgramCacheKey = () => `shaded${even ? 'even' : ''}${skin ? 'foam' + depth : ''}${marks ? 'marks' + marks.userData.front : ''}`;
  return material;
}
// Clear plastic: hardly there from the front, brighter towards the edges, with its reflections on top
export function clear(color = 0xe9f0f4, face = .13, edge = .72) {
  const m = new MeshPhysicalMaterial({ color, roughness: .14, transparent: true, depthWrite: false, side: DoubleSide });
  m.onBeforeCompile = s => {
    s.vertexShader = s.vertexShader.replace('#include <common>', '#include <common>\nattribute float shade; varying float vShade;').replace('#include <begin_vertex>', '#include <begin_vertex>\nvShade = shade;');
    s.fragmentShader = s.fragmentShader.replace('#include <common>', '#include <common>\nvarying float vShade;').replace('#include <opaque_fragment>', `
      vec3 shine = (reflectedLight.directSpecular + reflectedLight.indirectSpecular) * mix(.35, 1., vShade);
      float body = mix(${face.toFixed(3)}, ${edge.toFixed(3)}, pow(1. - abs(dot(normal, normalize(vViewPosition))), 2.4)), glint = clamp(max(shine.r, max(shine.g, shine.b)), 0., 1.);
      diffuseColor.a *= clamp(body + glint, 0., 1.);
      outgoingLight = ((reflectedLight.directDiffuse + reflectedLight.indirectDiffuse) * body + shine) / max(body + glint, .001);
      #include <opaque_fragment>`);
  };
  m.customProgramCacheKey = () => `clear${face}${edge}`;
  return m;
}
let whites, skin_;
export function foamSkin() {
  if (!skin_) { skin_ = loader.load(MODELS + 'foam.webp'); skin_.wrapS = skin_.wrapT = RepeatWrapping; skin_.anisotropy = 8; }
  return skin_;
}
export function whiteMaterials() {
  if (whites) return whites;
  const skin = foamSkin();
  const front = mould(true), back = mould(false);
  return whites = { front: shaded(plain(0xf6f6f4, .9), skin, front, .42, true), back: shaded(plain(0xf6f6f4, .9), skin, back, .42, true), clip: shaded(plain(0xefefec, .42), null, null, 0, true) };
}

// What the mould leaves inside the foam: a clock with the date and the signs of recycling. 8 px per mm, x to the right from the front.
function mould(front) {
  const map = drawn(512, 1280, (g, w, h) => {
    g.fillStyle = '#000'; g.fillRect(0, 0, w, h); g.setTransform(8, 0, 0, -8, w / 2, h - 12); g.lineCap = g.lineJoin = 'round';
    const flip = front ? -1 : 1, ink = v => { g.fillStyle = g.strokeStyle = `rgb(${v},${v},${v})`; };
    const ring = (x, y, r) => { ink(150); g.lineWidth = .5; g.beginPath(); g.arc(x, y, r, 0, 7); g.stroke(); };
    const text = (str, x, y, size, turn = 0, mirrored = flip) => { ink(190); g.save(); g.translate(x, y); g.scale(mirrored, 1); g.rotate(turn); g.scale(1, -1); g.font = `600 ${size}px Inter, sans-serif`; g.textAlign = 'center'; g.textBaseline = 'middle'; g.fillText(str, 0, 0); g.restore(); };
    // three arrows that follow each other, with a number inside
    const cycle = (x, y, r, sign) => {
      ink(190); g.lineWidth = r * .16;
      for (let k = 0; k < 3; k++) { const a = Math.PI / 2 + k * Math.PI * 2 / 3, b = a - Math.PI * 2 / 3, p = t => [x + r * (Math.cos(a) * (1 - t) + Math.cos(b) * t), y + r * (Math.sin(a) * (1 - t) + Math.sin(b) * t)]; g.beginPath(); g.moveTo(...p(.12)); g.lineTo(...p(.72)); g.stroke();
        const [ex, ey] = p(.9), [mx, my] = p(.68), nx = -(ey - my) * .8, ny = (ex - mx) * .8; g.beginPath(); g.moveTo(ex, ey); g.lineTo(mx + nx, my + ny); g.lineTo(mx - nx, my - ny); g.closePath(); g.fill(); }
      text(sign, x, y - r * .06, r * .8);
    };
    const clock = (x, y, r) => { ring(x, y, r); ring(x, y, r * .52); for (let k = 1; k <= 12; k++) { const a = Math.PI / 2 - k * Math.PI / 6 * flip; text(String(k), x + Math.cos(a) * r * .77, y + Math.sin(a) * r * .77, r * .27, a - Math.PI / 2, 1); } ink(190); g.lineWidth = .7; g.beginPath(); g.moveTo(x, y - r * .4); g.lineTo(x, y + r * .4); g.stroke(); };
    if (front) { cycle(11, 127.6, 5.4, '6'); text('PS-E', 11, 120, 3.6); clock(-4, 75.5, 8.6); }
    else { cycle(1.8, 117.3, 5.4, '6'); text('PS-E', 1.8, 109.7, 3.6); clock(1.5, 60.5, 9.6); }
  });
  map.colorSpace = ''; map.userData.front = front;
  return map;
}

// Height of the curved front over the seam, in mm, for y in mm from the lower end
const FRONT_ARC = [.1168, -.7824, -.6394, -7.407, -4.8419, 26.5223];
const arcAt = y => FRONT_ARC.reduce((sum, c) => sum * ((y - 90) / 60) + c, 0);
// mm on the photographs of the body to cm in the scene. The case was measured on pictures scaled by its length; next to
// the board, whose size is known from its connectors, it turned out a little smaller.
const bodyPoint = (x, y, z = 0) => new Vector3(x * .093, y * .0955 - 7.17, z * .0955 - .1306);

// For a sticker: the whole sky over every point of it
const unshaded = geo => geo.setAttribute('shade', new BufferAttribute(new Float32Array(geo.attributes.position.count).fill(1), 1));

// The sticker with the lamps and the serial number, in mm: k is px per mm. It is white like the foam, goes around
// the lower clip and has a hole over the two LEDs of the board. Everything stands on one grid: the same margin
// left and right, the words under the type, the signs of the lamps under the first word.
function printedLabel(serial, type) {
  const [x0, y0, x1, y1, k] = [-28.2, 9.1, 28.2, 28.6, 24], s = new Shape(), r = 1.4, hole = new Path(), margin = 3, words = -.9, first = -13.4;
  const at = (x, y) => [(x - x0) * k, (y1 - y) * k];
  s.moveTo(x0 + r, y0); [[-9.95, y0], [-11.2, 11.4], [-11.2, 16.3], [12.2, 16.3], [12.2, 11.6], [10.05, y0], [x1 - r, y0]].forEach(p => s.lineTo(...p));
  s.absarc(x1 - r, y0 + r, r, -Math.PI / 2, 0); s.lineTo(x1, y1 - r); s.absarc(x1 - r, y1 - r, r, 0, Math.PI / 2);
  s.lineTo(x0 + r, y1); s.absarc(x0 + r, y1 - r, r, Math.PI / 2, Math.PI); s.lineTo(x0, y0 + r); s.absarc(x0 + r, y0 + r, r, Math.PI, Math.PI * 1.5);
  hole.absellipse(-17.8, 21.8, 2.3, 2.8, 0, Math.PI * 2, true); s.holes.push(hole);
  const geo = new ShapeGeometry(s, 16), p = geo.attributes.position, uv = geo.attributes.uv;
  for (let i = 0; i < p.count; i++) {
    const x = p.getX(i), y = p.getY(i), v = bodyPoint(x, y, 6.6);
    uv.setXY(i, (x - x0) / (x1 - x0), (y - y0) / (y1 - y0)); p.setXYZ(i, v.x, v.y, v.z);
  }
  const map = drawn(Math.round((x1 - x0) * k), Math.round((y1 - y0) * k), (g, w, h) => {
    g.fillStyle = '#f6f6f4'; g.fillRect(0, 0, w, h);
    const text = (str, x, y, size, weight = 400, align = 'left') => { g.fillStyle = '#26292d'; g.textAlign = align; g.font = `${weight} ${size * k}px Inter, sans-serif`; g.fillText(str, ...at(x, y)); };
    text('Radiosonde', first, 25.9, 2.05, 500); text(type, words, 25.9, 2.05, 700);
    [['Wait…', 22.8, '#4fae2b', 1], ['OK', 20.3, '#4fae2b', 0], ['Error', 17.8, '#e0344b', 1]].forEach(([str, y, color, blinks]) => {
      const [x, py] = at(first + .85, y + .68);
      g.fillStyle = g.strokeStyle = color; g.lineWidth = .26 * k;
      g.beginPath(); g.arc(x, py, .8 * k, 0, 7); g.fill();
      if (blinks) for (let i = 0; i < 12; i++) { const a = i * Math.PI / 6; g.beginPath(); g.moveTo(x + Math.cos(a) * 1.12 * k, py + Math.sin(a) * 1.12 * k); g.lineTo(x + Math.cos(a) * 1.45 * k, py + Math.sin(a) * 1.45 * k); g.stroke(); }
      g.lineWidth = .5 * k; g.lineCap = 'round';
      for (const [a, b] of blinks ? [[3.6, 4.6], [5.6, 6.6]] : [[3.6, 6.6]]) { g.beginPath(); g.moveTo(...at(first + a, y + .68)); g.lineTo(...at(first + b, y + .68)); g.stroke(); }
      g.lineCap = 'butt';
      text(str, words, y, 1.95);
    });
    let seed = 11; const cell = .36, [cx, cy] = at(x0 + margin, 11.2);                       // the square code
    g.fillStyle = '#1c1f22';
    for (let j = 0; j < 14; j++) for (let i = 0; i < 14; i++) {
      seed = seed * 16807 % 2147483647;
      if (i === 0 || j === 0 || (i === 13 ? j % 2 === 0 : j === 13 ? i % 2 === 0 : seed % 100 < 48)) g.fillRect(cx + i * cell * k, cy - (j + 1) * cell * k, cell * k + .6, cell * k + .6);
    }
    const [bx, by] = at(18.9, 22.9);                                                             // the button is under this mark
    g.strokeStyle = '#26292d'; g.lineWidth = .2 * k; g.beginPath(); g.arc(bx, by, 3 * k, 0, 7); g.stroke();
    g.lineWidth = .52 * k; g.beginPath(); g.arc(bx, by, 1.62 * k, -Math.PI * .32, Math.PI * 1.32); g.stroke();
    g.beginPath(); g.moveTo(bx, by - 2.1 * k); g.lineTo(bx, by - .3 * k); g.stroke();
    text(serial, 18.9, 16.1, 2.6, 500, 'center');
  });
  return mesh(unshaded(geo), shaded(new MeshPhysicalMaterial({ map, roughness: .5, clearcoat: .15, clearcoatRoughness: .3 }), null, null, 0, true));
}

// Our own sticker, on the curve of the front, where the weather services put theirs
function ownSticker() {
  const [w, y0, y1, x, k] = [45.2, 47, 111, 0, 20], geo = new PlaneGeometry(w, y1 - y0, 1, 36), p = geo.attributes.position, n = geo.attributes.normal;
  for (let i = 0; i < p.count; i++) {
    const y = p.getY(i) + (y0 + y1) / 2, d = (arcAt(y + .5) - arcAt(y - .5)), len = Math.hypot(1, d), v = bodyPoint(p.getX(i) + x, y - .1 * d / len, arcAt(y) + .1 / len);
    p.setXYZ(i, v.x, v.y, v.z); n.setXYZ(i, 0, -d / len, 1 / len);
  }
  const map = drawn(w * k, (y1 - y0) * k, (g, W, H) => {
    g.beginPath(); g.roundRect(0, 0, W, H, 2 * k); g.clip();
    g.fillStyle = '#fbfbf9'; g.fillRect(0, 0, W, H);
    g.strokeStyle = 'rgba(40,50,60,.16)'; g.lineWidth = 3; g.beginPath(); g.roundRect(1, 1, W - 2, H - 2, 2 * k); g.stroke();
    const text = (str, y, size, weight, color = '#17191c', track = 0) => { g.fillStyle = color; g.font = `${weight} ${size * k}px Inter, sans-serif`; g.letterSpacing = `${track * size * k}px`; g.fillText(str, 4 * k, y * k); };
    g.fillStyle = '#ff6b2c'; g.beginPath(); g.arc(6 * k, 7.2 * k, 2 * k, 0, 7); g.fill();
    text('RS41-NFW', 19, 7.4, 700, '#17191c', -.035);
    text('Weather balloon instrument', 25, 2.75, 500); text('flown by a radio amateur.', 28.8, 2.75, 500);
    text('It is not dangerous.', 36.5, 2.75, 700);
    text('Found it? Please keep it', 40.3, 2.75, 500); text('or pass it on.', 44.1, 2.75, 500);
    g.fillStyle = 'rgba(23,25,28,.16)'; g.fillRect(4 * k, 52 * k, (w - 8) * k, 2);
    text('github.com/Nevvman18/rs41-nfw', 57.5, 2.3, 500, '#5b6169');
  });
  return mesh(unshaded(geo), shaded(new MeshStandardMaterial({ map, transparent: true, roughness: .55 }), null, null, 0, true));
}

// ── Sensor boom ────────────────────────────────────────────────────────────────────────────────
// A strip of flexible board under a mirror coating that keeps the light of the sun out. It is drawn
// flat, in mm: u across it, v along it, counted from the top of the body. supple() then bends it.
// [u, v, radius of the corner]; the arms end where the loop of the temperature sensor begins
const FILM = [[-6.2, -39.1, 0], [6.2, -39.1, 0], [6.2, -32.9, .4], [4.75, -31.3, .5], [4.75, 63, 2], [6.05, 70, 3], [6.4, 90, 2], [6.3, 96, .3], [5.6, 96, .2], [5.5, 94.6, .6], [3, 93.4, .6], [3, 80, 1], [-5.6, 80, 1], [-5.6, 93.4, .6], [-7.7, 94.6, .6], [-7.8, 96, .2], [-9, 96, .3], [-9, 76, 2], [-4.75, 63.9, 2], [-4.75, -31.3, .5], [-6.2, -32.9, .4]];
const MIRROR = [[-4.2, -24.6, .2], [4.2, -24.6, .2], [4.2, 62.6, 2], [5.9, 70.4, 3], [6.25, 90, 2], [6.2, 95.8, .3], [5.7, 95.8, .2], [5.65, 94.4, .6], [3.15, 93.2, .6], [3.15, 79.85, 1],
  [-5.75, 79.85, 1], [-5.75, 93.2, .6], [-7.85, 94.4, .6], [-7.9, 95.8, .2], [-8.85, 95.8, .3], [-8.85, 76.2, 2], [-4.2, 63.9, 2]];
function rounded(points) {
  const s = new Shape(), n = points.length;
  points.forEach(([x, y, r], i) => {
    const [ax, ay] = points[(i + n - 1) % n], [bx, by] = points[(i + 1) % n], la = Math.hypot(ax - x, ay - y), lb = Math.hypot(bx - x, by - y), ka = Math.min(r / la, .5), kb = Math.min(r / lb, .5);
    const from = [x + (ax - x) * ka, y + (ay - y) * ka], to = [x + (bx - x) * kb, y + (by - y) * kb];
    if (i) s.lineTo(...from); else s.moveTo(...from);
    if (r) s.quadraticCurveTo(x, y, ...to);
  });
  return s;
}
const flatPart = (points, depth, material) => {
  const shape = rounded(points.map(p => p.map(q => q / 10)));
  shape.holes.push(new Path().absellipse(0, -.25, .1, .12, 0, 2 * Math.PI, true));
  return mesh(finer(new ExtrudeGeometry(shape, { depth, bevelEnabled: false, curveSegments: 6 }), .22), material, 0, 0, -depth / 2);
};

// Cuts triangles in two until none is taller than `most`: only then can a flat part be bent
function finer(geometry, most) {
  const at = geometry.attributes.position, up = geometry.attributes.normal, p = [], n = [];
  const corner = i => [at.getX(i), at.getY(i), at.getZ(i), up.getX(i), up.getY(i), up.getZ(i)], todo = [];
  for (let i = 0; i < at.count; i += 3) todo.push([corner(i), corner(i + 1), corner(i + 2)]);
  while (todo.length) {
    const t = todo.pop(), tall = [0, 1, 2].map(i => Math.abs(t[i][1] - t[(i + 1) % 3][1])), i = tall.indexOf(Math.max(...tall));
    if (tall[i] <= most) { for (const c of t) { p.push(c[0], c[1], c[2]); n.push(c[3], c[4], c[5]); } continue; }
    const a = t[i], b = t[(i + 1) % 3], c = t[(i + 2) % 3], middle = a.map((x, k) => (x + b[k]) / 2);
    todo.push([a, middle, c], [middle, b, c]);
  }
  const g = new BufferGeometry();
  g.setAttribute('position', new BufferAttribute(new Float32Array(p), 3)); g.setAttribute('normal', new BufferAttribute(new Float32Array(n), 3));
  return g;
}

// Foil is never quite flat: slow, shallow waves in what it mirrors
function foil() {
  const m = plain(0xf3f5f8, .24, .8);
  m.onBeforeCompile = s => {
    s.vertexShader = s.vertexShader.replace('#include <common>', '#include <common>\nvarying vec3 vAt;').replace('#include <begin_vertex>', '#include <begin_vertex>\nvAt = position;');
    s.fragmentShader = s.fragmentShader.replace('#include <common>', '#include <common>\nvarying vec3 vAt; uniform mat3 normalMatrix;')
      .replace('#include <normal_fragment_maps>', `#include <normal_fragment_maps>
        normal = normalize(normal + normalMatrix * vec3(.012 * sin(vAt.y * 1.7 + sin(vAt.x * 3.)), .01 * sin(vAt.y * 2.3 + vAt.x), 0.));`);
  };
  return m;
}

export function createBoom(serial = 'X1234567') {
  const g = new Group(), mirror = foil(), film = plain(0xd4dade, .3, 0, { transparent: true, opacity: .5 });
  g.add(flatPart(FILM, .012, film), flatPart(MIRROR, .02, mirror));
  const text = drawn(1024, 128, (c, w, h) => {
    c.fillStyle = 'rgba(38,42,48,.62)'; c.font = '500 84px "IBM Plex Mono", monospace'; c.textAlign = 'center'; c.textBaseline = 'middle';
    c.fillText(serial, w / 2, h / 2 + 4);
  });
  const mark = mesh(new PlaneGeometry(2.6, .325, 12, 1), new MeshStandardMaterial({ map: text, transparent: true, roughness: .5 }), 0, 3.4, .012);
  mark.rotation.z = Math.PI / 2;
  // the humidity sensor: a strip of ceramic with the sensor (dark) and a thermometer, held by two clips; the heater runs along its edge
  const face = drawn(360, 120, (c, w, h) => {
    c.fillStyle = '#d6d9dc'; c.fillRect(0, 0, w, h);
    c.fillStyle = '#c9cdd2'; c.fillRect(66, 16, 104, 78); c.fillStyle = '#3c4557'; c.fillRect(182, 14, 112, 82); c.fillStyle = '#566076'; c.fillRect(190, 22, 96, 66);
    c.fillStyle = '#b98a3c'; for (const y of [18, 48, 78]) { c.fillRect(0, y, 44, 14); c.fillRect(w - 44, y, 44, 14); }
    c.strokeStyle = '#9aa1ab'; c.lineWidth = 3; c.beginPath(); c.moveTo(40, 106); c.lineTo(w - 40, 106); c.moveTo(44, 56); c.lineTo(66, 56); c.moveTo(294, 56); c.lineTo(w - 44, 56); c.stroke();
  });
  const chip = box(.8, .27, .045, M.ceramic, -.13, 9.14, .012), amber = plain(0xb8741d, .28, .1);
  chip.name = 'chip';
  g.add(mark, chip, mesh(new PlaneGeometry(.79, .262), new MeshStandardMaterial({ map: face, roughness: .3, metalness: .15 }), -.13, 9.14, .0355));
  for (const x of [-.52, .26]) g.add(box(.115, .35, .085, amber, x, 9.14, .012, .02));
  // the temperature sensor: a loop of thin wire at the very end, covered with silver like the rails that carry it
  const loop = new CatmullRomCurve3([[-8.4, 94.6], [-8.15, 101], [-7.75, 110], [-7.35, 118.6], [-6.8, 121.1], [-4.8, 121.75], [-1.5, 121.6], [2.4, 121.4], [4.35, 120.75], [4.95, 118.9], [5.2, 112], [5.6, 103], [5.95, 94.6]].map(([u, v]) => new Vector3(u / 10, v / 10, 0)), false, 'centripetal');
  const thick = t => t < .4 ? .056 - .012 * t : t < .5 ? .05 - .2 * (t - .4) : t < .66 ? .029 : .026 + .012 * Math.max(0, t - .8) * 5 + .012 * Math.max(0, 1 - Math.abs(t - .74) / .012);
  const ropeGeo = new TubeGeometry(loop, 160, 1, 12), rp = ropeGeo.attributes.position, c = new Vector3(), v = new Vector3();
  for (let i = 0; i < rp.count; i++) {
    const t = Math.floor(i / 13) / 160;
    loop.getPointAt(t, c); v.fromBufferAttribute(rp, i).sub(c).multiplyScalar(thick(t) * (1 + .035 * Math.sin(t * 37 + 1) + .03 * Math.sin(t * 103)));
    rp.setXYZ(i, c.x + v.x, c.y + v.y, v.z * .72);
  }
  ropeGeo.computeVertexNormals();
  const silver = plain(0xe3e6ea, .2, 1), knob = mesh(new SphereGeometry(.088, 20, 16), silver, -.685, 12.13, 0);
  knob.scale.set(1, 1.35, .62); knob.rotation.z = -.35;
  g.add(mesh(ropeGeo, silver), knob);
  // where the labels of the two sensors point
  for (const [name, u, v] of [['temperature', -.12, 12.15], ['humidity', -.13, 9.14]]) { const o = new Group(); o.name = name; o.position.set(u, v, 0); g.add(o); }
  return g;
}

// The way of the strip through the sonde. s is the height in cm that a point has while it stands straight:
// from the connector on the board it climbs to the rubber seal and leaves between the foam halves. lean is the
// angle at the top of the body, where the lip of the stick bends it, and curl what it gains from there to the end.
export const FLIGHT_BEND = [.64, 0], LOOSE_BEND = [.08, .4];
const TOP = 7.82, unit = x => Math.min(1, Math.max(0, x)), soft = t => t * t * (3 - 2 * t);
function way(lean, curl) {
  const from = 3.83, step = .04, path = [];
  for (let i = 0, y = 4.2, z = DEEP + .17; i < 440; i++) {
    const s = from + i * step, t = unit((s - TOP) / 12.2), climb = .915 * Math.sin(Math.PI * unit((s - 4.15) / 2.2)) ** 2;
    const angle = climb + lean * unit((s - TOP + .47) / .8) + curl * t * (2 - t), c = Math.cos(angle), n = Math.sin(angle);
    path.push([y, z, c, n]);
    y += c * step; z += n * step;
  }
  return s => {
    const q = Math.min(path.length - 1.001, Math.max(0, (s - from) / step)), i = Math.floor(q), a = path[i], b = path[i + 1];
    return a.map((x, k) => x + (b[k] - x) * (q - i));
  };
}

// Puts a flat boom into the sonde and returns the function that bends it
function supple(boom) {
  const parts = [], marks = [];
  for (const o of boom.children) {
    o.position.x -= .88; o.position.y += TOP + .1;
    if (!o.isMesh) { marks.push([o, o.position.clone()]); continue; }
    o.updateMatrix();
    o.geometry = o.geometry.clone().applyMatrix4(o.matrix);
    o.position.set(0, 0, 0); o.quaternion.identity(); o.scale.set(1, 1, 1);
    o.frustumCulled = false;
    const { position, normal } = o.geometry.attributes;
    parts.push({ position, normal, p: position.array.slice(), n: normal.array.slice() });
  }
  let now = '';
  return (lean, curl = 0) => {
    const key = lean.toFixed(3) + curl.toFixed(3);
    if (now === key) return;
    now = key;
    const at = way(lean, curl);
    for (const { position, normal, p, n } of parts) {
      for (let i = 0; i < p.length; i += 3) {
        const [y, z, c, d] = at(p[i + 1]);
        position.array[i + 1] = y - p[i + 2] * d; position.array[i + 2] = z + p[i + 2] * c;
        normal.array[i + 1] = n[i + 1] * c - n[i + 2] * d; normal.array[i + 2] = n[i + 1] * d + n[i + 2] * c;
      }
      position.needsUpdate = normal.needsUpdate = true;
    }
    for (const [o, { x, y: s }] of marks) { const [y, z] = at(s); o.position.set(x, y, z); }
  };
}

// ── The whole sonde ────────────────────────────────────────────────────────────────────────────
// parts: front, plate, back, lowclip, board, holder, rpm411, boom, stick, antenna. explode(0..1) takes it apart.
// ready: a promise, the enclosure arrives over the network.
export const LATCHES = { low: bodyPoint(-3.35, 11.85, 6.4), left: bodyPoint(-18.15, 146, 13.4), right: bodyPoint(.15, 146, 13.4), hinge: [bodyPoint(3.9, 146, 11.5), bodyPoint(-22.6, 146, 11.5)], stick: bodyPoint(-9, 146.4, -22) };
export const STICK_END = bodyPoint(-1, 285, -15.6);       // the eye that holds the string
export function createSonde({ serial = 'X1234567', rpm411 = true, sticker = true } = {}) {
  const g = new Group(), p = g.userData.parts = {}, white = whiteMaterials(), deep = new Group();
  deep.position.z = DEEP; g.add(deep);
  for (const n of ['front', 'back', 'boom', 'stick', 'plate', 'lowclip']) p[n] = new Group();
  p.front.add(printedLabel(serial, rpm411 ? 'RS41-SGP' : 'RS41-SG'));
  if (sticker) p.front.add(ownSticker());
  p.board = createBoard();
  p.holder = createHolder();
  const boom = createBoom(serial);
  p.boom.add(boom);
  g.userData.bend = supple(boom);
  g.userData.bend(...FLIGHT_BEND);
  p.antenna = tube([[-1.61, -5.3, -.12], [-1.62, -5.8, -.06], [-1.61, -6.5, 0], [-1.6, -7.3, .02], [-1.5, -10, .2], [-1.52, -14.5, .5], [-1.4, -20.6, .8]], .042, M.wire, 90);
  if (rpm411) {
    p.rpm411 = new Group();
    const module = createRpm411();
    module.rotation.x = Math.PI;                          // plugged into the connector in the middle of the back
    module.position.set(.005, 1.198, -.43);
    p.rpm411.add(module);
    p.rpm411.userData.module = module;
  }
  for (const [name, o] of Object.entries(p)) { o.name = name; (['board', 'holder', 'rpm411', 'antenna'].includes(name) ? deep : g).add(o); }
  g.userData.ready = loadParts().then(parts => {
    const add = (where, name, material) => { const m = mesh(parts[name], material); m.name = `${name} part`; m.castShadow = m.receiveShadow = true; where.add(m); };
    add(p.front, 'front', white.front); add(p.front, 'lowplate', white.clip); add(p.front, 'sealfront', M.rubber); add(p.plate, 'plate', white.clip);
    add(p.back, 'back', white.back); add(p.back, 'seal', M.rubber); add(p.back, 'bracket', white.clip); add(p.lowclip, 'lowclip', white.clip); add(p.stick, 'stick', white.clip);
  });
  g.userData.explode = t => {
    const e = t * t * (3 - 2 * t);
    p.front.position.z = p.plate.position.z = 7.5 * e; p.holder.position.z = 3.4 * e; p.back.position.z = p.lowclip.position.z = -6 * e;
    if (p.rpm411) p.rpm411.position.z = -2.6 * e;
  };
  return g;
}

// ── In the air ─────────────────────────────────────────────────────────────────────────────────
export function createBalloon(radius = 60) {
  const g = new Group(), profile = [];
  for (let i = 0; i <= 48; i++) {                       // round on top, drawn out towards the neck
    const a = i / 48 * Math.PI, y = Math.cos(a), r = Math.sin(a) * (y < 0 ? 1 - .10 * y * y : 1);
    profile.push(new Vector2(Math.max(.012, r * (y < -.8 ? 1 + (y + .8) * .9 : 1)), y < 0 ? y * 1.16 : y));
  }
  const skin = new MeshPhysicalMaterial({ color: 0xf6f3ec, roughness: .42, transparent: true, opacity: .93, sheen: .6, sheenRoughness: .4, sheenColor: new Color(0xffffff), side: DoubleSide });
  const ball = mesh(new LatheGeometry(profile.reverse(), 72), skin);
  ball.scale.setScalar(radius);
  g.add(ball, mesh(new CylinderGeometry(radius * .012, radius * .02, radius * .12, 12), skin, 0, -radius * 1.2, 0));
  return g;
}

// Its middle is at 0; the lines meet 1.5 radii below, and a cord goes on down from there
export function createParachute(radius = 30, cord = 6) {
  const g = new Group(), orange = plain(0xff5a1f, .7, 0, { side: DoubleSide }), white = plain(0xf7f4ee, .7, 0, { side: DoubleSide });
  const gores = 12, across = 10, down = 16, edge = Math.PI * .47;
  // the air blows every gore out between its two seams, most of all at the edge
  const at = (i, u, v) => {
    const bulge = Math.sin(Math.PI * u), t = v * (edge - .10 * bulge), a = (i + u) * 2 * Math.PI / gores, r = radius * Math.sin(t) * (1 + .075 * bulge * v);
    return [Math.sin(a) * r, radius * (.80 * Math.cos(t) - .04), Math.cos(a) * r];
  };
  for (let i = 0; i < gores; i++) {
    const points = [], faces = [], shape = new BufferGeometry();
    for (let y = 0; y <= down; y++) for (let x = 0; x <= across; x++) points.push(...at(i, x / across, .04 + .96 * y / down));
    for (let y = 0; y < down; y++) for (let x = 0; x < across; x++) { const k = y * (across + 1) + x; faces.push(k, k + across + 1, k + 1, k + 1, k + across + 1, k + across + 2); }
    shape.setAttribute('position', new BufferAttribute(new Float32Array(points), 3)); shape.setIndex(faces); shape.computeVertexNormals();
    g.add(mesh(shape, i % 2 ? orange : white));
    const [x, y, z] = at(i, 0, 1);
    g.add(tube([[x, y, z], [x * .52, y - radius * .72, z * .52], [0, -radius * 1.5, 0]], radius * .003, M.string, 12));
  }
  g.add(tube([[0, -radius * 1.5, 0], [0, -radius * 1.5 - cord, 0]], radius * .005, M.string, 2));
  return g;
}

// A satellite, drawn large: it is there to be seen
export function createSatellite() {
  const g = new Group(), panel = plain(0x24418f, .3, .5);
  g.add(box(1.1, 1.1, 1.5, M.gold), box(3.4, .06, 1.2, panel, 2.5), box(3.4, .06, 1.2, panel, -2.5), box(6.4, .05, .08, M.steel));
  g.add(mesh(new CylinderGeometry(.5, .62, .16, 20).rotateX(Math.PI / 2), M.silver, 0, 0, .85));
  return g;
}

// ── Tools on the bench ─────────────────────────────────────────────────────────────────────────
// A body along y from stations [y, x, half the thickness (x), half the width (z), squareness 0..1]
function swept(stations, material, along = 72, around = 32) {
  const at = q => {                                                       // smooth between the stations, without overshooting
    let i = 1; while (i < stations.length - 1 && stations[i][0] < q) i++;
    const a = stations[i - 1], b = stations[i], t = Math.min(1, Math.max(0, (q - a[0]) / (b[0] - a[0]))), n = stations.length;
    const slope = (k, c) => { if (k < 1 || k > n - 2) return 0; const u = (stations[k][c] - stations[k - 1][c]) / (stations[k][0] - stations[k - 1][0]), v = (stations[k + 1][c] - stations[k][c]) / (stations[k + 1][0] - stations[k][0]); return u * v > 0 ? 2 * u * v / (u + v) : 0; };
    const h = b[0] - a[0], t2 = t * t, t3 = t2 * t;
    return [1, 2, 3, 4].map(c => (2 * t3 - 3 * t2 + 1) * a[c] + (t3 - 2 * t2 + t) * h * slope(i - 1, c) + (3 * t2 - 2 * t3) * b[c] + (t3 - t2) * h * slope(i, c));
  };
  const p = [], faces = [], low = stations[0][0], high = stations.at(-1)[0], row = around + 1;
  for (let i = 0; i <= along; i++) {
    const y = low + (high - low) * i / along, [x, t, w, square] = at(y), e = 1 - .72 * square;
    for (let k = 0; k <= around; k++) { const a = k / around * Math.PI * 2, c = Math.cos(a), n = Math.sin(a); p.push(x + t * Math.sign(c) * Math.abs(c) ** e, y, w * Math.sign(n) * Math.abs(n) ** e); }
  }
  for (let i = 0; i < along; i++) for (let k = 0; k < around; k++) { const a = i * row + k; faces.push(a, a + row, a + 1, a + 1, a + row, a + row + 1); }
  for (const [first, flip] of [[0, 0], [along * row, 1]]) for (let k = 1; k < around - 1; k++) faces.push(first, first + k + flip, first + k + 1 - flip);
  const g = new BufferGeometry();
  g.setAttribute('position', new BufferAttribute(new Float32Array(p), 3)); g.setIndex(faces); g.computeVertexNormals();
  return mesh(g, material);
}

// Pointed tweezers. The tips are at the origin, the legs go up along y. grip(0..1) closes them.
export function createTweezers() {
  const g = new Group(), metal = plain(0xd3d7dc, .24, 1), legs = [-1, 1].map(side => {
    const leg = new Group();
    leg.add(swept([[-11, 0, .022, .03, .2], [-9.6, side * .02, .04, .1, .5], [-7.6, side * .1, .055, .27, .8], [-5, side * .17, .06, .42, .9], [-2.4, side * .12, .06, .46, .9], [0, 0, .06, .45, .9]], metal));
    leg.position.set(side * .06, 11, 0);
    g.add(leg);
    return [leg, side];
  });
  g.add(swept([[10.7, 0, .13, .45, .9], [10.95, 0, .14, .46, .9], [12.1, 0, .13, .42, .85], [12.5, 0, .11, .3, .6]], metal, 24));
  g.userData.grip = t => { for (const [leg, side] of legs) leg.rotation.z = side * (.038 - .014 * t); };
  g.userData.grip(0);
  return g;
}

// A small flat screwdriver, its tip at the origin and the handle up along y
export function createDriver() {
  const g = new Group(), metal = plain(0xd3d7dc, .22, 1), dark = plain(0x25282d, .46), ring = plain(0xff6b2c, .42);
  const turned = (points, material, ribs = 0) => {
    const geo = new LatheGeometry(points.map(([r, y]) => new Vector2(r, y)), ribs ? ribs * 8 : 56), p = geo.attributes.position;
    if (ribs) { for (let i = 0; i < p.count; i++) { const x = p.getX(i), z = p.getZ(i), y = p.getY(i), k = 1 + .035 * Math.cos(Math.atan2(z, x) * ribs) * soft(unit((y - 4) / .5)) * soft(unit((8 - y) / .5)); p.setX(i, x * k); p.setZ(i, z * k); } geo.computeVertexNormals(); }
    return mesh(geo, material);
  };
  g.add(swept([[0, 0, .02, .1, 1], [.3, 0, .032, .1, 1], [.75, 0, .075, .098, .5], [1.05, 0, .092, .092, 0], [3.1, 0, .092, .092, 0]], metal, 60));
  const body = []; for (let i = 0; i <= 40; i++) body.push([.31, 3.9 + i * .105]);
  g.add(turned([[0, 2.95], [.13, 2.95], [.16, 3], [.17, 3.1], [.22, 3.45], [.29, 3.75], ...body, [.3, 8.2], [.27, 8.3], [.27, 8.36]], dark, 18));
  g.add(turned([[.27, 8.36], [.29, 8.38], [.3, 8.42], [.3, 8.6], [.29, 8.64], [.26, 8.66]], ring), turned([[.24, 8.66], [.29, 8.68], [.31, 8.74], [.31, 9.02], [.29, 9.12], [.22, 9.17], [0, 9.18]], metal));
  return g;
}

function stickPlug(color) {
  const g = new Group();
  g.add(box(1.2, .45, 1.45, M.steel, 0, 0, 2.75), box(.95, .16, 1.2, plain(0xf5f5f5, .5), 0, .06, 2.95));
  g.add(box(1.8, .85, 4.2, color, 0, 0, 0, .12));
  return g;
}

// pins: [{ name, x, y }] in cm, at the end that faces -z
function headerPins(g, pins, z) {
  g.userData.pins = {};
  for (const { name, x, y } of pins) {
    g.add(box(.06, .06, .8, M.gold, x, y, z - .35));
    g.userData.pins[name] = new Vector3(x, y, z - .75);
  }
  return g;
}

export function createStlink() {
  const shellColor = plain(0x9aa7b5, .32, .85), g = stickPlug(shellColor);
  const label = drawn(512, 220, (c, w, h) => {
    c.clearRect(0, 0, w, h); c.fillStyle = '#10151c'; c.textAlign = 'center'; c.textBaseline = 'middle';
    c.font = '800 88px Inter, sans-serif'; c.fillText('ST-LINK', w / 2, h * .36);
    c.font = '600 44px Inter, sans-serif'; c.fillText('V2', w / 2, h * .74);
  });
  const top = mesh(new PlaneGeometry(1.6, .69), new MeshStandardMaterial({ map: label, transparent: true, roughness: .5 }), 0, .431, .2);
  top.rotation.set(-Math.PI / 2, 0, 0);
  g.add(top, box(1.34, .56, .1, M.black, 0, 0, -2.1));
  // the usual order is printed on the case of each clone and differs between them
  return headerPins(g, [['SWCLK', -.254], ['SWDIO', 0], ['GND', .254], ['3.3V', .508]].map(([name, x]) => ({ name, x: x - .127, y: .127 })), -2.1);
}

export function createUart() {
  const g = new Group(), blue = plain(0x12408c, .5);
  g.add(box(1.75, .16, 3.6, blue, 0, 0, 0, .04), box(1.2, .45, 1.45, M.steel, 0, .2, 2.4), box(.95, .16, 1.2, plain(0xf5f5f5, .5), 0, .26, 2.6),
    box(.75, .16, .75, M.chip, 0, .16, .1), box(1.4, .25, .25, M.black, 0, .2, -1.62));
  const label = drawn(512, 256, (c, w) => {
    c.clearRect(0, 0, w, 256); c.fillStyle = '#eef3fb'; c.textAlign = 'center';
    c.font = '700 54px "IBM Plex Mono", monospace'; ['GND', 'RX', 'TX', '3V3'].forEach((t, i) => c.fillText(t, 64 + i * 128, 70));
    c.font = '700 60px Inter, sans-serif'; c.fillText('USB - UART  3.3 V', w / 2, 190);
  });
  const top = mesh(new PlaneGeometry(1.5, .75), new MeshStandardMaterial({ map: label, transparent: true, roughness: .6 }), 0, .082, -1.02);
  top.rotation.set(-Math.PI / 2, 0, Math.PI);
  g.add(top);
  return headerPins(g, [['GND', .381], ['RX', .127], ['TX', -.127], ['3V3', -.381]].map(([name, x]) => ({ name, x, y: .2 })), -1.62);
}

// ── The receiver for Sounding: antenna, RTL-SDR stick, computer ──────────────────────────────────
export const ELEMENT = 16.4, RADIAL = 17.2;            // cm, a quarter of the wavelength at 435 MHz; the thicker element is 5 % shorter
export function createAntenna() {
  const g = new Group(), rod = (length, radius = .11) => mesh(new CapsuleGeometry(radius, length - 2 * radius, 6, 16), M.silver);
  const element = rod(ELEMENT);
  element.position.y = ELEMENT / 2 + .2;
  g.add(element, box(2.6, .26, 2.6, M.steel, 0, 0, 0, .06), mesh(new CylinderGeometry(.42, .42, .5, 28), plain(0xf7f7f5, .5), 0, .3, 0), mesh(new CylinderGeometry(.78, .78, 1.5, 32), M.silver, 0, -.85, 0));
  for (let i = 0; i < 4; i++) {
    const arm = new Group(), r = rod(RADIAL);
    r.position.y = -RADIAL / 2; arm.add(r);
    arm.rotation.set(0, i * Math.PI / 2 + Math.PI / 4, Math.PI / 4, 'YXZ');
    arm.position.set(1.05 * Math.cos(-arm.rotation.y), -.1, 1.05 * Math.sin(-arm.rotation.y));
    g.add(arm);
  }
  g.add(mesh(new CylinderGeometry(1, 1, 30, 36), plain(0xe6e8ea, .55), 0, -16.4, 0));
  return g;
}

// USB plug towards +z, antenna connector towards -z
export function createReceiver() {
  const g = new Group(), brass = plain(0xd8ae58, .28, .95);
  g.add(box(1.2, .45, 1.9, M.steel, 0, 0, 3.3), box(.95, .16, 1.6, plain(0xf5f5f5, .5), 0, .06, 3.5), box(2.6, 1.25, 5.4, plain(0xb9bfc6, .38, .9), 0, 0, 0, .1));
  for (const z of [-2.72, 2.72]) g.add(box(2.6, 1.25, .1, plain(0x2a2e34, .5, .4), 0, 0, z, .03));
  for (const [r, l, z, sides] of [[.42, .22, -2.86, 6], [.31, .9, -3.3, 28]]) { const c = mesh(new CylinderGeometry(r, r, l, sides), brass, 0, 0, z); c.rotation.x = Math.PI / 2; g.add(c); }
  const label = drawn(512, 220, (c, w, h) => {
    c.clearRect(0, 0, w, h); c.fillStyle = '#1b2027'; c.textAlign = 'center'; c.textBaseline = 'middle';
    c.font = '800 84px Inter, sans-serif'; c.fillText('RTL-SDR', w / 2, h * .36);
    c.font = '600 40px Inter, sans-serif'; c.fillText('RTL2832U', w / 2, h * .74);
  });
  const top = mesh(new PlaneGeometry(3.3, 1.42), new MeshStandardMaterial({ map: label, transparent: true, roughness: .5 }), 0, .631, 0);
  top.rotation.set(-Math.PI / 2, 0, -Math.PI / 2);
  g.add(top);
  return g;
}

// The cable of the antenna, through the given points, with a plug at the end that faces the stick
export function createCoax(points) {
  const g = new Group(), last = new Vector3(...points.at(-1)), plug = mesh(new CylinderGeometry(.42, .42, 1.1, 6), plain(0xd8ae58, .28, .95));
  plug.rotation.z = Math.PI / 2; plug.position.copy(last); plug.position.x += .1;
  g.add(tube(points, .25, M.black, 160), plug);
  return g;
}

export function createLaptop() {
  const g = new Group(), shell = plain(0xaab1ba, .4, .8), dark = plain(0x15181d, .6), lid = new Group();
  g.add(box(31, 1.5, 21, shell, 0, 0, 0, .3), box(26.5, .06, 9.4, dark, 0, .76, -3.2, .02), box(9.5, .1, 5.8, plain(0x959ca6, .45, .6), 0, .75, 6.2, .02), box(.12, .5, 1.36, dark, -15.47, 0, 0));
  for (let row = 0; row < 5; row++) for (let i = 0; i < 14; i++) g.add(box(1.62, .1, 1.5, plain(0x2b3037, .7), (i - 6.5) * 1.86, .82, -7 + row * 1.86, .08));
  // The screen shows the receiver: spectrum on top, one frame per second below
  const screen = drawn(1024, 640, (c, w, h) => {
    const noise = (() => { let x = 7; return () => (x = x * 16807 % 2147483647) / 2147483647; })();
    c.fillStyle = '#0b1017'; c.fillRect(0, 0, w, h);
    c.fillStyle = '#f2f5f9'; c.font = '700 38px Inter, sans-serif'; c.fillText('Sounding Protocol', 44, 66);
    c.fillStyle = '#98a3b3'; c.font = '500 26px Inter, sans-serif'; c.fillText('437.700 MHz', 408, 65);
    c.beginPath();
    for (let x = 0; x <= 936; x += 3) { const y = 214 - 12 * noise() - 104 * Math.exp(-(((x - 468) / 21) ** 4)); x ? c.lineTo(44 + x, y) : c.moveTo(44, y); }
    c.strokeStyle = '#4da3ff'; c.lineWidth = 3; c.stroke();
    for (let y = 244; y < 600; y += 6) for (let x = 0; x < 936; x += 6) {
      const from = Math.abs(x - 465), on = (y - 244) % 60 < 18 && from < 24, v = on ? (from < 16 ? .66 : .3) + .34 * noise() : .16 * noise();
      c.fillStyle = on ? `rgb(${255 * v},${190 * v},${70 * v})` : `rgb(${12 + 60 * v},${22 + 110 * v},${64 + 260 * v})`; c.fillRect(44 + x, y, 6, 6);
    }
  });
  const shown = mesh(new PlaneGeometry(29, 18.1), new MeshBasicMaterial({ map: screen, toneMapped: false }), 0, 9.9, .32);
  shown.castShadow = false;
  lid.add(box(31, 20.4, .6, shell, 0, 10.2, 0, .25), box(30.2, 19.6, .1, dark, 0, 10.1, .26, .04), shown);
  lid.position.set(0, .7, -10.2); lid.rotation.x = -.3;
  g.add(lid);
  return g;
}

// A phone, its screen towards +z. userData.screen(x): 0 = nothing yet, 1 = the message after reading a sonde, 2 = the page of the sonde
const PHONE = [7.2, 14.8, .8];
export function createPhone() {
  const g = new Group(), [W, H, D] = PHONE, R = 1.15;
  const outline = (w, h, r) => { const s = new Shape(), x = w / 2, y = h / 2; s.moveTo(r - x, -y); s.lineTo(x - r, -y); s.absarc(x - r, r - y, r, -Math.PI / 2, 0); s.lineTo(x, y - r); s.absarc(x - r, y - r, r, 0, Math.PI / 2); s.lineTo(r - x, y); s.absarc(r - x, y - r, r, Math.PI / 2, Math.PI); s.lineTo(-x, r - y); s.absarc(r - x, r - y, r, Math.PI, Math.PI * 1.5); return s; };
  const slab = (w, h, d, r, material, z, bevel) => { const m = mesh(new ExtrudeGeometry(outline(w - 2 * bevel, h - 2 * bevel, r - bevel), { depth: d - 2 * bevel, bevelSize: bevel, bevelThickness: bevel, bevelSegments: 5, curveSegments: 20 }), material, 0, 0, z - d / 2 + bevel); g.add(m); return m; };
  slab(W, H, D, R, plain(0x8f959e, .32, .85), 0, .16);
  slab(W - .2, H - .2, .06, R - .1, plain(0x07090c, .12, .2), D / 2, .02);
  slab(W - .3, H - .3, .06, R - .15, plain(0x3a4049, .35, .3), -D / 2, .02);
  slab(3.2, 3.3, .24, .8, plain(0x31363e, .3, .4), -D / 2 - .1, .06).position.add(new Vector3(1.6, 5.3, 0));
  for (const [x, y] of [[.85, 6.05], [.85, 4.55], [2.35, 5.3]]) { const lens = mesh(new CylinderGeometry(.62, .62, .16, 32), plain(0x0d1014, .1, .5), x, y, -D / 2 - .26); lens.rotation.x = Math.PI / 2; g.add(lens); }
  for (const [x, y, h] of [[1, 2.4, 1.7], [-1, 3.2, 1], [-1, 1.8, 1]]) g.add(box(.08, h, .26, M.silver, x * W / 2, y, 0, .03));

  const font = (c, weight, size) => { c.font = `${weight} ${size}px Inter, sans-serif`; };
  const screen = (z, paint) => {
    const w = 780, h = 1644, map = drawn(w, h, c => {
      c.beginPath(); c.roundRect(0, 0, w, h, 108); c.clip(); paint(c, w, h);
      if (z !== 1) { c.fillStyle = '#000'; c.beginPath(); c.roundRect(w / 2 - 105, 28, 210, 58, 29); c.fill(); }
    });
    const m = mesh(new PlaneGeometry(W - .5, H - .5), new MeshBasicMaterial({ map, transparent: true, toneMapped: false }), 0, 0, D / 2 + .045 + z * .004);
    m.renderOrder = z; m.castShadow = false; g.add(m); return m;
  };
  const time = (c, color) => { c.fillStyle = color; font(c, 650, 30); c.textAlign = 'left'; c.fillText('10:24', 86, 68); };
  const card = (c, y, h) => { c.beginPath(); c.roundRect(34, y, 712, h, 34); c.fillStyle = '#fff'; c.fill(); c.strokeStyle = '#d9e0e9'; c.lineWidth = 2; c.stroke(); };
  const home = screen(0, (c, w, h) => {
    const sky = c.createLinearGradient(0, 0, w * .4, h);
    sky.addColorStop(0, '#0d2747'); sky.addColorStop(.55, '#2f74b8'); sky.addColorStop(1, '#a8d0ee');
    c.fillStyle = sky; c.fillRect(0, 0, w, h); time(c, '#fff');
    c.textAlign = 'center'; c.fillStyle = 'rgba(255,255,255,.92)'; font(c, 700, 168); c.fillText('10:24', w / 2, 560);
  });
  const message = screen(1, (c, w) => {
    c.beginPath(); c.roundRect(28, 116, w - 56, 168, 48); c.fillStyle = 'rgba(247,249,252,.96)'; c.fill();
    c.beginPath(); c.roundRect(58, 148, 104, 104, 26); c.fillStyle = '#1462d8'; c.fill();
    c.strokeStyle = '#fff'; c.lineWidth = 7; c.lineCap = 'round';
    for (const [r, x] of [[16, 92], [32, 92], [48, 92]]) { c.beginPath(); c.arc(x, 200, r, -.75, .75); c.stroke(); }
    c.textAlign = 'left'; c.fillStyle = '#10161f'; font(c, 700, 36); c.fillText('Website NFC tag', 190, 190);
    c.fillStyle = '#3b4654'; font(c, 500, 33); c.fillText('Open “nfw.flada.ovh”', 190, 238);
  });
  const page = screen(2, (c, w, h) => {
    c.fillStyle = '#eff3f8'; c.fillRect(0, 0, w, h); c.fillStyle = '#fff'; c.fillRect(0, 0, w, 206); c.fillStyle = '#d9e0e9'; c.fillRect(0, 204, w, 2); time(c, '#10161f');
    c.fillStyle = '#10161f'; font(c, 800, 36); c.fillText('RS41-NFW', 92, 168);
    c.beginPath(); c.arc(52, 146, 14, 0, 7); c.fill(); c.fillStyle = '#ff6b2c'; c.fillRect(47, 168, 10, 12);
    c.fillStyle = '#5a6675'; font(c, 500, 27); c.fillText('X1234567, RS41-NFW v79', 34, 268);
    c.beginPath(); c.arc(64, 328, 30, 0, 7); c.fillStyle = '#dff3e6'; c.fill();
    c.beginPath(); c.moveTo(51, 329); c.lineTo(61, 339); c.lineTo(78, 318); c.strokeStyle = '#12804a'; c.lineWidth = 6; c.lineCap = c.lineJoin = 'round'; c.stroke();
    c.fillStyle = '#10161f'; font(c, 800, 54); c.fillText('Ready for launch', 116, 347);
    card(c, 398, 700); c.fillStyle = '#10161f'; font(c, 700, 31); c.fillText('Position', 68, 452);
    c.save(); c.beginPath(); c.roundRect(68, 476, 644, 380, 24); c.clip(); c.fillStyle = '#e6ecd9'; c.fillRect(68, 476, 644, 380);
    c.fillStyle = '#c9dfb4'; c.beginPath(); c.ellipse(190, 560, 190, 100, .3, 0, 7); c.fill(); c.beginPath(); c.ellipse(640, 830, 210, 120, -.4, 0, 7); c.fill();
    c.strokeStyle = '#9cc9e4'; c.lineWidth = 26; c.beginPath(); c.moveTo(40, 800); c.bezierCurveTo(260, 690, 360, 860, 480, 700); c.bezierCurveTo(560, 600, 640, 640, 740, 520); c.stroke();
    c.lineWidth = 11; for (const color of ['#d5b98c', '#fff']) { c.strokeStyle = color; c.beginPath(); c.moveTo(60, 640); c.lineTo(330, 690); c.lineTo(740, 740); c.moveTo(300, 470); c.lineTo(350, 690); c.lineTo(420, 870); c.stroke(); c.lineWidth = 7; }
    c.restore(); c.beginPath(); c.arc(390, 666, 19, 0, 7); c.fillStyle = '#fff'; c.fill(); c.beginPath(); c.arc(390, 666, 14, 0, 7); c.fillStyle = '#ff6b2c'; c.fill();
    const rows = (y, list) => list.forEach(([name, value], i) => { c.textAlign = 'left'; c.fillStyle = '#5a6675'; font(c, 500, 28); c.fillText(name, 68, y + i * 66); c.textAlign = 'right'; c.fillStyle = '#10161f'; font(c, 650, 28); c.fillText(value, 712, y + i * 66); if (i) { c.fillStyle = '#e2e7ee'; c.fillRect(68, y - 42 + i * 66, 644, 2); } });
    rows(916, [['Altitude (MSL)', '219 m'], ['Satellites used', '14'], ['Coordinates', '50.0614, 19.9366']]);
    card(c, 1126, 500); c.textAlign = 'left'; c.fillStyle = '#10161f'; font(c, 700, 31); c.fillText('Measurements', 68, 1180);
    rows(1246, [['Air temperature', '18.4 °C'], ['Relative humidity', '46 %'], ['Pressure', '991.2 hPa'], ['Battery voltage', '3.02 V'], ['Sensor boom', 'Connected'], ['Pressure sensor', 'RPM411']]);
  });
  g.userData.screen = x => { message.material.opacity = Math.min(1, x); page.material.opacity = Math.max(0, x - 1); home.visible = x < 2; message.visible = x > 0 && x < 2; page.visible = x > 1; };
  g.userData.screen(0);
  return g;
}

// A jumper wire from a to b that leaves both ends along the given directions
export function createJumper(a, dirA, b, dirB, color, sag = 1) {
  const mid = a.clone().add(b).multiplyScalar(.5).add(new Vector3(0, -sag, 0));
  const g = new Group(), mat = plain(color, .45);
  const p1 = a.clone().addScaledVector(dirA, 1.5), p2 = b.clone().addScaledVector(dirB, 1.5);
  const curve = new CatmullRomCurve3([a, a.clone().addScaledVector(dirA, .7), p1, mid, p2, b.clone().addScaledVector(dirB, .7), b], false, 'centripetal');
  const line = mesh(new TubeGeometry(curve, 90, .065, 10), mat);
  const plug = (at, dir) => {
    const m = box(.24, 1.3, .24, M.black);
    m.position.copy(at).addScaledVector(dir, .55);
    m.quaternion.setFromUnitVectors(new Vector3(0, 1, 0), dir.clone().normalize());
    return m;
  };
  g.add(line, plug(a, dirA), plug(b, dirB));
  // draws itself: t from 0 to 1
  g.userData.grow = t => { line.geometry.setDrawRange(0, Math.floor(line.geometry.index.count * t / 60) * 60); g.children[2].visible = t >= .98; };
  return g;
}

export function createRing(color = 0xff6b2c, radius = .5) {
  const m = mesh(new TorusGeometry(radius, radius * .05, 10, 48), new MeshBasicMaterial({ color, toneMapped: false, transparent: true, depthTest: false }));
  m.renderOrder = 10;
  return m;
}
