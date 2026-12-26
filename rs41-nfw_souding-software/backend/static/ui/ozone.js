// The ozone sounding: an electrochemical cell with its pump, the OIF411 interface that reads it and
// the foam box that carries both, with the radiosonde on its side. Shapes come from ozone.bin, are
// measured from photos and load only when the page needs them. Same units and axes as models.js.

import {
  BufferAttribute, CatmullRomCurve3, CylinderGeometry, DoubleSide, Group, LatheGeometry, Matrix4, MeshBasicMaterial, MeshStandardMaterial, PlaneGeometry, Quaternion, RepeatWrapping,
  TubeGeometry, Vector2, Vector3,
} from '../vendor/three/three.js';
import { M, box, clear, drawn, foamSkin, loadParts, mesh, plain, shaded } from './models.js';

// mm on the frame of the ozone sonde (x right, y up from its shelf, z towards the radiosonde) to the scene
const ORIGIN = [-13.2, 116.6, 121.3];
export const at = (x, y, z) => new Vector3((x - ORIGIN[0]) / 10, (y - ORIGIN[1]) / 10, (z - ORIGIN[2]) / 10);
const curve = points => new CatmullRomCurve3(points.map(p => at(...p)), false, 'centripetal');
const ones = geo => geo.setAttribute('shade', new BufferAttribute(new Float32Array(geo.attributes.position.count).fill(1), 1));
const turned = (profile, n = 48) => new LatheGeometry(profile.flatMap((p, i) => i && i < profile.length - 1 ? [p, p] : [p]).map(p => new Vector2(...p)), n);     // sharp edges

// ── Materials ──────────────────────────────────────────────────────────────────────────────────
function extended(material, key, change) {
  const inner = material.onBeforeCompile;
  material.onBeforeCompile = s => { inner(s); change(s); };
  material.customProgramCacheKey = () => key;
  return material;
}
const NOISE = `float h3(vec3 p) { p = fract(p * vec3(.1031, .1030, .0973)); p += dot(p, p.yzx + 33.33); return fract((p.x + p.y) * p.z); }
  float n3(vec3 p) { vec3 i = floor(p), f = fract(p); f = f * f * (3. - 2. * f); vec2 e = vec2(0., 1.);
    return mix(mix(mix(h3(i), h3(i + e.yxx), f.x), mix(h3(i + e.xyx), h3(i + e.yyx), f.x), f.y), mix(mix(h3(i + e.xxy), h3(i + e.yxy), f.x), mix(h3(i + e.xyy), h3(i + 1.), f.x), f.y), f.z); }`;

// Sheet aluminium with the fine lines of brushing, along x
const brushed = () => extended(shaded(plain(0xe3e5e8, .4, 1)), 'brushed', s => {
  s.fragmentShader = s.fragmentShader.replace('#include <common>', `#include <common>
    float h1(vec2 p) { vec3 q = fract(vec3(p.xyx) * .1031); q += dot(q, q.yzx + 33.33); return fract((q.x + q.y) * q.z); }
    float grain(float y, float x) { float i = floor(y), f = fract(y), g = fract(x), k = floor(x); f = f * f * (3. - 2. * f); g = g * g * (3. - 2. * g);
      return mix(mix(h1(vec2(i, k)), h1(vec2(i + 1., k)), f), mix(h1(vec2(i, k + 1.)), h1(vec2(i + 1., k + 1.)), f), g) - .5; }
    float lines(float across, float along, float d) { float s = 0.; for (int i = 0; i < 3; i++) { float f = 44. * pow(1.9, float(i)); s += grain(across * f, along * (.9 + float(i))) * (1. - smoothstep(.35, 1.2, d * f)) * (.55 + .3 * float(i)); } return s; }`)
    .replace('#include <roughnessmap_fragment>', `#include <roughnessmap_fragment>
    vec3 face = abs(vOut); float across = face.y > .7 ? vAt.z : vAt.y, line = lines(across, face.x > .7 ? vAt.z : vAt.x, fwidth(across));
    roughnessFactor += line * .16; diffuseColor.rgb *= 1. + line * .2;`)
    .replace('reflectedLight.indirectSpecular *= vShade', 'reflectedLight.indirectSpecular *= mix(.5, 1., vShade)');
});

// White PTFE; up to the level of the solution, 43.8 mm over the shelf, it is stained brown
const soaked = () => extended(shaded(plain(0xf7f7f3, .34)), 'soaked', s => {
  s.fragmentShader = s.fragmentShader.replace('#include <common>', '#include <common>\n' + NOISE).replace('#include <color_fragment>', `#include <color_fragment>
    vec3 mm = vAt * 10. + vec3(${ORIGIN.map(v => v.toFixed(1))}), q = vAt * vec3(3.2, 2.4, 3.2); q += 1.5 * (vec3(n3(vAt * 2.2), n3(vAt * 2.2 + 7.), n3(vAt * 2.2 + 13.)) - .5);
    float cloud = n3(q) * .55 + n3(q * 2.3) * .3 + n3(q * 5.3) * .15, pores = n3(vAt * 46.), above = (mm.y - 43.8) / 10. - (n3(vAt * 2.4) - .5) * .06;
    float wet = smoothstep(.03, -.03, above + (pores - .5) * .018), side = abs(vOut.x) > .7 ? (mm.z - (mm.z > 17.3 ? 26.5 : 8.15)) / 7.2 : (mm.x + 36.55) / 8.45, edge = smoothstep(.5, 1., abs(side));
    vec3 stain = mix(vec3(.225, .125, .06), vec3(.37, .245, .145), smoothstep(.3, .7, cloud));
    float front = step(.6, vOut.z); stain = mix(vec3(.235, .137, .07) * (.84 + .32 * cloud), stain, front);
    stain = mix(stain, vec3(.56, .43, .30), smoothstep(.46, .74, cloud) * (1. - edge) * smoothstep(-.12, -.5, above) * .5 * front) * (1. - .24 * edge) * (1. - .22 * smoothstep(-.2, -.03, above)) * (.88 + .24 * pores);
    diffuseColor.rgb = mix(diffuseColor.rgb, stain, wet * .96);`);
});

// White foam that can turn to glass: ghost from 0 to 1
function glassFoam() {
  const ghost = { value: 0 }, fade = { value: 1 };
  const material = extended(shaded(plain(0xf6f6f4, .9), foamSkin(), null, .42, true), 'glassfoam', s => {
    Object.assign(s.uniforms, { ghost, fade });
    s.fragmentShader = s.fragmentShader.replace('#include <common>', '#include <common>\nuniform float ghost, fade;')
      .replace('#include <opaque_fragment>', `float rim = pow(1. - abs(dot(normal, normalize(vViewPosition))), 2.);
      diffuseColor.a = fade * mix(1., mix(.05, .62, rim), ghost); outgoingLight = mix(outgoingLight, mix(outgoingLight, vec3(.93, .97, 1.), .5), ghost);
      #include <opaque_fragment>`);
  });
  material.transparent = true; material.side = DoubleSide;
  return { material, ghost, fade };
}

// ── Labels ─────────────────────────────────────────────────────────────────────────────────────
// Drawn in mm, k pixels each. Every size is handed to the canvas in pixels: a scaled canvas spoils the letter spacing.
function sticker(w, h, k, paint, more) {
  const map = drawn(Math.round(w * k), Math.round(h * k), c => paint({
    area(x, y, x1, y1, color, r = 0) { c.fillStyle = color; c.beginPath(); c.roundRect(x * k, y * k, (x1 - x) * k, (y1 - y) * k, Array.isArray(r) ? r.map(v => v * k) : r * k); c.fill(); },
    frame(x, y, x1, y1, color, line, r = 0) { c.strokeStyle = color; c.lineWidth = line * k; c.beginPath(); c.roundRect(x * k, y * k, (x1 - x) * k, (y1 - y) * k, r * k); c.stroke(); },
    dot(x, y, r, color) { c.fillStyle = color; c.beginPath(); c.arc(x * k, y * k, r * k, 0, 7); c.fill(); },
    text(str, x, y, size, color = '#fff', weight = 500, align = 'center') { c.fillStyle = color; c.textAlign = align; c.textBaseline = 'alphabetic'; c.font = `${weight} ${Math.round(size * k)}px Inter, Arial, sans-serif`; c.fillText(str, x * k, (y + size * .363) * k); },
  }, c, k));
  return mesh(new PlaneGeometry(w / 10, h / 10), new MeshStandardMaterial({ roughness: .5, ...more, map }));
}

const GREY = '#93928f', VIAS = [[19.8, .95], [34.8, 1.1], [39.9, 1.1], [49.9, 1.2], [59.9, 1.3], [4.8, 5.9], [59.8, 6.3], [4.8, 11], [59.8, 11.4], [4.8, 49], [21.2, 48.9], [32.5, 48.3], [32.5, 49.4], [46.7, 48.3], [59.3, 49.5],
  [4.8, 53.9], [9.7, 54], [14.7, 54], [19.6, 54.1], [24.6, 54.1], [29.5, 54.1], [34.4, 54.2], [39.4, 54.3], [44.3, 54.3], [49.3, 54.4], [54.3, 54.4], [59.2, 54.5]];
function labels() {
  const g = new Group();
  // the board of the OIF411, seen from the side of the motor
  const board = sticker(65, 55, 20, d => {
    d.area(0, 0, 65, 55, '#eff0ec');
    for (const [x, y] of VIAS) { d.dot(x, y, .42, '#b98a45'); d.dot(x, y, .2, '#3a2a18'); }
    const row = (x, y, dx, dy) => { for (let i = 0; i < 6; i++) d.dot(x + dx * i, y + dy * i, .4, '#23262a'); };       // where the board was broken out of its panel
    row(0, 36.8, 0, 1); row(65, 37, 0, 1); row(5.2, 55, 1, 0); row(54.4, 55, .95, 0); row(56.2, 0, .8, 0);
    d.area(2.35, 12.55, 62.4, 47.55, 'rgba(70,72,78,.35)', 1); d.area(2.42, 12.6, 62.33, 47.45, '#ecebe7', .95);
    const top = (x, x1, y1) => d.area(x, 12.6, x1, y1, GREY, [0, 0, .9, .9]), low = (x, x1, y) => d.area(x, y, x1, 47.45, GREY, [.9, .9, 0, 0]);
    top(8.05, 24.5, 21.3); d.text('Radiosonde', 16.2, 16.7, 2.72);
    top(25.4, 38.3, 21.2); d.text('Add-on', 31.6, 15.5, 2.6); d.text('sensor IN', 31.8, 18.6, 2.6);
    top(39.95, 48.85, 21.2); d.text('–', 42.3, 14.4, 2.6); d.text('+', 45, 14.4, 2.6); d.text('Pump', 44, 17.1, 2.6);
    top(50.5, 61.4, 21.1); d.text('–', 52.4, 14.4, 2.6); d.text('+', 55.1, 14.4, 2.6); d.text('Battery', 55.6, 17.1, 2.6); d.text('(12…20V)', 55.9, 19.8, 2.1);
    low(5.75, 17.7, 36.5); d.text('Heating', 11.6, 38.3, 2.6); d.text('battery', 11.4, 40.8, 2.6); d.text('(9…19V)', 11.2, 43.4, 2.1); d.text('+', 11.4, 45.7, 2.6); d.text('–', 14.2, 45.7, 2.6);
    low(18.75, 27.7, 36.5); d.text('Ext. V', 23.1, 38.3, 2.6); d.text('IN', 23.1, 40.8, 2.6); d.text('–', 21, 45.6, 2.6); d.text('+', 23.9, 45.6, 2.6);
    low(44.25, 60.15, 36.3); d.text('Cell current', 52.2, 38.2, 2.6); d.text('ECC', 52, 41.1, 2.6); d.text('W', 49.5, 45.5, 2.6); d.text('B', 54.1, 45.5, 2.6);
    d.text('OIF411', 17.1, 27.4, 5.2, '#7f7d7c', 800, 'left');
    for (const x of [12.13, 52.43]) d.dot(x, 27.78, 2.25, '#1b1d20');
    for (const x of [30.7, 34.55]) d.dot(x, 51.3, .62, '#15171a');
    for (const x of [40.45, 43]) { d.dot(x, 51.3, .82, '#b98a45'); d.dot(x, 51.3, .52, '#1a130b'); }
  });
  board.position.copy(at(24.05 - 32.5, 64.53 - 27.5, -13.03)); board.rotation.y = Math.PI;
  // the sticker on its upper plate
  const upper = sticker(23, 12.2, 24, d => {
    d.area(0, 0, 23, 12.2, '#f6f6f4', .5); d.text('OIF411', 5, 2.5, 2.35, '#1b1d20', 600, 'left');
    let seed = 5; for (let x = 5; x < 20.6;) { seed = seed * 16807 % 2147483647; const w = .12 + (seed % 3) * .13; d.area(x, 4.4, x + w, 8.6, '#1b1d20'); x += w + .14 + (seed >> 5) % 3 * .12; }
  });
  upper.position.copy(at(-34.1, 65.93, -16)); upper.rotation.set(-Math.PI / 2, 0, -Math.PI / 2);
  // the plate on the frame
  const plate = sticker(31.6, 50.1, 16, (d, c, k) => {
    d.area(0, 0, 31.6, 50.1, '#1f47b4', 2.9); d.area(2.2, 2.2, 29.4, 47.9, '#c9cac7', 1.1);
    for (let y = 2.4, s = 7; y < 47.8; y += .12) { s = s * 16807 % 2147483647; c.fillStyle = `rgba(${s & 1 ? '255,255,255' : '70,74,80'},${(s >> 4) % 9 / 90})`; c.fillRect(2.4 * k, y * k, 26.8 * k, 1.5); }
    const ink = '#17181b'; d.text('MODEL 6A', 15.8, 9.5, 4, ink, 800); d.text('ECC', 15.8, 14.9, 4, ink, 800); d.text('OZONESONDE', 15.8, 20.3, 3.62, ink, 800);
    d.text('SERIAL NO.', 15.8, 28, 2.4, ink, 500); d.frame(4.5, 30.9, 27.1, 38.4, ink, .3); d.text('6A00000', 15.8, 34.8, 4.5, ink, 500);
  }, { transparent: true, roughness: .42, metalness: .35 });
  plate.position.copy(at(2.32, 38.75, .8));
  // a pressed line below the upper edge
  const line = sticker(49, 2.4, 20, d => { d.frame(.3, .4, 48.7, 2, 'rgba(38,42,48,.5)', .16); d.frame(.3, .62, 48.7, 2.2, 'rgba(255,255,255,.4)', .1); }, { transparent: true, metalness: .6 });
  line.position.copy(at(-.85, 128.8, .72));
  g.add(board, upper, plate, line);
  return g;
}

// ── Wires and tubes ────────────────────────────────────────────────────────────────────────────
const wire = (points, radius, color, segments = 80) => mesh(new TubeGeometry(curve(points), segments, radius, 8), plain(color, .42));

// Two wires twisted around each other
function twist(points, colors, radius = .058, pitch = 1.5) {
  const g = new Group(), base = curve(points), length = base.getLength(), n = Math.round(length * 12), t = new Vector3(), a = new Vector3(), b = new Vector3(), v = new Vector3(), up = new Vector3(0, 1, .3).normalize();
  colors.forEach((color, i) => {
    const path = [];
    for (let k = 0; k <= n; k++) {
      base.getPointAt(k / n, v); base.getTangentAt(k / n, t); a.crossVectors(t, up).normalize(); b.crossVectors(t, a);
      const turn = k / n * length / pitch * Math.PI * 2 + i * Math.PI, r = radius * 1.05;
      path.push(v.clone().addScaledVector(a, Math.cos(turn) * r).addScaledVector(b, Math.sin(turn) * r));
    }
    g.add(mesh(new TubeGeometry(new CatmullRomCurve3(path), Math.round(n * 1.3), radius, 7), plain(color, .42)));
  });
  return g;
}

// White cord, braided
function cord(points, radius = .125) {
  const line = curve(points), braid = drawn(64, 64, c => {
    c.fillStyle = '#f4f2ea'; c.fillRect(0, 0, 64, 64); c.strokeStyle = '#cfcabb'; c.lineWidth = 5;
    for (let i = -64; i < 128; i += 21.34) { c.beginPath(); c.moveTo(i, -2); c.lineTo(i + 68, 66); c.stroke(); }
  });
  braid.wrapS = braid.wrapT = RepeatWrapping; braid.repeat.set(line.getLength() / .34, 2);
  return mesh(new TubeGeometry(line, Math.max(16, points.length * 14), radius, 7), new MeshStandardMaterial({ map: braid, bumpMap: braid, bumpScale: 1.4, roughness: .8 }));
}

// Head of a cross-head screw that looks along z
function screw(x, y, z) {
  const g = new Group(), head = mesh(turned([[.41, 0], [.41, .02], [.37, .11], [.27, .2], [.13, .25], [0, .255]], 32), plain(0xb4b8bd, .2, 1));
  head.rotation.x = Math.PI / 2; g.add(head);
  for (const a of [.4, .4 + Math.PI / 2]) { const slot = box(.36, .062, .05, M.black, 0, 0, .238); slot.rotation.z = a; g.add(slot); }
  g.position.copy(at(x, y, z));
  return g;
}

// A cable tie around a pair of wires: where, and along which direction
function cableTie(x, y, z, along) {
  const g = new Group();
  g.add(mesh(new CylinderGeometry(.15, .15, .25, 16), M.black), box(.3, .3, .42, M.black, .16, 0, .06, .05));
  g.position.copy(at(x, y, z)); g.quaternion.copy(new Quaternion().setFromUnitVectors(new Vector3(0, 1, 0), new Vector3(...along).normalize()));
  return g;
}

// Flat cable: five wires side by side. points: [x, y, z, direction across the cable, distance of the wires]
function ribbon(points, segments = 180) {
  const g = new Group(), line = curve(points), across = new CatmullRomCurve3(points.map(p => new Vector3(...p[3])), false, 'centripetal'), wide = new CatmullRomCurve3(points.map((p, i) => new Vector3(p[4] ?? .127, i * .001, 0)), false, 'centripetal');
  const grey = plain(0x7f8288, .5), blue = plain(0x27509f, .45), v = new Vector3(), w = new Vector3(), d = new Vector3(), steps = (points.length - 1) * 12;
  for (let i = 0; i < 5; i++) {
    const path = [];
    for (let k = 0; k <= steps; k++) { line.getPoint(k / steps, v); across.getPoint(k / steps, w).normalize(); wide.getPoint(k / steps, d); path.push(v.clone().addScaledVector(w, (i - 2) * d.x)); }
    g.add(mesh(new TubeGeometry(new CatmullRomCurve3(path), segments, .062, 7), i ? grey : blue));
  }
  return g;
}

// Soft tube with the air that moves through it
function airTube(points, radius = .128) {
  const g = new Group(), line = curve(points), length = line.getLength();
  const dots = drawn(64, 64, (c, w) => { const r = c.createRadialGradient(32, 32, 0, 32, 32, 17); r.addColorStop(0, 'rgba(255,255,255,1)'); r.addColorStop(.5, 'rgba(255,255,255,.55)'); r.addColorStop(1, 'rgba(255,255,255,0)'); c.fillStyle = r; c.fillRect(0, 0, w, w); });
  dots.wrapS = dots.wrapT = RepeatWrapping; dots.repeat.set(length / .5, 2);
  const inside = mesh(new TubeGeometry(line, 90, radius * .55, 8), new MeshBasicMaterial({ map: dots, color: 0x6fc3ff, transparent: true, depthWrite: false, toneMapped: false }));
  const wall = mesh(ones(new TubeGeometry(line, 90, radius, 12)), clear(0xf6f8f7, .3, .82));
  inside.renderOrder = 3; wall.renderOrder = 4;
  g.add(inside, wall);
  g.userData.flow = t => { dots.offset.x = -t * 1.6; };
  return g;
}

// A short glass tube, open at the top
function glassTube(x, z, y0, y1) {
  const g = mesh(ones(turned([[.112, 0], [.112, (y1 - y0) / 10], [.146, (y1 - y0) / 10], [.146, 0]], 24)), clear(0xe6eff1, .16, .85));
  g.position.copy(at(x, y0, z)); g.renderOrder = 4;
  return g;
}

// ── The assembly ───────────────────────────────────────────────────────────────────────────────
// Pump: pivot of the rocking block, hub of the wheel, radius of the crank and the longest reach of the rod, mm
const PIVOT = [-2.1, 120.6], HUB = [2.95, 91.65], CRANK = 3.82, REACH = 33.2;

export function createOzone() {
  const g = new Group(), p = g.userData.parts = {}, foam = glassFoam();
  for (const n of ['instrument', 'box', 'lid', 'bracket', 'cable', 'cord']) { p[n] = new Group(); p[n].name = n; g.add(p[n]); }
  const i = p.instrument, rock = new Group(), rod = new Group(), wheel = new Group(), pivot = at(...PIVOT, 0), hub = at(...HUB, 0);
  rock.position.copy(pivot); rod.position.copy(pivot); wheel.position.copy(hub);
  i.add(labels(), rock, rod, wheel);

  const m = { alu: brushed(), rivet: shaded(plain(0x8d9196, .5, .9)), ptfe: shaded(plain(0xf7f7f3, .36)), steel: shaded(plain(0xc3c7cc, .22, 1)), brass: shaded(plain(0xd9a94f, .26, 1)), red: shaded(plain(0xb5301c, .36)), black: shaded(plain(0x1b1d20, .5)),
    cream: shaded(plain(0xe9e2c4, .5)), can: shaded(plain(0xc4c8cb, .27, 1)), green: shaded(plain(0x17693f, .5)), solder: shaded(plain(0xd9dcdf, .2, 1)), rubber: shaded(plain(0x191a1c, .62)), pcb: shaded(plain(0xe9ebe6, .5)),
    nylon: shaded(plain(0xf4f3ec, .3)), white: shaded(plain(0xefefec, .42), null, null, 0, true), gold: shaded(plain(0xe0b566, .25, 1)) };
  const connector = [];                                                             // nylon connectors: in the cable of the pump and in that of the battery
  for (let k = 0; k < 2; k++) connector.push(new Group());
  g.userData.ready = loadParts('ozone.bin').then(parts => {
    const groups = { fix: [i], cell: [i], rock: [rock, pivot], rod: [rod, pivot], wheel: [wheel, hub] };
    for (const [name, geo] of Object.entries(parts)) {
      const [part, material] = name.split('.');
      if (!material) continue;
      if (part === 'conn') { ones(geo); const o = at(0, 0, 0).negate(); for (const c of connector) { const s = mesh(geo, m[material], o.x, o.y, o.z); s.castShadow = s.receiveShadow = true; c.add(s); } continue; }
      const [group, origin] = groups[part], o = mesh(geo, material === 'teflon' ? part === 'cell' ? soaked() : m.ptfe : m[material]);
      if (origin) o.position.copy(origin).negate();
      o.castShadow = o.receiveShadow = true; group.add(o);
    }
    p.bracket.add(mesh(parts.bracket, m.white));
    for (const n of ['box', 'lid']) { const o = mesh(parts[n], foam.material); o.renderOrder = 6; p[n].add(o); }
  });

  const ORANGE = 0xe2401f, RED = 0xcf2a22, BLACK = 0x1b1c1f, WHITE = 0xf2efe6, BLUE = 0x2459b0;
  // the motor has a paper label around it
  const paper = mesh(new CylinderGeometry(1.612, 1.612, 1.4, 40, 1, true, 3.32, 1.62), new MeshStandardMaterial({ map: drawn(260, 140, c => { c.fillStyle = '#f1f1ee'; c.beginPath(); c.roundRect(0, 0, 260, 140, 22); c.fill(); }), roughness: .55, transparent: true }));
  paper.rotation.x = Math.PI / 2; paper.position.copy(at(3.2, 91.9, -12.2)); i.add(paper);

  // cell: wires out of the web between the two halves, through the grommet and to the sockets W and B
  i.add(wire([[-28.5, 26, 17.3], [-28.3, 36, 17.4], [-28.1, 45.6, 17.8], [-27.5, 49.8, 18.4], [-26, 51.4, 18.6], [-24.6, 49, 18.2], [-24.1, 43, 17.6], [-23.9, 34, 16], [-23.9, 24, 12.5], [-23.4, 9.5, 6.4], [-25, 5.4, 2.5], [-25.2, 5, -4], [-25.4, 5, -9], [-29.5, 3, -13], [-35.6, 4, -20.5], [-39.1, 6.4, -26.2], [-35.2, 9.6, -27.6], [-30.8, 12.4, -25.2], [-29.75, 13.6, -22.6]], .05, BLUE, 150),
    wire([[-28.6, 32, 18.6], [-28.4, 43.6, 18.6], [-27.9, 47.6, 18.8], [-26.9, 49.4, 18.9], [-25.8, 47.4, 18.6], [-25.1, 41, 18], [-24.8, 33, 16.4], [-24.7, 24, 13], [-23, 8.6, 5.4], [-24.6, 4.6, 2.3], [-25, 4.4, -4], [-25.6, 3.6, -11], [-30.5, 2.6, -17], [-36.4, 3.9, -24.6], [-35, 7.2, -28.4], [-30.6, 10.6, -27.6], [-26.6, 12.6, -25.6], [-25.26, 13.6, -23]], .05, WHITE, 150),
    glassTube(-39.4, 24.8, 72.5, 81.8), glassTube(-34, 9.1, 72.5, 81.6));

  // motor: its wires turn around the frame to the connector behind it; a twisted pair goes on to the interface
  connector[0].position.copy(at(3, 102.5, -37.5)); connector[0].rotation.z = -.47;
  i.add(connector[0], wire([[-7.9, 106.6, -21.6], [-8.4, 107.4, -18.6], [-13, 106, -16.4], [-20, 102.4, -15.4], [-29, 101, -14.6], [-39, 102.6, -13.4], [-48, 109, -13], [-52, 121, -16], [-48, 133, -25], [-35, 138, -35], [-15, 135, -41], [6, 126, -42.6], [22, 112, -42.4], [25.5, 101, -41.6], [21.4, 95, -42.2], [14.4, 96.7, -42.1]], .078, ORANGE, 150),
    wire([[-10.2, 104.4, -21.6], [-11, 104.4, -18.8], [-15, 102.4, -17.4], [-22, 98.6, -16.6], [-31, 97.6, -15.6], [-41, 100, -14.4], [-49.5, 107, -14.4], [-53.4, 120, -18], [-49, 131, -27], [-36, 135.4, -36.6], [-15, 132.4, -42.6], [5, 123.4, -44], [20, 110.4, -43.4], [24, 101.2, -39], [20.4, 95.2, -34], [14.4, 96.7, -32.9]], .078, BLACK, 150),
    wire([[-20.95, 57.5, -26.6], [-20.95, 61.5, -26.6], [-21.2, 66.4, -20], [-20.8, 70.6, -14.9]], .056, RED, 30), wire([[-18.6, 57.5, -26.6], [-18.6, 61.5, -26.6], [-19.6, 66.4, -19.6], [-20.5, 70.6, -14.4]], .056, BLACK, 30), cableTie(-20.7, 71, -14.6, [-.1, 1, .1]),
    twist([[-20.7, 70.6, -14.6], [-22.4, 80, -17.5], [-24.6, 92, -23.5], [-24.4, 103, -29.5], [-21.4, 111, -34], [-17, 113.6, -36.6]], [RED, BLACK]),
    wire([[-17.1, 113.6, -36.2], [-13.8, 112.4, -34], [-9.4, 108.8, -32.9]], .056, RED, 16), wire([[-16.9, 113.6, -37], [-13.8, 112.4, -40.6], [-9.4, 108.8, -42.1]], .056, BLACK, 16), cableTie(-17.6, 113.3, -36.2, [.75, .5, -.4]));

  // thermistor of the pump: a thin sleeve over the interface to its board
  const sleeve = shadedWhite(new TubeGeometry(curve([[-11.6, 106, 7.6], [-19, 105.4, 8.4], [-27.4, 101.5, 9.4], [-33.6, 93, 7], [-35, 83, .5], [-31.6, 74, -8], [-24, 68.6, -16.4], [-14, 67.4, -24.6], [-6, 67, -30.6], [-1, 63.4, -33], [4.4, 56.4, -32.6], [9, 47.4, -26.6], [8.8, 40, -22], [5, 33.6, -20.6], [-2.4, 26.6, -20], [-8.4, 21, -17], [-10.6, 16, -14.6], [-10.85, 13.3, -13]]), 150, .09, 9));
  i.add(sleeve, wire([[-10.85, 13.3, -12.6], [-8.4, 13.5, -13.7], [-6.4, 13.8, -13.7], [-4.3, 14.5, -13.4]], .03, WHITE, 16), wire([[-7.2, 13.2, -12.6], [-6, 12.7, -13.6], [-4.3, 11.9, -13.4]], .03, WHITE, 12));

  // battery cable: out between the box and its lid, twisted, down the wall to the battery in the window
  const wall = y => -99.6 - 6.9 * (y + 75) / 268, W = (y, z, out = 1.4) => [wall(y) - out, y, z];
  p.cable.add(wire([[-30.2, 57.5, -26], [-30.2, 62, -26.2], [-31.6, 70, -27.4], [-34.6, 78.6, -27.6]], .056, RED, 30), wire([[-27.9, 57.5, -26], [-27.9, 62, -26.2], [-30, 70, -27.8], [-34, 78.6, -28.2]], .056, BLACK, 30), cableTie(-34.4, 79, -27.9, [-.3, 1, .05]),
    twist([[-34.4, 78.6, -27.9], [-42, 96, -26], [-50, 120, -20], [-54, 132, -16.6], [-60, 136, -15.4], [-80, 136.2, -15.4], [-101, 136, -15.4], W(130, -15.4, 1.8), W(110, -15), W(82.9, -14.4), W(67.6, -12), W(44, -5.6), W(23, -1.8)], [RED, BLACK]),
    cableTie(...W(21.7, -1.6, 1.6), [0, 1, -.2]));
  p.cable.add(wire([W(21.4, -2.2), W(12, -.4), W(2, 2.6), W(-10, 7.4, 2), W(-19, 11.6, 2.2), W(-26.4, 14.4, 1.4), [-98.2, -31.4, 13.6], [-97.5, -33.4, 9.6], [-97.4, -33.6, 2]], .056, RED, 60), wire([W(21.4, -1), W(12, 1.4), W(2, 5.4), W(-12, 12.4, 2), W(-28, 18, 2.4), W(-41, 18.6, 1.2), [-97.4, -48, 14], [-97.4, -48.4, 10.4], [-97.4, -48.4, 4.6]], .056, BLACK, 60));
  const plug = connector[1]; plug.position.copy(at(-97.4, -41, -9.6)); plug.quaternion.setFromRotationMatrix(new Matrix4().makeBasis(new Vector3(0, 0, -1), new Vector3(-1, 0, 0), new Vector3(0, 1, 0))); p.cable.add(plug);
  const battery = createBlocks(); battery.position.copy(at(-79, -65, -3)); p.cable.add(battery);
  const tagB = sticker(25.5, 11, 20, q => { q.area(0, 0, 25.5, 11, '#ebebe7', .4); q.frame(.1, .1, 25.4, 10.9, 'rgba(60,66,72,.35)', .14, .4); q.text('Battery', 12.7, 5.4, 4, '#1b1d20', 600); }, { side: DoubleSide });
  tagB.position.copy(at(...W(49, -4.4, 2.9))); tagB.rotation.set(-Math.PI / 2, -Math.PI / 2 + .03, 0); tagB.rotateZ(Math.PI + .16); p.cable.add(tagB);

  // the flat cable of the radiosonde: from its XDATA connector through a ferrite core, once around it and through it again, then up the wall into the box
  const X = [1, 0, 0], A = new Vector3(1.1, 32.5, 119.4), B = new Vector3(7, 6.3, 115.4), d = B.clone().sub(A).normalize(), across = new Vector3(1, 0, 0).addScaledVector(d, -d.x).normalize(), n = new Vector3().crossVectors(across, d);
  const inCore = (from, along, off) => [...from.clone().addScaledVector(d, along).addScaledVector(n, off).toArray(), across.toArray()];
  p.cable.add(ribbon([[-.8, 56, 117.7, X, .16], [-.8, 50, 117.8, X], [-.2, 41, 118.8, X], inCore(A, -2, -.9), inCore(A, 3, -.8), inCore(B, -3, .8), inCore(B, 1.4, 1.5), inCore(B, 3.8, 3.8), inCore(B, 4.4, 7.4), inCore(B, 1.6, 10.8), inCore(B, -6, 12.4), inCore(A, 7, 12.6), inCore(A, -2.4, 11), inCore(A, -5, 7.4), inCore(A, -4.3, 3.4), inCore(A, -1.2, 1.1), inCore(A, 3, .8), inCore(B, -3, -.8), inCore(B, 1.5, -.9),
      [5.4, -5, 112.4, [1, .1, -.05]]], 300),
    ribbon([[5.4, -5, 112.4, [1, .1, -.05]], [3.6, -13, 105.4, [.9, .25, -.3]], [6.2, -21.4, 101.4, [.7, .3, -.65]], [12.8, -29.4, 98.4, [.35, .2, -.92]], [20.8, -33.6, 97.6, [.05, 0, -1]], [29.4, -32, 97.2, [-.05, -.1, -1]], [36.8, -21.6, 97, [.25, -.1, -.95]], [40.6, -3.4, 97, [.75, -.1, -.6]], [42, 14.8, 97.2, X], [40.4, 37, 97.4, X], [36.6, 60, 97.6, X], [32, 86, 97.8, X], [28.4, 112, 98.2, X], [27, 129, 98.6, X], [26.9, 135.6, 96.6, X], [26.8, 136.4, 90, X], [26.8, 136.4, 66, X], [27, 135, 50, X], [28.6, 126, 40, X], [31.6, 108, 14, [.95, 0, .35]], [30.4, 90, -18, [.9, .1, .4]], [25, 76, -34, [.95, .2, .2]], [16, 67.6, -36.4, X], [9.6, 64, -31, X, .17], [8.55, 60, -27, X, .19], [8.55, 57, -26.4, X, .19]], 340));
  const h = .5 * A.distanceTo(B) / 10, core = mesh(turned([[.45, -h], [.72, -h], [.795, -h + .075], [.795, h - .075], [.72, h], [.45, h], [.395, h - .055]], 64), plain(0x4c4f54, .42, .3)), hole = mesh(new CylinderGeometry(.395, .395, 2 * h - .1, 40, 1, true), plain(0x26282b, .7)), ferrite = new Group();
  hole.material.side = DoubleSide; ferrite.add(core, hole, mesh(turned([[.395, -h + .055], [.45, -h]], 64), core.material));
  ferrite.position.copy(at(...A.clone().add(B).multiplyScalar(.5).toArray())); ferrite.quaternion.setFromUnitVectors(new Vector3(0, 1, 0), d.clone().negate());
  const tag = sticker(25.7, 9, 20, q => { q.area(0, 0, 25.7, 9, '#ebebe7', .4); q.frame(.1, .1, 25.6, 8.9, 'rgba(60,66,72,.35)', .14, .4); q.text('Radiosonde', 12.8, 4.6, 3.6, '#1b1d20', 600); }, { side: DoubleSide });
  tag.position.copy(at(5.6, -19.2, 105.6)); tag.rotation.set(.3, .12, 2.09);
  p.cable.add(ferrite, tag, box(1.27, .95, .5, M.black, .1 + 1.14, -5.92, -.36, .05));
  p.bracket.add(screw(-13.4, 41.5, 100), screw(-13.4, 22.8, 100));

  // air: from outside through the pump into the first cell; what is left of it leaves through the glass tube
  const inlet = airTube([[17, 118.4, 7], [23.4, 119.4, 8], [30, 125, 11], [35, 132.4, 14], [42, 136, 15], [62, 136.2, 15], [88, 136, 15], [108, 134.4, 17], [134, 129, 23], [164.4, 121.5, 32]].reverse()), feed = airTube([[-18.8, 112, 7], [-25, 110.4, 7.6], [-34, 105.6, 9], [-39.4, 96, 9.4], [-40.6, 84, 9], [-40.6, 72.6, 9]]);
  i.add(inlet, feed);

  // the cord that carries it all: from the knot over the lid into the walls, out on the next side, down and under the box
  const TOP = 193, knot = at(-10, TOP + 44, 0), half = (y, a, b) => a + b * (y + 75) / 268;
  for (const [s, [xr, yr, er], [ya, za, zr], [xl, yl, el], [yb, zb, zl]] of [
    [1, [49.9, 98.6, 30], [103.2, 68.5, 36.8], [-78.3, 100.4, -54], [100.1, 61.7, 37]],
    [-1, [57.6, 102.3, 30], [100.7, -67.1, -41.9], [-75, 102.1, -50], [98.5, -67.7, -41]]]) {
    const w = y => s * half(y, 95.4, 4.3), side = (y, k) => -10 + k * (half(y, 91, 6.9) - 1.2);
    const up = (x, y, e) => [[-10 + (e + 10) * .04, TOP + 42.6, w(TOP) * .04], [e + (-10 - e) * .08, TOP + 3.6, w(TOP) * .92], [e, TOP - .4, w(TOP) - s * 1.6], [x + (e - x) * .93, TOP - 7, w(TOP) + s * 1.1], [x + (e - x) * .05, y + 6, w(y) + s * .4], [x, y, w(y) - s * 1.4]];
    const down = (y, z, to, k) => [[side(y, k) - k * 1.6, y, z], [side(y - 9, k), y - 9, z + (to - z) * .05], [side(-20, k), -20, z + (to - z) * .69], [-10 + k * 90, -71, to], [-10 + k * 87.4, -75.8, to], [-10 + k * 60, -76, to]];
    p.cord.add(cord([...up(xr, yr, er), ...down(ya, za, zr, 1), ...down(yb, zb, zl, -1).reverse(), ...up(xl, yl, el).reverse()]));
  }
  const tie = mesh(new TubeGeometry(new CatmullRomCurve3([[0, 0, 0], [.28, .1, .1], [.1, .3, -.24], [-.26, .16, -.06], [-.05, -.1, .26], [.2, .2, .05]].map(q => new Vector3(...q).add(knot)), true), 60, .12, 8), M.string);
  p.cord.add(tie);
  g.userData.knot = knot;
  for (const n of ['instrument', 'cable', 'cord']) p[n].traverse(o => { if (o.isMesh && !o.material.transparent) o.castShadow = o.receiveShadow = true; });

  g.userData.ghost = t => { foam.ghost.value = t; foam.material.depthWrite = t < .02; };
  g.userData.fade = t => { foam.fade.value = t; };
  // the crank turns; the block with the cylinder rocks with the rod, which slides in and out of it
  g.userData.run = t => {
    const a = .21 + t * 5.2, x = HUB[0] + Math.sin(a) * CRANK - PIVOT[0], y = PIVOT[1] - HUB[1] + Math.cos(a) * CRANK, tilt = Math.atan2(x, y), out = (Math.hypot(x, y) - REACH) / 10;
    wheel.rotation.z = a; rock.rotation.z = rod.rotation.z = tilt;
    rod.position.set(pivot.x + Math.sin(tilt) * out, pivot.y - Math.cos(tilt) * out, pivot.z);
    for (const o of [inlet, feed]) o.userData.flow(t);
  };
  g.userData.run(0);
  g.userData.ghost(0);
  return g;
}

// milky plastic, a little clear
function shadedWhite(geometry) { return mesh(geometry, new MeshStandardMaterial({ color: 0xf6f5ef, roughness: .32, transparent: true, opacity: .8 })); }

// Two 9 V blocks in a black double holder. Origin: middle of its foot; the side that shows in the window looks to -x
function createBlocks() {
  const g = new Group(), black = plain(0x17181b, .4), dark = plain(0x0c0d0f, .6), add = (x0, x1, y0, y1, z0, z1, m = black, r = .04) => g.add(box(x1 - x0, y1 - y0, z1 - z0, m, (x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2, r));
  add(-1.9, 4.6, 0, .2, -2.9, 2.9, black, .06);                                                     // foot
  add(-1, 4.4, .2, .42, -2.5, 2.5); add(-1, 4.4, 3.12, 3.3, -2.5, 2.5, black, .08); add(4.2, 4.4, .2, 3.3, -2.5, 2.5);
  for (const z of [-2.5, 2.32]) add(-1, 4.4, .2, 3.28, z, z + .18);
  add(-1.35, 4.4, .2, 2.7, -.2, .2); add(-1.05, 4.4, 2.6, 3.28, -.2, .2);
  for (const z of [-1.26, 1.26]) {
    add(-.72, 3.9, .42, 3.05, z - .87, z + .87, plain(0x24456f, .32, .55), .2);                          // the block itself
    const end = sticker(17.4, 26.2, 16, q => {
      q.area(0, 0, 17.4, 26.2, '#e9eaea', 2.6);
      for (let k = 0; k < 11; k++) for (let i = 0; i < 2; i++) { q.area(.35 + k * 1.55, .3 + i * 1.05, 1.65 + k * 1.55, 1.2 + i * 1.05, '#1d2740', .1); q.area(.3 + i * 1.05, 2.6 + k * 2.1, 1.2 + i * 1.05, 4.5 + k * 2.1, '#1d2740', .1); q.area(15.1 + i * 1.05, 2.6 + k * 2.1, 16 + i * 1.05, 4.5 + k * 2.1, '#1d2740', .1); }
      q.area(2.3, 2.3, 15.1, 26.2, '#b9b6af', 2.2);
    }, { transparent: true, roughness: .28, metalness: .55 });
    end.position.set(-.735, 1.73, z); end.rotation.y = -Math.PI / 2; g.add(end);
    add(-.98, -.84, 2.6, 2.7, z - 1.05, z + 1.05, black, .03);                                         // axle of the latch, its lugs, the latch
    for (const s of [-1, 1]) { const lug = mesh(new CylinderGeometry(.17, .17, .16, 20), black, -.95, 2.78, z + s * .93); lug.rotation.x = Math.PI / 2; g.add(lug); }
    add(-1.08, -.8, .45, 1.8, z - .98, z + .98, black, .05); add(-1.2, -1, .42, 1.55, z - .43, z + .43, black, .07); add(-1.1, -1.05, 1.56, 1.66, z + .52, z + .85, dark, .01);
  }
  const RED = 0xcf2a22, BLACK = 0x1b1c1f, w = (points, color) => g.add(mesh(new TubeGeometry(new CatmullRomCurve3(points.map(q => new Vector3(...q)), false, 'centripetal'), 70, .065, 8), plain(color, .4)));
  const side = (y0, z0, y, k) => [[-1.84, y0, -1.75], [-1.84, y0 - .02, z0], [-1.8, y0 - .35 - k * .06, z0 - .55], [-1.68, (y0 + y) / 2 + .1, z0 - .62], [-1.55, y + .26, -2.85], [-1.46 - k * .08, y, -1.4], [-1.45, y - .2 - k * .16, .2], [-1.4, y - .4, 1.6], [-1.25, y - .42, 2.5], [-.6, y - .1, 2.86], [.6, y + .3, 2.8], [2.4, y + .4, 2.75]];
  w(side(3.2, -2.45, 1.2, 0), RED); w(side(1.72, -2.3, 1.02, 1), BLACK); w(side(3.08, -2.3, .98, -1), RED); w(side(1.6, -2.45, .78, .4), BLACK);
  return g;
}
