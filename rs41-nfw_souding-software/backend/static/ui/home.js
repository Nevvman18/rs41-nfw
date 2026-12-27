// The home page is a flight: it opens at 31 km and scrolling brings you down to the ground.
// Every section belongs to an altitude. The sky, the model and the readings follow it.

import { demo } from './radio.js';
import { Glide } from './glide.js';
import { shine, Sky } from './sky.js';
import { Stage, calm } from './stage.js';
import { createParachute, createSatellite, createSonde, FLIGHT_BEND, LOOSE_BEND, STICK_END } from './models.js';
import { Color, CylinderGeometry, Group, Mesh, MeshBasicMaterial, SphereGeometry, TorusGeometry, Vector3 } from '../vendor/three/three.js';

const $ = id => document.getElementById(id);
const clamp = (x, a = 0, b = 1) => Math.min(b, Math.max(a, x)), mix = (a, b, k) => a + (b - a) * k;
const smooth = (a, b, x) => { const t = clamp((x - a) / (b - a)); return t * t * (3 - 2 * t); };
const RAD = Math.PI / 180;

// altitude in metres; horizon: how far down the screen it lies; eye and look: the camera around
// the sonde, in centimetres; phone: how far the model moves right and up and how much smaller it
// gets on a narrow screen
const SCENES = {
  hero:        { altitude: 31000, horizon: .8, eye: [24, 9, 62], look: [0, 5.2, 0], sway: 1, phone: [.42, .62, 1.55] },
  gps:         { altitude: 24000, horizon: .84, below: .98, eye: [15, -9, 66], look: [0, 16, 0], sway: .5, satellites: 1, phone: [.1, .25, 1.18] },
  temperature: { altitude: 11000, horizon: .84, below: .98, eye: [6, 18, 27], look: [-.6, 15.4, 6.6], near: 1, sway: .15 },
  humidity:    { altitude: 2550, horizon: .62, eye: [2.4, 15.9, 21], look: [-.9, 14.9, 6], near: 1, heat: 1, sway: .15 },
  pressure:    { altitude: 1850, horizon: .63, eye: [-36, 11, -47], look: [1.2, .2, -1], open: 1 },
  radio:       { altitude: 1500, horizon: .66, eye: [24, -4, 80], look: [0, -7, 0], waves: 1, sway: .5 },
  slots:       { altitude: 1300, horizon: .74, eye: [24, -4, 80], look: [0, -40, 0], away: 1 },
  ozone:       { altitude: 1150, horizon: .74, below: .98, eye: [-58, 9, 26], look: [-1.4, -4.9, -8.6], ozone: 1 },
  sounding:    { altitude: 1000, horizon: .76, eye: [24, -4, 80], look: [0, -40, 0], away: 1 },
  boards:      { altitude: 800, horizon: .76, eye: [24, -4, 80], look: [0, -40, 0], away: 1 },
  steps:       { altitude: 400, horizon: .8, eye: [40, 0, 230], look: [0, -70, 0], away: 1 },
  specs:       { altitude: 230, horizon: .82, eye: [40, 0, 230], look: [0, -70, 0], away: 1 },
  landing:     { altitude: 70, horizon: .84, eye: [40, 0, 232], look: [0, 38, 0], parachute: 1, sway: 1.6 },
};

// Standard atmosphere (ISO 2533) up to 47 km: temperature in K, pressure in hPa
function atmosphere(z) {
  const h = 6356766 * z / (6356766 + z), g = .0341632;
  let t = 288.15, p = 1013.25, h0 = 0;
  for (const [top, rate] of [[11000, -.0065], [20000, 0], [32000, .001], [47000, .0028]]) {
    const d = Math.min(h, top) - h0;
    if (d <= 0) break;
    const t1 = t + rate * d;
    p *= rate ? (t1 / t) ** (-g / rate) : Math.exp(-g * d / t);
    t = t1; h0 = top;
  }
  return { t, p };
}

const PHONE = [0, .36, 1];

class Home {
  constructor() {
    this.root = $('app-home');
    this.marks = [...this.root.querySelectorAll('[data-scene]')].map(el => ({ el, scene: SCENES[el.dataset.scene], name: el.dataset.scene, solid: [...(el.tagName === 'ARTICLE' ? el.children : el.querySelectorAll('.h-panel, h1, h2, .h-lead, .cta'))] }));
    this.night = document.documentElement.dataset.theme === 'dark' ? 1 : 0;
    this.pos = null;                       // place in the list of scenes, 2.4 = between the third and the fourth
    this.time = 0;
    this.skyScale = Math.min(1, 1.1 / (devicePixelRatio || 1) + .25);
    try { this.sky = new Sky($('sky')); } catch { $('sky').getContext('2d'); }
    try { this.build(); } catch (e) { this.stage = null; console.warn('3D is not available:', e.message); }

    let first = false;
    try { first = !sessionStorage.nfwFlown; sessionStorage.nfwFlown = 1; } catch { /* storage is blocked */ }
    this.rise = first && this.sky && !calm.matches && scrollY < 40 ? 0 : 1;
    this.come = calm.matches ? 1 : 0;      // the sonde appears in its place, still rising a little
    this.glide = new Glide(this.root, () => this.stages(), () => calm.matches);
    addEventListener('resize', () => { this.places = null; });
    new ResizeObserver(() => { this.places = null; }).observe(this.root);
    this.root.querySelectorAll('[data-radio]').forEach(host => demo(host));
    this.ascent();
    this.resume();
  }

  // ── The diagram of the soundings: loaded shortly before it is seen, then the ascent draws itself ──
  ascent() {
    const canvas = $('home-skewt'), once = (margin, threshold) => new Promise(done => new IntersectionObserver((all, o) => { if (all.some(e => e.isIntersecting)) { o.disconnect(); done(); } }, { rootMargin: margin, threshold }).observe(canvas));
    const load = async () => {
      await once('60%', 0);
      const [{ SkewT }, { indices }, r] = await Promise.all([import('./sounding/diagrams.js'), import('./sounding/profile.js'), fetch(new URL('../demo/profile.json', import.meta.url))]);
      const levels = (await r.json()).levels.map(([p, z, air, dew, u, v]) => ({ p, z, air, dew, wind: u === null ? null : [u, v] })), diagram = new SkewT(canvas), about = indices(levels);
      if (calm.matches) return diagram.set(levels, about);
      diagram.set(levels.slice(0, 2), null);
      await once('0px', .5);
      let from = 0;
      const step = now => {
        from ||= now;
        const n = Math.ceil(levels.length * Math.min(1, (now - from) / 2600));
        diagram.set(levels.slice(0, Math.max(2, n)), n < levels.length ? null : about);
        if (n < levels.length) requestAnimationFrame(step);
      };
      requestAnimationFrame(step);
    };
    load().catch(e => console.warn('diagram:', e.message));
  }

  // ── Models ──
  build() {
    const stage = this.stage = new Stage($('home-stage'), { fov: 30 });
    const sonde = this.sonde = Stage.solid(createSonde({ serial: 'Y2025309' })), rig = this.rig = new Group();
    rig.add(sonde);
    stage.scene.add(rig);
    // Nothing is shown before everything is: the shaders are prepared in the background, then the picture fades in
    rig.visible = false;
    sonde.userData.ready.catch(e => console.warn(e.message)).then(() => stage.renderer.compileAsync(stage.scene, stage.camera)).catch(() => {}).then(() => {
      stage.warm(); this.here = true;
      requestAnimationFrame(() => requestAnimationFrame(() => stage.host.classList.add('here')));
    });
    const line = (a, b, r, material) => {
      const d = b.clone().sub(a), m = new Mesh(new CylinderGeometry(r, r, d.length(), 6), material);
      m.position.copy(a).addScaledVector(d, .5);
      m.quaternion.setFromUnitVectors(new Vector3(0, 1, 0), d.normalize());
      return m;
    };
    this.string = line(STICK_END.clone().add(new Vector3(0, .5, 0)), new Vector3(0, 240, 0), .045, new MeshBasicMaterial({ color: 0xe9e6db, transparent: true }));
    this.stringAt = this.string.position.y; this.stringFrom = this.string.position.z;
    rig.add(this.string);

    this.chute = createParachute(30);
    this.chuteAt = STICK_END.y + .5 + 51; this.chute.position.set(STICK_END.x, this.chuteAt, STICK_END.z);
    rig.add(this.chute);

    // satellites, with signals on their way down to the antenna on the top edge of the board
    this.satellites = new Group();
    const ear = new Vector3(0, 7.2, 0);
    this.signals = [[-15.5, 31.5, -24], [-7, 39, -24], [4.5, 39.5, -24], [11, 31, -24]].map((p, i) => {
      const at = new Vector3(...p), body = createSatellite(), dots = [0, .34, .67].map(() => new Mesh(new SphereGeometry(.13, 10, 8), new MeshBasicMaterial({ color: 0xffb48c, transparent: true })));
      body.position.copy(at); body.lookAt(ear); body.scale.setScalar(.85);
      this.satellites.add(body, line(at, ear, .025, new MeshBasicMaterial({ color: 0xffffff, transparent: true, opacity: .2 })), ...dots);
      return { at, body, dots, phase: i * .29 };
    });
    this.ear = ear;
    rig.add(this.satellites);

    this.ozoneRig = new Group();
    this.ozoneRig.visible = false;
    rig.add(this.ozoneRig);

    this.waves = [0, 1, 2, 3].map(() => {
      const m = new Mesh(new TorusGeometry(1, .012, 8, 90).rotateX(Math.PI / 2), new MeshBasicMaterial({ color: 0xff7a40, transparent: true, depthWrite: false }));
      m.position.set(-1.68, -12.5, 0);
      rig.add(m);
      return m;
    });
    this.chip = sonde.getObjectByName('chip');
    this.chip.material.emissive = new Color(0xff5a1c);
    stage.onFrame = (dt, t) => this.move(dt, t);
  }

  LABELS = {
    gps: () => ['GPS', 'GLONASS', 'Galileo', 'BeiDou'].map((name, i) => [() => this.rig.localToWorld(v.copy(this.signals[i].at)), name, { dx: i < 2 ? -34 : 34, dy: -30 }]),
    ozone: () => this.ozone ? [['Pump', -4, 122, 14, 70, -96], ['Ozone cell', -44, 34, 17, -70, 60], ['OIF411 interface', -44, 60, -22, -80, -70], ['XDATA cable', 9, 0, 113, 84, 40]].map(([text, x, y, z, dx, dy]) => [() => this.world(this.ozoneRig, this.ozoneAt(x, y, z)), text, { dx, dy }]) : [],
    temperature: () => [[this.sonde.getObjectByName('temperature'), 'Temperature sensor', { dx: 74, dy: -34 }]],
    pressure: () => [[this.sonde.userData.parts.rpm411.userData.module, 'RPM411', { dx: 96, dy: -110 }]],
    humidity: () => [[this.sonde.getObjectByName('humidity'), 'Humidity sensor', { dx: 70, dy: 66 }]],
    radio: () => [[() => this.rig.localToWorld(v.set(-1.66, -11, 0)), 'Antenna', { dx: 80, dy: 40 }]],
  };
  world(object, point) { return object.localToWorld(v.copy(point)); }

  // The ozone sounding is a large model: it comes over the network once the page is scrolled
  async loadOzone() {
    this.ozoneAsked = true;
    try {
      const { createOzone, at } = await import('./ozone.js'), o = createOzone();
      await o.userData.ready;
      this.ozoneRig.add(Stage.solid(o));
      await this.stage.renderer.compileAsync(this.stage.scene, this.stage.camera);
      this.ozoneAt = at; this.ozone = o; this.held = undefined;
    } catch (e) { console.warn(e.message); }
  }

  // ── Where the page is scrolled to ──
  target() {
    const vh = innerHeight;
    this.places ??= this.marks.map(({ el }) => {
      const r = el.getBoundingClientRect(), top = r.top + scrollY, h = r.height;
      // a section taller than the window stays from its first line to its last
      const mid = top + h / 2 - vh / 2, stay = Math.max(vh * .1, (h - vh) / 2);
      return [mid - stay, mid + stay];
    });
    const y = scrollY, p = this.places;
    for (let i = 0; i < p.length - 1; i++) {
      if (y <= p[i][1]) return i;
      if (y < p[i + 1][0]) return i + (y - p[i][1]) / (p[i + 1][0] - p[i][1]);
    }
    return p.length - 1;
  }

  // The scroll positions at which each section is in its place: one, or from the first line to the last of a tall one
  stages() {
    if (this.rests && this.places) return this.rests;
    const vh = innerHeight, end = this.glide.end;
    this.target();
    return this.rests = this.marks.map(({ el }) => {
      const r = el.getBoundingClientRect(), top = r.top + scrollY, over = r.height - vh;
      return (over > vh * .1 ? [top, top + over] : [top + (el.tagName === 'ARTICLE' ? over / 2 : Math.max(0, over / 2))].flatMap(y => [y, y])).map(y => Math.max(0, Math.min(end, y)));
    }).concat([[end, end]]);
  }

  resume() {
    if (this.running) return;
    this.running = true; this.last = 0;
    requestAnimationFrame(t => this.tick(t));
  }

  tick(ms) {
    if (this.root.classList.contains('hidden')) { this.running = false; return; }
    requestAnimationFrame(t => this.tick(t));
    if (document.hidden) { this.last = 0; return; }
    const gap = this.last ? ms - this.last : 16, dt = Math.min(.05, gap / 1000);
    this.last = ms;
    this.time += dt;
    this.glide.step(Math.min(.1, gap / 1000));

    let to = this.target();
    this.scrolled = to;
    if (calm.matches) to = Math.round(to);
    this.pos = this.pos === null || calm.matches ? to : Math.abs(to - this.pos) < .0004 ? to : mix(this.pos, to, 1 - Math.exp(-Math.min(.2, gap / 1000) * 11));       // a slow computer gets there just as fast
    if (this.rise < 1) this.rise = scrollY > 40 ? 1 : Math.min(1, this.rise + Math.min(.2, gap / 1000) / 1.9);   // the first visit starts with a climb

    const dark = document.documentElement.dataset.theme === 'dark' ? 1 : 0;
    this.night = calm.matches ? dark : clamp(this.night + Math.sign(dark - this.night) * dt / 1.9, Math.min(dark, this.night), Math.max(dark, this.night));

    const i = Math.min(Math.floor(this.pos), this.marks.length - 1), a = this.marks[i].scene, b = (this.marks[i + 1] ?? this.marks[i]).scene, k = this.pos - i;
    this.now = { a, b, k, i, held: k < .12 ? i : k > .88 ? i + 1 : -1 };
    this.altitude = mix(a.altitude, b.altitude, k);
    if (this.rise < 1) this.altitude = mix(11000, this.altitude, smooth(0, 1, this.rise));     // from 11 km, the sky below is too pale for the white words
    this.readings();
    this.drawSky(ms, gap);
  }

  readings() {
    const { t, p } = atmosphere(this.altitude), set = (id, text) => { const el = $(id); if (el.textContent !== text) el.textContent = text; };
    const alt = this.altitude < 1000 ? Math.round(this.altitude / 5) * 5 : Math.round(this.altitude / 50) * 50;
    set('hud-alt', String(alt).replace(/\B(?=(\d{3})+$)/g, ' '));
    set('hud-temp', (t - 273.15).toFixed(1).replace('-', '−'));
    set('hud-pres', p < 100 ? p.toFixed(1) : p.toFixed(0));
    $('app-switcher').classList.toggle('solid', !!(this.now.k < .5 ? this.now.a : this.now.b).away);
    document.documentElement.classList.toggle('pale', this.altitude < 8000 && this.night < .5);
    // the words come up where the model has arrived, once they are above the altitude, and leave before the sky changes, and before the menu or, on a phone, the model
    const wide = innerWidth > 720, hud = this.root.querySelector('.h-hud'), floor = wide ? hud.offsetTop : Infinity;
    const foot = Math.max(0, innerHeight - this.root.querySelector('.h-foot').getBoundingClientRect().top);
    hud.style.translate = wide ? `0 ${-foot.toFixed(1)}px` : '';     // the footer pushes it up, and on a phone the sonde
    this.pushed = 2 * foot / innerHeight;
    // Nothing lies on the readings: they leave as soon as a panel or words without room for both come near
    const own = hud.getBoundingClientRect(), near = innerHeight * .05, touches = (el, any) => { const r = el.getBoundingClientRect(); return r.top < own.bottom + near && r.bottom > own.top - 10 && (any || (r.left < own.right + 14 && r.right > own.left - 14)); };
    let covered = !!(this.now.k < .5 ? this.now.a : this.now.b).away;
    for (const [n, { el, solid }] of this.marks.entries()) {
      const far = Math.abs((calm.matches ? this.scrolled : this.pos) - n), words = far < 1 && el.tagName === 'ARTICLE' && el.lastElementChild;
      const box = words && el.getBoundingClientRect(), last = words && words.getBoundingClientRect().bottom, room = words && last - box.top + (innerHeight - box.height) / 2 < floor - 14;      // for both, once the section is in its place
      const clear = words ? Math.max(smooth(.05, .02, far), (room ? smooth(-48, 0, floor - 14 - last) : 1) * smooth(...(wide ? [36, 110] : [innerHeight * .1, innerHeight * .32]), el.firstElementChild.getBoundingClientRect().top)) : 1;
      const shown = ((calm.matches ? 1 : smooth(.52, .16, far)) * clear).toFixed(3);
      if (el.shown !== shown) { el.shown = shown; el.style.opacity = shown; }
      if (!covered && shown > .02 && touches(el, true)) covered = solid.some(x => touches(x));
    }
    hud.classList.toggle('off', covered);
  }

  drawSky(ms, gap) {
    if (!this.sky) return;
    // The clouds and the stars move slowly: 30 pictures a second are enough, 8 while nothing changes
    const key = [this.altitude.toFixed(0), this.night.toFixed(3), innerWidth, innerHeight, this.pos.toFixed(3)].join();
    const due = key === this.key ? (calm.matches ? Infinity : 125) : 30;
    if (ms - (this.drawn || 0) < due) return;
    if (key !== this.key && this.key && gap < 200) this.pace(gap);
    this.key = key; this.drawn = ms;

    const c = $('sky'), w = innerWidth, h = innerHeight, s = this.skyScale * (devicePixelRatio || 1);
    if (c.width !== Math.round(w * s) || c.height !== Math.round(h * s)) { c.width = Math.round(w * s); c.height = Math.round(h * s); }
    const { a, b, k } = this.now, fov = (w < h ? 78 : 62) * RAD, e = smooth(0, 1, this.night);
    const line = s => (w < 760 && s.below) || s.horizon;
    const horizon = mix(mix(line(a), line(b), smooth(0, 1, k)), .62, this.rise < 1 ? 1 - smooth(.3, 1, this.rise) : 0);
    this.sky.look({ altitude: this.altitude, night: e, horizon, fov, time: this.time });
  }

  // Fewer pixels in the sky for a computer that cannot keep up
  pace(gap) {
    this.lag = gap > 30 ? (this.lag || 0) + 1 : Math.max(0, (this.lag || 0) - .7);
    if (this.lag > 14 && this.skyScale > .3) { this.lag = 0; this.skyScale = Math.max(.3, this.skyScale * .72); }
  }

  // ── The model, once per frame ──
  move(dt, time) {
    if (!this.now) return;
    const { a, b, k, held } = this.now, stage = this.stage, e = smooth(.12, .88, k), at = name => mix(a[name] || 0, b[name] || 0, e);
    const narrow = innerWidth < 760;
    const [right, high, small] = narrow ? PHONE.map((d, n) => mix((a.phone || PHONE)[n], (b.phone || PHONE)[n], e)) : [mix(.4, .3, at('parachute')), 0, 1];
    stage.between(a, b, e);
    stage.shift = right; stage.lift = high + (narrow ? this.pushed || 0 : 0); stage.zoomOut = small;

    if (this.here && this.come < 1) this.come = Math.min(1, this.come + dt / 1.5);
    const sway = calm.matches ? 0 : at('sway');
    this.rig.position.y = (1 - this.come) ** 3 * -5 + at('away') * 34;
    this.rig.rotation.set(Math.sin(time * .83) * .02 * sway, Math.sin(time * .21) * .3 * sway, Math.sin(time * .67) * .034 * sway);
    this.rig.visible = at('away') < .97 && !!this.here;
    this.sonde.userData.explode(at('open'));
    for (const n of ['back', 'lowclip']) this.sonde.userData.parts[n].position.x = 10.5 * smooth(0, 1, at('open'));        // out of the way of the pressure module
    // the stick of the unwinder and the string leave the close views: the stick slides off to the back, then up
    const lifted = Math.max(at('near'), at('open'), at('ozone')), { stick } = this.sonde.userData.parts;
    stick.position.y = smooth(.25, 1, lifted) * 26; stick.position.z = -smooth(0, .5, lifted) * 5;
    this.string.position.y = this.stringAt + stick.position.y; this.string.position.z = this.stringFrom + stick.position.z;
    stick.visible = this.string.visible = lifted < .98;
    const loose = Math.max(at('open'), at('ozone'));        // without the stick nothing bends the strip
    this.sonde.userData.bend(...FLIGHT_BEND.map((x, n) => mix(x, LOOSE_BEND[n], loose)));
    this.string.visible &&= at('parachute') < .3;
    this.chute.visible = at('parachute') > .02;
    this.chute.position.y = mix(this.chuteAt + 62, this.chuteAt, at('parachute'));

    const sat = at('satellites');
    this.satellites.visible = sat > .02;
    if (sat > .02) for (const s of this.signals) {
      s.body.position.copy(s.at).multiplyScalar(2 - sat);
      s.dots.forEach((d, n) => {
        const q = calm.matches ? .2 + n * .3 : (time * .42 + s.phase + n / 3) % 1;
        d.position.lerpVectors(s.at, this.ear, q); d.material.opacity = sat * smooth(0, .1, q) * smooth(1, .93, q);
      });
    }

    // the foam box comes up behind the sonde and turns to glass, so that the pump at work can be seen
    const oz = at('ozone');
    if (!this.ozoneAsked && this.pos > 2.4) this.loadOzone();
    this.ozoneRig.visible = !!this.ozone && oz > .02;
    if (this.ozoneRig.visible) {
      this.ozoneRig.position.y = (1 - smooth(0, .72, oz)) * -62;
      this.ozone.userData.ghost(smooth(.6, .97, oz));
      this.ozone.userData.run(calm.matches ? .5 : time);
    }

    const wave = at('waves');
    this.waves.forEach((m, n) => {
      const q = calm.matches ? n / 4 : (time * .34 + n / 4) % 1;
      m.visible = wave > .02; m.scale.setScalar(.6 + q * 24); m.material.opacity = wave * (1 - q) ** 1.6 * .9;
    });
    this.chip.material.emissiveIntensity = at('heat') * (calm.matches ? 1.2 : 1 + .8 * Math.sin(time * 1.9));
    shine(stage, smooth(0, 1, this.night), this.altitude / 1000);

    if (held !== this.held) {
      this.held = held;
      stage.clearLabels();
      const name = this.marks[held]?.name;
      if (!narrow || name !== 'ozone') for (const [part, text, place] of this.LABELS[name]?.() ?? []) stage.label(part, text, narrow ? { dx: place.dx * .55, dy: place.dy * .7 } : place);
    }
  }

}

const v = new Vector3();
export let home;
export function open() { home ? home.resume() : home = new Home(); }
