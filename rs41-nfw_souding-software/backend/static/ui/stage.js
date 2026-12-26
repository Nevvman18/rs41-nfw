// A stage for the 3D models: renderer, light, camera moves, turning with a finger or the mouse
// and labels that follow a part. It draws only while it is on the screen.

import {
  BackSide, Color, DirectionalLight, MathUtils, Mesh, NeutralToneMapping, PCFShadowMap, PerspectiveCamera, PMREMGenerator, Scene,
  ShaderMaterial, SphereGeometry, Vector3, WebGLRenderer,
} from '../vendor/three/three.js';

export const calm = matchMedia('(prefers-reduced-motion: reduce)');
const ease = t => t < .5 ? 4 * t * t * t : 1 - (-2 * t + 2) ** 3 / 2;

// What surrounds the model and is mirrored in it: a sky, a horizon, the ground and one large soft
// lamp, as in a photo studio. Colours are linear and may be brighter than 1.
const AROUND = `varying vec3 vDir; uniform vec3 zenith, sky, horizon, ground, sunAt, sunColor, lampAt, lampColor; uniform float haze;
void main() {
  vec3 v = normalize(vDir), c;
  if (v.y > 0.) c = mix(horizon, mix(sky, zenith, smoothstep(.05, .8, v.y)), smoothstep(0., haze, v.y));
  else {                                                   // streaks on the ground, for the mirror of the boom
    vec2 q = v.xz / (.18 - v.y); float s = .5 + .5 * sin(q.x * 2.4 + 1.1 + 1.2 * sin(q.y * 1.9 + .4));
    c = mix(horizon, ground * mix(.6, 1.4, s * s), smoothstep(0., .2, -v.y));
  }
  float s = dot(v, sunAt); c += sunColor * (6. * smoothstep(.988, .996, s) + .25 * pow(max(s, 0.), 30.));
  vec3 right = normalize(cross(vec3(0., 1., 0.), lampAt)), up = cross(lampAt, right); float f = dot(v, lampAt);
  vec2 p = vec2(dot(v, right), dot(v, up)) / max(f, 1e-3);
  c += lampColor * step(0., f) * smoothstep(.62, .5, abs(p.x)) * smoothstep(1.7, 1.4, abs(p.y));
  gl_FragColor = vec4(c, 1.);
}`;

export class Stage {
  // turn: let the visitor turn the model. Throws when the browser has no WebGL.
  constructor(host, { fov = 30, turn = true, shadows = true } = {}) {
    this.host = host;
    const r = this.renderer = new WebGLRenderer({ antialias: true, alpha: true, powerPreference: 'high-performance' });
    r.toneMapping = NeutralToneMapping;
    r.shadowMap.enabled = shadows;
    r.shadowMap.type = PCFShadowMap;
    r.domElement.className = 'stage-canvas';
    this.labels = document.createElement('div');
    this.labels.className = 'stage-labels';
    host.append(r.domElement, this.labels);

    this.scene = new Scene();
    const at = (...v) => ({ value: new Vector3(...v).normalize() }), color = (...v) => ({ value: new Color(...v) });
    this.around = new Mesh(new SphereGeometry(10, 48, 32), new ShaderMaterial({ side: BackSide, depthWrite: false, fragmentShader: AROUND,
      vertexShader: 'varying vec3 vDir; void main() { vDir = position; gl_Position = projectionMatrix * modelViewMatrix * vec4(position, 1.); }',
      uniforms: { zenith: color(.5, .56, .64), sky: color(.72, .78, .86), horizon: color(1, 1, 1), ground: color(.36, .37, .4), haze: { value: .3 },
        sunAt: at(.7, .5, .5), sunColor: color(0, 0, 0), lampAt: at(-.8, .35, .5), lampColor: color(1.4, 1.4, 1.4) } }));
    this.pmrem = new PMREMGenerator(r);
    this.sun = new DirectionalLight(0xfff4e6, 2.6);
    this.sun.position.set(16, 20, 22);
    this.sun.castShadow = shadows;
    this.sun.shadow.mapSize.set(2048, 2048);
    Object.assign(this.sun.shadow.camera, { left: -16, right: 16, top: 22, bottom: -22, near: 1, far: 90 });
    this.sun.shadow.bias = -.0006;
    this.sun.shadow.normalBias = .03;
    this.sun.shadow.radius = 5; this.sun.shadow.intensity = .5;      // soft: they only show what lies over what
    this.scene.add(this.sun);
    this.scene.environmentIntensity = .72;
    this.surround();

    this.camera = new PerspectiveCamera(fov, 1, .5, 4000);
    this.from = { eye: new Vector3(0, 0, 50), look: new Vector3() };
    this.to = { eye: this.from.eye.clone(), look: new Vector3() };
    this.moved = this.moveTime = 1;
    this.yaw = this.pitch = this.vYaw = this.vPitch = 0;
    this.zoom = 1;
    this.shift = this.lift = 0;           // -1..1: moves the picture right and up, to make room for text
    this.pins = [];
    this.time = 0;
    this.onFrame = null;
    this.quality = Math.min(devicePixelRatio || 1, 2);
    this.slow = 0;
    this.lazy = false;                    // true: stop drawing while nothing moves; onFrame says so by returning false

    if (turn) this._listen();
    new ResizeObserver(() => this._size()).observe(host);
    new IntersectionObserver(([e]) => { this.visible = e.isIntersecting; this._wake(); }).observe(host);
    document.addEventListener('visibilitychange', () => this._wake());
    this._size();
  }

  // Change what surrounds the model: any of the uniforms of AROUND, colours as [r, g, b]
  surround(values = {}) {
    const u = this.around.material.uniforms;
    for (const [name, v] of Object.entries(values)) {
      const target = u[name].value;
      if (target.isColor) target.setRGB(...v); else if (target.isVector3) target.set(...v).normalize(); else u[name].value = v;
    }
    this.studio ??= new Scene().add(this.around);
    const old = this.map;
    this.map = this.pmrem.fromScene(this.studio, 0, .1, 100);
    this.scene.environment = this.map.texture;
    old?.dispose();
  }

  _listen() {
    const el = this.renderer.domElement, held = new Map();
    let spread = 0;
    el.style.touchAction = 'pan-y';
    el.addEventListener('pointerdown', e => { this._wake(); held.set(e.pointerId, e); el.setPointerCapture(e.pointerId); el.classList.add('held'); spread = 0; });
    el.addEventListener('pointermove', e => {
      const was = held.get(e.pointerId);
      if (!was) return;
      held.set(e.pointerId, e);
      if (held.size === 2) {
        const [a, b] = [...held.values()], d = Math.hypot(a.clientX - b.clientX, a.clientY - b.clientY);
        if (spread) this.zoom = MathUtils.clamp(this.zoom * d / spread, .6, 2.6);
        spread = d;
        return;
      }
      const k = 4.2 / el.clientHeight;
      this.vYaw = (e.clientX - was.clientX) * k; this.vPitch = (e.clientY - was.clientY) * k;
      this.yaw += this.vYaw; this.pitch = MathUtils.clamp(this.pitch + this.vPitch, -1.3, 1.3);
      this.touched = true;
    });
    const up = e => { held.delete(e.pointerId); spread = 0; if (!held.size) el.classList.remove('held'); };
    el.addEventListener('pointerup', up);
    el.addEventListener('pointercancel', up);
    el.addEventListener('wheel', e => {
      if (!this.wheel && !e.ctrlKey) return;
      e.preventDefault();
      this.zoom = MathUtils.clamp(this.zoom * Math.exp(-e.deltaY * .0012), .6, 2.6);
    }, { passive: false });
    el.addEventListener('dblclick', () => this.recenter());
    this.held = held;
  }

  recenter() { this._wake(); this.back = { yaw: Math.atan2(Math.sin(this.yaw), Math.cos(this.yaw)), pitch: this.pitch, zoom: this.zoom, at: this.time }; this.vYaw = this.vPitch = 0; }

  // Fly the camera to eye, looking at look; both are [x, y, z]
  view(eye, look, seconds = 1.6) {
    this.mix = undefined;
    const now = this._place(new Vector3(), new Vector3());
    this.from.eye.copy(now.eye); this.from.look.copy(now.look);
    this.to.eye.set(...eye); this.to.look.set(...look);
    this.moveTime = calm.matches ? 0 : seconds;
    this.moved = 0;
    if (this.yaw || this.pitch || this.zoom !== 1) this.recenter();
    if (!this.moveTime) { this.yaw = this.pitch = 0; this.zoom = 1; this.back = null; }
    this._wake();
  }

  // Put the camera between two views, k from 0 to 1: for a page that is scrolled
  between(a, b, k) {
    this.from.eye.set(...a.eye); this.from.look.set(...a.look);
    this.to.eye.set(...b.eye); this.to.look.set(...b.look);
    this.mix = k;
  }

  _place(eye, look) {
    const k = this.mix ?? (this.moveTime ? ease(Math.min(1, this.moved / this.moveTime)) : 1);
    look.lerpVectors(this.from.look, this.to.look, k);
    // turn around the target instead of flying through the model
    const a = this.from.eye.clone().sub(this.from.look), b = this.to.eye.clone().sub(this.to.look);
    const ya = Math.atan2(a.x, a.z), yb = Math.atan2(b.x, b.z), la = a.length(), lb = b.length();
    const pa = Math.asin(a.y / la), pb = Math.asin(b.y / lb), dy = Math.atan2(Math.sin(yb - ya), Math.cos(yb - ya));
    const y = ya + dy * k, p = pa + (pb - pa) * k, l = la * (lb / la) ** k;
    eye.set(Math.sin(y) * Math.cos(p), Math.sin(p), Math.cos(y) * Math.cos(p)).multiplyScalar(l).add(look);
    return { eye, look };
  }

  // A label at a part. at: Object3D or a function that returns a Vector3 in the scene.
  label(at, html, { dx = 60, dy = -40 } = {}) {
    const el = document.createElement('div');
    el.className = 'stage-label';
    el.innerHTML = '<svg><path/><circle r="4"/></svg><span></span>';
    el.lastChild.append(...(Array.isArray(html) ? html : [html]));
    this.labels.append(el);
    const pin = { el, at, dx, dy, path: el.querySelector('path'), dot: el.querySelector('circle'), text: el.lastChild };
    this.pins.push(pin);
    requestAnimationFrame(() => el.classList.add('on'));
    return pin;
  }

  clearLabels() {
    for (const { el } of this.pins) { el.classList.remove('on'); setTimeout(() => el.remove(), 300); }
    this.pins = [];
  }

  _size() {
    const w = this.host.clientWidth, h = this.host.clientHeight;
    if (!w || !h) return;
    this.renderer.setPixelRatio(this.quality);
    this.renderer.setSize(w, h, false);
    this.camera.aspect = w / h;
    this._wake(true);
  }

  // Everything that is still hidden is drawn once: what appears later must not make a movement stop while it is prepared
  warm() {
    const hidden = [], culled = [];
    this.scene.traverse(o => { if (!o.visible) { hidden.push(o); o.visible = true; } if (o.frustumCulled) { culled.push(o); o.frustumCulled = false; } });
    this.renderer.setScissorTest(true); this.renderer.setScissor(0, 0, 1, 1);
    this.renderer.render(this.scene, this.camera);
    this.renderer.setScissorTest(false);
    for (const o of hidden) o.visible = false;
    for (const o of culled) o.frustumCulled = true;
    this._wake(true);
  }

  _wake(once) {
    if (this.running) return;
    if ((this.visible || once) && !document.hidden) { this.running = true; this.last = 0; requestAnimationFrame(t => this._frame(t)); }
  }

  _frame(ms) {
    if ((!this.visible && this.last) || !this.host.clientWidth || document.hidden || this.dead) { this.running = false; return; }
    const dt = this.last ? Math.min(.05, (ms - this.last) / 1000) : 0;
    if (this.last) this._watch(ms - this.last);
    this.last = ms;
    this.time += dt; this.moved += dt;

    if (!this.held?.size) {
      this.yaw += this.vYaw *= .93; this.pitch = MathUtils.clamp(this.pitch + (this.vPitch *= .9), -1.3, 1.3);
    }
    if (this.back) {
      const k = Math.min(1, (this.time - this.back.at) / .9), e = 1 - ease(k);
      this.yaw = this.back.yaw * e; this.pitch = this.back.pitch * e; this.zoom = 1 + (this.back.zoom - 1) * e;
      if (k === 1) this.back = null;
    }
    const lively = this.onFrame?.(dt, this.time);

    const { eye, look } = this._place(this.camera.position, this._look ??= new Vector3());
    const v = eye.clone().sub(look), l = v.length() / this.zoom, p = MathUtils.clamp(Math.asin(v.y / v.length()) + this.pitch, -1.5, 1.5), y = Math.atan2(v.x, v.z) - this.yaw;
    // a narrow stage steps back, so that the model still fits
    const fit = Math.max(1, .82 / this.camera.aspect) * (this.zoomOut || 1);
    eye.set(Math.sin(y) * Math.cos(p), Math.sin(p), Math.cos(y) * Math.cos(p)).multiplyScalar(l * fit).add(look);
    this.camera.lookAt(look);
    const w = this.host.clientWidth, h = this.host.clientHeight;
    this.camera.setViewOffset(w, h, -this.shift * w / 2, this.lift * h / 2, w, h);
    this.renderer.render(this.scene, this.camera);
    this._labels(w, h);
    if (this.lazy && lively === false && !this.held?.size && !this.back && this.moved >= this.moveTime && Math.abs(this.vYaw) + Math.abs(this.vPitch) < 1e-4) { this.running = false; return; }
    requestAnimationFrame(t => this._frame(t));
  }

  _labels(w, h) {
    if (!w || !h) return;
    const v = this._v ??= new Vector3();
    for (const p of this.pins) {
      if (typeof p.at === 'function') v.copy(p.at()); else p.at.getWorldPosition(v);
      v.project(this.camera);
      const x = (v.x + 1) / 2 * w, y = (1 - v.y) / 2 * h, tw = p.text.offsetWidth, th = p.text.offsetHeight;
      let tx = x + p.dx, ty = y + p.dy;
      const left = p.dx < 0;
      if (left) tx = Math.max(8, tx - tw); else tx = Math.min(w - tw - 8, tx);
      ty = MathUtils.clamp(ty, th / 2 + 8, h - th / 2 - 8);
      const ex = left ? tx + tw + 6 : tx - 6;
      p.text.style.transform = `translate(${tx}px, ${ty - th / 2}px)`;
      const above = x > tx - 20 && x < tx + tw + 20;      // pushed back by the edge of the screen, the label is over its part
      p.path.setAttribute('d', above ? `M${x} ${y} V${ty + Math.sign(y - ty) * th / 2}` : `M${x} ${y} L${ex + (left ? 14 : -14)} ${ty} H${ex}`);
      p.dot.setAttribute('cx', x); p.dot.setAttribute('cy', y);
      p.el.style.visibility = v.z < 1 && x > -50 && x < w + 50 ? '' : 'hidden';
    }
  }

  // Draws fewer pixels on a computer that cannot keep up.
  _watch(ms) {
    this.slow = ms > 34 ? this.slow + 1 : Math.max(0, this.slow - .5);
    if (this.slow > 24 && this.quality > .75) { this.slow = 0; this.quality = Math.max(.75, this.quality * .75); this.renderer.setPixelRatio(this.quality); this.renderer.setSize(this.host.clientWidth, this.host.clientHeight, false); }
  }

  // Shadows for everything in a model, but none on the white parts, see shaded() in models.js
  static solid(object) {
    object.traverse(o => { if (o.isMesh && !o.material.transparent) { o.castShadow = true; o.receiveShadow = !o.material.userData.even; } });
    return object;
  }

  destroy() {
    this.dead = true;
    this.renderer.dispose();
    this.renderer.forceContextLoss();
    this.renderer.domElement.remove();
    this.labels.remove();
  }
}
