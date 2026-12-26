// The sky behind the home page, computed for the altitude of the balloon: light scattered by air,
// aerosol and ozone and the curved horizon over a soft layer of cloud, and hills in the mist near
// the ground. Everything is out of focus on purpose: the sonde is what the eye should find. The physics follows
// S. Hillaire, "A Scalable and Production Ready Sky and Atmosphere Rendering Technique" (2020).
// Lengths are in kilometres.

const COMMON = `#version 300 es
precision highp float; precision highp sampler2D;
const float PI = 3.14159265, Rg = 6360., Top = 100.;
const vec3 RAY = vec3(5.802, 13.558, 33.1) * 1e-3, OZO = vec3(.650, 1.881, .085) * 1e-3;
const float MIE = 3.996e-3, MIE_ABS = .44e-3;
void air(float h, out vec3 ray, out float mie, out vec3 ext) {
  ray = RAY * exp(-h / 8.); mie = MIE * exp(-h / 1.2);
  ext = ray + mie * (1. + MIE_ABS / MIE) + OZO * max(0., 1. - abs(h - 25.) / 15.);
}
// Distance from height h along a ray with vertical component y to the sphere at height a, or -1.
float reach(float h, float y, float a) {
  float b = (Rg + h) * y, c = (h - a) * (2. * Rg + h + a), q = b * b - c;
  if (q < 0.) return -1.;
  q = sqrt(q);
  return -b - q > 0. ? -b - q : (-b + q > 0. ? -b + q : -1.);
}
float heightAt(float h, float y, float t) { float r = Rg + h; return sqrt(max(0., r * r + t * t + 2. * r * y * t)) - Rg; }
vec2 toLut(float h, float y) {
  float H = sqrt(Top * (2. * Rg + Top)), rho = sqrt(max(0., h * (2. * Rg + h)));
  float d = max(0., -(Rg + h) * y + sqrt(max(0., (Rg + h) * (Rg + h) * (y * y - 1.) + (Rg + Top) * (Rg + Top))));
  float lo = Top - h, hi = rho + H;
  return vec2((d - lo) / (hi - lo), rho / H);
}
uniform sampler2D uT, uM;
vec3 sunlight(float h, float y) {
  float dip = -sqrt(max(0., h * (2. * Rg + h))) / (Rg + h);
  return texture(uT, toLut(h, y)).rgb * smoothstep(-.0045, .0045, y - dip);
}
vec3 multi(float h, float y) { return texture(uM, vec2(y * .5 + .5, h / Top)).rgb; }
float hash(vec2 p) { vec3 q = fract(vec3(p.xyx) * .1031); q += dot(q, q.yzx + 33.33); return fract((q.x + q.y) * q.z); }
in vec2 uv; out vec4 o;
`;

const TRANSMITTANCE = `
void main() {
  float H = sqrt(Top * (2. * Rg + Top)), rho = H * uv.y, h = sqrt(rho * rho + Rg * Rg) - Rg;
  float lo = Top - h, hi = rho + H, d = lo + uv.x * (hi - lo);
  float y = d == 0. ? 1. : clamp((H * H - rho * rho - d * d) / (2. * (Rg + h) * d), -1., 1.);
  vec3 depth = vec3(0.), ray, ext; float mie;
  for (int i = 0; i < 48; i++) { air(heightAt(h, y, (float(i) + .5) / 48. * d), ray, mie, ext); depth += ext * d / 48.; }
  o = vec4(exp(-depth), 1.);
}`;

const MULTIPLE = `
void main() {
  float sy = uv.x * 2. - 1., h = max(.01, uv.y * Top);
  vec3 L = vec3(0.), F = vec3(0.), sun = vec3(sqrt(max(0., 1. - sy * sy)), sy, 0.);
  for (int i = 0; i < 8; i++) for (int j = 0; j < 8; j++) {
    float ph = 2. * PI * (float(i) + .5) / 8., y = 1. - 2. * (float(j) + .5) / 8., s = sqrt(1. - y * y);
    vec3 d = vec3(s * cos(ph), y, s * sin(ph));
    float g = reach(h, y, 0.), t = g > 0. ? g : reach(h, y, Top), dt = t / 20.;
    vec3 T = vec3(1.), ray, ext; float mie;
    for (int k = 0; k < 20; k++) {
      float x = (float(k) + .3) * dt, hh = heightAt(h, y, x);
      float r = Rg + hh, up = (dot(d, sun) * x + (Rg + h) * sy) / r;
      air(max(0., hh), ray, mie, ext);
      vec3 sc = ray + mie, st = exp(-ext * dt), in1 = (sc - sc * st) / ext;
      L += T * in1 * sunlight(max(0., hh), up) / (4. * PI) / 64.; F += T * in1 / 64.; T *= st;
    }
    if (g > 0.) { float up = (dot(d, sun) * t + (Rg + h) * sy) / Rg; L += T * .3 / PI * max(0., up) * sunlight(0., up) / 64.; }
  }
  o = vec4(L * 4. * PI / 4. / PI / (1. - F) , 1.);
}`;

const VIEW = `
uniform float uH, uSun;
void main() {
  float dip = sqrt(uH * (2. * Rg + uH)) / (Rg + uH), beta = acos(dip), hor = PI - beta;
  float a = uv.y < .5 ? hor * (1. - (1. - 2. * uv.y) * (1. - 2. * uv.y)) : hor + beta * (2. * uv.y - 1.) * (2. * uv.y - 1.);
  float y = cos(a), s = sin(a), cphi = 1. - 2. * uv.x * uv.x;
  vec3 d = vec3(s * cphi, y, s * sqrt(max(0., 1. - cphi * cphi))), sun = vec3(cos(uSun), sin(uSun), 0.);
  float g = uv.y < .5 ? -1. : reach(uH, y, 0.), t = g > 0. ? g : reach(uH, y, Top), c = dot(d, sun);
  float pr = 3. / 16. / PI * (1. + c * c), pm = .1196 * .36 * (1. + c * c) / (2.64 * pow(max(1e-4, 1.64 - 1.6 * c), 1.5)) * 1.0;
  vec3 L = vec3(0.), T = vec3(1.), ray, ext; float mie, x0 = 0.;
  const int N = 36;
  for (int k = 0; k < N; k++) {
    float f = float(k + 1) / float(N), x1 = t * f * f, dt = x1 - x0, x = x0 + .4 * dt; x0 = x1;
    float hh = max(0., heightAt(uH, y, x)), up = (c * x + (Rg + uH) * sun.y) / (Rg + hh);
    air(hh, ray, mie, ext);
    vec3 S = sunlight(hh, up) * (ray * pr + mie * pm) + multi(hh, up) * (ray + mie), st = exp(-ext * dt);
    L += T * (S - S * st) / ext; T *= st;
  }
  o = vec4(L, 1.);
}`;

const SCREEN = `
uniform sampler2D uV; uniform vec2 uRes; uniform float uH, uSun, uAz, uPitch, uFov, uTime, uExp, uStars;
float vnoise(vec2 p) {
  vec2 i = floor(p), f = fract(p); f = f * f * f * (f * (f * 6. - 15.) + 10.);
  return mix(mix(hash(i), hash(i + vec2(1, 0)), f.x), mix(hash(i + vec2(0, 1)), hash(i + 1.), f.x), f.y);
}
// Broad shapes only. blur is the size of the smallest detail in units of p.
float soft(vec2 p, float blur) {
  float s = 0., a = .5; mat2 m = mat2(1.6, 1.2, -1.2, 1.6);
  for (int i = 0; i < 4; i++) { s += a * mix(.5, vnoise(p), smoothstep(1.4, .35, blur)); p = m * p + 17.; blur *= 2.; a *= .5; }
  return s / .9375;
}
vec3 skyAt(vec3 d, vec3 sun, bool ground) {
  float dip = sqrt(uH * (2. * Rg + uH)) / (Rg + uH), beta = acos(dip), hor = PI - beta, a = acos(clamp(d.y, -1., 1.)), v;
  if (!ground) v = .5 - .5 * sqrt(max(0., 1. - a / hor)); else v = .5 + .5 * sqrt(max(0., (a - hor) / beta));
  v = ground ? max(v, .5 + .5 / 144.) : min(v, .5 - .5 / 144.);
  vec2 q = normalize(d.xz + 1e-6), w = normalize(sun.xz + 1e-6);
  return texture(uV, vec2(sqrt(max(0., .5 - .5 * dot(q, w))), v)).rgb;
}
vec3 between(float h, float y, float a, float t) {       // transmittance from the camera to a point at height a
  float up = ((Rg + h) * y + t) / (Rg + a);
  vec3 q = y > 0. ? texture(uT, toLut(h, y)).rgb / max(texture(uT, toLut(a, up)).rgb, 1e-5)
                  : texture(uT, toLut(a, -up)).rgb / max(texture(uT, toLut(h, -y)).rgb, 1e-5);
  return min(vec3(1.), q);
}
vec3 aces(vec3 x) { return clamp(x * (2.51 * x + .03) / (x * (2.43 * x + .59) + .14), 0., 1.); }

void main() {
  vec2 p = (gl_FragCoord.xy - .5 * uRes) / uRes.y; float f = .5 / tan(uFov * .5), cp = cos(uPitch), sp = sin(uPitch);
  vec3 d = normalize(vec3(p.x, p.y * cp + f * sp, f * cp - p.y * sp));
  vec3 sun = vec3(cos(uSun) * sin(uAz), sin(uSun), cos(uSun) * cos(uAz));
  float px = 1. / (uRes.y * f), g = reach(uH, d.y, 0.), day = smoothstep(-.12, .12, sun.y);
  float dip = -sqrt(uH * (2. * Rg + uH)) / (Rg + uH), edge = d.y - dip;                 // height over the horizon
  vec3 skyLight = multi(.1, sun.y) * 4., sunGround = sunlight(.05, max(sun.y, 0.)) * max(sun.y, 0.), glow = skyAt(normalize(vec3(d.x, dip + .004, d.z)), sun, false);

  // below the horizon: the sea far down, under broad and soft streaks of cloud
  vec3 under = vec3(0.);
  if (g > 0.) {
    vec2 q = d.xz * g + vec2(311. + uTime * .02, 87.); float size = g * .03 / max(.05, -d.y), low = smoothstep(13., 4., uH);
    float n = soft(q * vec2(.009, .024), size * .017), wisps = soft(q * vec2(.045, .12) + 9., size * .08);
    float cover = smoothstep(mix(.40, .16, low), .80, n * (.86 + .28 * wisps));
    vec3 albedo = mix(mix(vec3(.008, .028, .070), vec3(.30, .37, .46), low), vec3(.36, .50, .70), cover * .82);
    under = skyAt(d, sun, true) + between(uH, d.y, 0., g) * albedo * (sunGround * 1.05 + skyLight) / PI;
  }
  vec3 over = skyAt(d, sun, false);
  // the eye of a camera spreads the light of the bright edge a little
  over += glow * (.055 * exp(-max(edge, 0.) / .05) + .018 * exp(-max(edge, 0.) / .19));
  vec3 stars = vec3(0.);
  if (uStars > .01 && d.y > -.2) {
    float seen = smoothstep(.02, .0, dot(over, vec3(.3, .6, .1))) * uStars;
    vec2 s = vec2(atan(d.x, d.z), asin(d.y)) * 95., k = floor(s); float r = hash(k + 3.), w = max(px * 62., .010);
    vec2 v = s - k - .2 - .6 * vec2(hash(k + 11.), hash(k + 29.));
    float mag = (pow(max(0., (r - .972) / .028), 5.) * .9 + .035 * step(.972, r)) * smoothstep(.02, .45, edge);
    stars = seen * exp(-dot(v, v) / (w * w)) * mag * mix(vec3(1., .88, .78), vec3(.82, .90, 1.), hash(k + 5.));
  }
  float focus = .0016 + .010 * smoothstep(9., 1., uH);                                       // the edge is sharper from high up
  vec3 L = g > 0. ? mix(under, over, smoothstep(-focus, 0., edge)) : over;

  // in the cloud everything is one soft light
  float cloud = smoothstep(.75, .0, abs(uH - 2.45));
  vec3 inside = (dot(sunlight(2.3, sun.y) * day * .30, vec3(.333)) * vec3(.93, 1.0, 1.08) + skyLight * .9) * (.27 + .09 * d.y + .07 * (soft(p * 1.3 + uTime * .02, 0.) - .5));
  L = mix(L, inside, cloud * .92); stars *= 1. - cloud;

  // hills in the mist around the launch site; they sink below the horizon as the balloon climbs
  float show = smoothstep(1.3, .30, uH);
  if (show > 0.) {
    float az = atan(d.x, d.z), el = d.y / max(.05, length(d.xz)); vec3 mist = skyAt(normalize(vec3(d.x, .05, d.z)), sun, false), E = sunGround * .9 + skyLight;
    // after sunset the valleys lie in the blue light from above, only the sky behind them glows
    vec3 blue = skyAt(normalize(vec3(d.x, .75, d.z)), sun, false) * vec3(.62, .86, 1.2); mist = mix(mist * .16 + blue * .62, mist, day);
    for (int i = 0; i < 5; i++) {
      float k = float(i), D = 34. / pow(1.95, k), H = (.62 - .10 * k) * pow(soft(vec2(az * (2.1 + k * 1.05) + k * 13., k * 7.), .0), 1.4) * (.6 + .4 * smoothstep(0., 3., 4. - k));
      float line = (H - uH) / D - D / (2. * Rg), blur = .0016 + .0012 * k, m = smoothstep(-blur, blur, line - el) * show;
      if (m <= 0.) continue;
      vec3 hill = mix(vec3(.040, .062, .052), vec3(.022, .034, .030), k / 4.) * E / PI * 2.4;
      float fog = mix(.93, .30, k / 4.); fog = mix(fog, min(.97, fog + .30), smoothstep(0., .055, line - el));                  // mist lies in the valleys
      L = mix(L, mix(hill, mist * mix(.92, .74, k / 4.), fog), m);
    }
  }
  vec3 o1 = pow(aces(L * uExp), vec3(1. / 2.2));
  float grey = dot(o1, vec3(.25, .55, .2));                                                  // a quieter dusk: less red, a little blue
  float high = max(smoothstep(.02, .34, edge), .85 * smoothstep(.002, -.03, edge)) * smoothstep(12., 3., uH);                          // near the ground the blue hour, higher up black sky
  o1 = mix(o1, mix(vec3(grey) * mix(vec3(.84, .96, 1.22), vec3(.52, .86, 1.62), high), o1, mix(.52, .12, high)), (1. - day) * .9);
  o1 += (1. - o1) * pow(aces(stars), vec3(1. / 2.2));
  o1 *= 1. - .16 * smoothstep(.45, 1.15, length(p * vec2(.75, 1.)));
  o = vec4(o1 + (hash(gl_FragCoord.xy + fract(uTime) * 61.) + hash(gl_FragCoord.yx + 17.) - 1.) / 255., 1.);
}`;

const VERTEX = `#version 300 es
out vec2 uv; void main() { uv = vec2(gl_VertexID == 1 ? 2. : 0., gl_VertexID == 2 ? 2. : 0.); gl_Position = vec4(uv * 2. - 1., 0., 1.); }`;

export class Sky {
  // Throws when the browser cannot do it; the page then keeps its painted background.
  constructor(canvas) {
    const gl = canvas.getContext('webgl2', { alpha: false, antialias: false, powerPreference: 'low-power' });
    if (!gl || !gl.getExtension('EXT_color_buffer_float')) throw new Error('WebGL 2 is not available');
    this.gl = gl;
    this.canvas = canvas;
    this.programs = Object.fromEntries(Object.entries({ TRANSMITTANCE, MULTIPLE, VIEW, SCREEN }).map(([n, src]) => [n, this._program(src)]));
    this.air = this._target(256, 64);
    this.multi = this._target(32, 32);
    this.view = this._target(192, 144);
    this._pass('TRANSMITTANCE', this.air, {});
    this._pass('MULTIPLE', this.multi, {});
  }

  _program(source) {
    const gl = this.gl, p = gl.createProgram();
    for (const [type, text] of [[gl.VERTEX_SHADER, VERTEX], [gl.FRAGMENT_SHADER, COMMON + source]]) {
      const s = gl.createShader(type);
      gl.shaderSource(s, text); gl.compileShader(s); gl.attachShader(p, s);
      if (!gl.getShaderParameter(s, gl.COMPILE_STATUS) && !gl.isContextLost()) throw new Error(gl.getShaderInfoLog(s));
    }
    gl.linkProgram(p);
    return { p, at: {} };
  }

  _target(w, h) {
    const gl = this.gl, tex = gl.createTexture(), fb = gl.createFramebuffer();
    gl.bindTexture(gl.TEXTURE_2D, tex);
    gl.texStorage2D(gl.TEXTURE_2D, 1, gl.RGBA16F, w, h);
    for (const [k, v] of [[gl.TEXTURE_MIN_FILTER, gl.LINEAR], [gl.TEXTURE_MAG_FILTER, gl.LINEAR],
      [gl.TEXTURE_WRAP_S, gl.CLAMP_TO_EDGE], [gl.TEXTURE_WRAP_T, gl.CLAMP_TO_EDGE]]) gl.texParameteri(gl.TEXTURE_2D, k, v);
    gl.bindFramebuffer(gl.FRAMEBUFFER, fb);
    gl.framebufferTexture2D(gl.FRAMEBUFFER, gl.COLOR_ATTACHMENT0, gl.TEXTURE_2D, tex, 0);
    return { tex, fb, w, h };
  }

  _pass(name, target, values) {
    const gl = this.gl, { p, at } = this.programs[name];
    gl.useProgram(p);
    gl.bindFramebuffer(gl.FRAMEBUFFER, target ? target.fb : null);
    gl.viewport(0, 0, target ? target.w : this.canvas.width, target ? target.h : this.canvas.height);
    const at_ = n => at[n] ??= gl.getUniformLocation(p, n);
    [['uT', this.air], ['uM', this.multi], ['uV', this.view]].forEach(([n, t], i) => {
      gl.activeTexture(gl.TEXTURE0 + i);
      gl.bindTexture(gl.TEXTURE_2D, t && t !== target ? t.tex : null);
      gl.uniform1i(at_(n), i);
    });
    for (const n in values) Array.isArray(values[n]) ? gl.uniform2fv(at_(n), values[n]) : gl.uniform1f(at_(n), values[n]);
    gl.drawArrays(gl.TRIANGLES, 0, 3);
  }

  // altitude in metres; angles in radians: sun above the horizon and to the right of the view, pitch of the camera
  render({ altitude, sun, azimuth, pitch, fov, exposure, stars = 0, time = 0 }) {
    const uH = Math.max(.002, altitude / 1000);
    this._pass('VIEW', this.view, { uH, uSun: sun });
    this._pass('SCREEN', null, { uH, uSun: sun, uAz: azimuth, uPitch: pitch, uFov: fov, uTime: time, uExp: exposure, uStars: stars,
      uRes: [this.canvas.width, this.canvas.height] });
  }

  // The sky as a camera sees it that exposes for the altitude. night: 0 = day, 1 = dusk; horizon: how far
  // down the picture it lies, 0..1; fov: in radians
  look({ altitude, night, horizon, fov, time }) {
    const km = altitude / 1000, sun = mix(28, mix(-4.6, -5.6, smooth(1, 14, km)), night), dip = Math.acos(6360 / (6360 + km));
    const n = Math.max(1, EXPOSURE.findIndex(([h]) => km >= h)), [h0, e0] = EXPOSURE[n - 1], [h1, e1] = EXPOSURE[n], day = e0 * (e1 / e0) ** clamp((h0 - km) / (h0 - h1));
    const nightly = 26 + 64 * smooth(12, 0, km), dim = clamp((6 - sun) / 10.6);
    this.render({ altitude, sun: sun * RAD, azimuth: mix(-52, -24, night) * RAD, fov, pitch: Math.atan((2 * horizon - 1) * Math.tan(fov / 2)) - dip,
      exposure: day * (nightly / day) ** dim, stars: smooth(-1.5, -5, sun), time });
  }
}

const RAD = Math.PI / 180;
const clamp = (x, a = 0, b = 1) => Math.min(b, Math.max(a, x)), mix = (a, b, k) => a + (b - a) * k;
const smooth = (a, b, x) => { const t = clamp((x - a) / (b - a)); return t * t * (3 - 2 * t); };

// Exposure of the sky by day, for the altitude in km: the way down leads from black space to a pale sky
const EXPOSURE = [[31, 4.6], [20.5, 4.8], [11, 5.2], [5.5, 16], [2.55, 13], [1.5, 13], [0, 13]];

// What the model stands in, from high up to the ground, by day and at dusk (see Stage.surround)
const DAY = [
  { km: 31, key: 3.3, zenith: [.004, .006, .014], sky: [.012, .03, .09], horizon: [.75, 1, 1.45], ground: [.42, .5, .62], haze: .12, sunColor: [2, 1.9, 1.7], lampColor: [.8, .95, 1.25] },
  { km: 11, key: 3.1, zenith: [.02, .05, .15], sky: [.08, .2, .5], horizon: [.9, 1.1, 1.35], ground: [.5, .56, .66], haze: .3, sunColor: [2, 1.9, 1.7], lampColor: [.8, .92, 1.15] },
  { km: 3, key: 2.6, zenith: [.2, .34, .6], sky: [.42, .6, .92], horizon: [1.1, 1.2, 1.3], ground: [.5, .55, .62], haze: .5, sunColor: [2, 1.9, 1.75], lampColor: [.7, .8, .95] },
  { km: 0, key: 2.4, zenith: [.34, .48, .76], sky: [.58, .74, 1], horizon: [1.1, 1.15, 1.2], ground: [.26, .29, .28], haze: .6, sunColor: [2, 1.9, 1.75], lampColor: [.6, .7, .8] },
];
const DUSK = [
  { km: 31, key: 2.9, zenith: [.004, .006, .014], sky: [.012, .018, .05], horizon: [.62, .5, .52], ground: [.09, .11, .16], haze: .1, sunColor: [2, 1.5, 1.1], lampColor: [.62, .72, .95] },
  { km: 0, key: 2.6, zenith: [.02, .03, .07], sky: [.05, .07, .16], horizon: [.56, .47, .48], ground: [.08, .09, .12], haze: .4, sunColor: [1.9, 1.45, 1.05], lampColor: [.55, .64, .85] },
];

// The light on the models of a Stage comes from the same sky: the dark above, the bright edge, the ground
export function shine(stage, night, km) {
  const key = [night.toFixed(2), Math.round(Math.sqrt(km) * 12)].join();
  if (stage.shone === key) return;
  stage.shone = key;
  const pick = table => {
    let i = 0;
    while (i < table.length - 2 && km < table[i + 1].km) i++;
    const a = table[i], b = table[i + 1], k = clamp((a.km - km) / (a.km - b.km));
    return Object.fromEntries(Object.keys(a).map(n => [n, Array.isArray(a[n]) ? a[n].map((x, j) => mix(x, b[n][j], k)) : mix(a[n], b[n], k)]));
  };
  const a = pick(DAY), b = pick(DUSK), look = Object.fromEntries(Object.keys(a).map(n => [n, Array.isArray(a[n]) ? a[n].map((x, j) => mix(x, b[n][j], night)) : mix(a[n], b[n], night)]));
  const { km: _, key: strength, ...around } = look, { sun } = stage;
  sun.position.set(-25, mix(16, 7, night), mix(15, 6, night));
  sun.color.setRGB(1, mix(.95, .87, night), mix(.88, .76, night));
  sun.intensity = strength;
  stage.surround({ ...around, sunAt: [-.8, mix(.5, .1, night), .4], lampAt: [.9, .12, .35] });
}
