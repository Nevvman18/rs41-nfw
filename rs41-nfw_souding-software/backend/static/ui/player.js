// The bar at the bottom that plays a simulated flight: pause, time and speed. Ground Control and Sounding use it.

const make = (tag, props = {}, ...children) => { const el = Object.assign(document.createElement(tag), props); el.append(...children); return el; };
const icon = name => { const s = document.createElementNS('http://www.w3.org/2000/svg', 'svg'), u = document.createElementNS(s.namespaceURI, 'use'); s.setAttribute('class', 'ico'); s.setAttribute('aria-hidden', 'true'); u.setAttribute('href', '#i-' + name); s.append(u); return s; };
const button = (className, label, content, onclick) => { const b = make('button', { type: 'button', className, onclick }, content); if (label) b.setAttribute('aria-label', label); return b; };
const SPEEDS = [1, 10, 60];

export class Player {
  // host: an empty .gc-player at the end of the page. show(time, back): the page fills in everything up to this
  // time, back = the time went backwards. leave(): the cross. pace(time): the speed while the user has not chosen one
  constructor(host, { show, leave, pace }) {
    Object.assign(this, { host, show, pace, time: 0, on: false });
    this.key = button('round key', 'Pause', icon('pause'), () => { if (this.time >= this.end) this.jump(0); this.pause(!this.paused); });
    this.clock = make('span', { textContent: '0:00:00' });
    this.canvas = make('canvas');
    this.canvas.setAttribute('aria-hidden', 'true');
    this.seek = make('input', { type: 'range', min: 0, step: 1, value: 0, oninput: e => this.jump(+e.target.value) });
    this.seek.setAttribute('aria-label', 'Time of the flight');
    this.speeds = SPEEDS.map(rate => { const b = button('', '', `${rate}×`, () => { this.chosen = true; this.go(rate); }); b.dataset.rate = rate; return b; });
    const speeds = make('div', { className: 'seg' }, ...this.speeds);
    speeds.setAttribute('role', 'group'); speeds.setAttribute('aria-label', 'Speed');
    host.replaceChildren(this.key, make('p', {}, make('b', { textContent: 'Simulated flight' }), this.clock), make('div', { className: 'track' }, this.canvas, this.seek), speeds, button('round', 'Leave the simulated flight', icon('x'), leave));
  }

  start(profile) {                   // [[time in seconds, altitude], ...]
    this.profile = profile; this.end = profile.at(-1)[0]; this.top = Math.max(...profile.map(p => p[1]));
    this.on = true; this.chosen = false;
    this.seek.max = Math.round(this.end);
    this.host.hidden = false;
    this.host.parentElement.classList.add('gc-playing');
    this.pause(false); this.jump(0);
    const run = this.run = {};
    let was = performance.now();
    const step = ms => {
      if (this.run !== run) return;
      const dt = Math.min(.2, (ms - was) / 1000); was = ms;
      if (!this.paused && this.host.getClientRects().length) {        // it waits while another page is open
        if (!this.chosen) this.go(this.pace(this.time));
        this.time = Math.min(this.end, this.time + dt * this.rate);
        this.show(this.time, false);
        if (this.time >= this.end) this.pause(true);
      }
      this.draw();
      requestAnimationFrame(step);
    };
    requestAnimationFrame(step);
  }

  stop() { this.on = false; this.run = null; this.host.hidden = true; this.host.parentElement.classList.remove('gc-playing'); }
  jump(time) { const back = time < this.time || !time; this.time = time; this.show(time, back); }
  pause(yes) { this.paused = yes; this.key.setAttribute('aria-label', yes ? 'Play' : 'Pause'); this.key.replaceChildren(icon(yes ? 'play' : 'pause')); }
  go(rate) { if (rate !== this.rate) { this.rate = rate; this.speeds.forEach(b => b.setAttribute('aria-pressed', +b.dataset.rate === rate)); } }

  draw() {
    const { canvas: c, profile, end, top, time } = this, w = c.clientWidth, h = c.clientHeight, dpr = (devicePixelRatio || 1) * 1.2, css = getComputedStyle(c), ink = n => css.getPropertyValue(n).trim();
    if (!w) return;
    if (c.width !== Math.round(w * dpr)) { c.width = Math.round(w * dpr); c.height = Math.round(h * dpr); }
    const g = c.getContext('2d'), X = t => 5 + t / end * (w - 10), Y = a => h - 4 - a / top * (h - 10), line = new Path2D();
    g.setTransform(dpr, 0, 0, dpr, 0, 0); g.clearRect(0, 0, w, h);
    profile.forEach(([t, a], i) => i ? line.lineTo(X(t), Y(a)) : line.moveTo(X(t), Y(a)));
    const area = new Path2D(line); area.lineTo(X(end), h); area.lineTo(X(0), h);
    g.fillStyle = ink('--viz-grid'); g.fill(area);
    g.save(); g.beginPath(); g.rect(0, 0, X(time), h); g.clip();
    g.globalAlpha = .28; g.fillStyle = ink('--signal'); g.fill(area); g.globalAlpha = 1; g.strokeStyle = ink('--signal'); g.lineWidth = 2; g.stroke(line); g.restore();
    const i = Math.max(1, profile.findIndex(p => p[0] >= time)), [t0, a0] = profile[i - 1], [t1, a1] = profile[i], alt = a0 + (a1 - a0) * Math.min(1, Math.max(0, (time - t0) / (t1 - t0 || 1)));
    g.beginPath(); g.arc(X(time), Y(alt), 5, 0, 7); g.fillStyle = ink('--signal'); g.strokeStyle = ink('--surface'); g.lineWidth = 2.5; g.fill(); g.stroke();
    const s = Math.round(time), clock = `${Math.floor(s / 3600)}:${String(Math.floor(s / 60) % 60).padStart(2, '0')}:${String(s % 60).padStart(2, '0')}`;
    if (this.clock.textContent !== clock) this.clock.textContent = clock;
    if (document.activeElement !== this.seek) this.seek.value = s;
    this.seek.setAttribute('aria-valuetext', `${clock}, ${Math.round(alt)} metres`);
  }
}
