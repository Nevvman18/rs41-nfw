// Smooth scrolling through stages. The page follows the wheel like a weight on a spring, gets heavier
// where a stage is in its place, and comes to rest there. It never pulls against the movement: a small
// step away from a stage stays where it is.

const KEYS = { PageDown: 1, PageUp: -1, ' ': 1, ArrowDown: 0, ArrowUp: 0 };

export class Glide {
  // stages: () => [[first, last scroll position at which a stage is in its place], ...], from top to bottom
  constructor(root, stages, off) {
    Object.assign(this, { stages, off, moving: false, way: 1, start: 0, last: -1e9, speed: 0 });
    root.addEventListener('wheel', e => this.wheel(e), { passive: false });
    addEventListener('keydown', e => { if (root.offsetParent !== null || root.getClientRects().length) this.key(e); });
    for (const name of ['pointerdown', 'touchstart']) addEventListener(name, () => { this.moving = false; }, { passive: true });
  }

  get end() { return document.documentElement.scrollHeight - innerHeight; }

  wheel(e) {
    if (this.off() || e.defaultPrevented || e.ctrlKey || e.shiftKey || Math.abs(e.deltaX) > Math.abs(e.deltaY)) return;
    for (let el = e.target; el && el !== e.currentTarget; el = el.parentElement) if (el.scrollHeight > el.clientHeight + 1 && /auto|scroll/.test(getComputedStyle(el).overflowY)) return;
    e.preventDefault();
    const far = e.deltaY * [1, 100 / 3, innerHeight][e.deltaMode];
    if (far) this.push(Math.sign(far) * Math.min(Math.abs(far), innerHeight * .6));
  }

  key(e) {
    if (!(e.key in KEYS) || this.off() || e.defaultPrevented || e.ctrlKey || e.altKey || e.metaKey || e.target.closest?.('input, select, textarea, button, a, summary, dialog, [contenteditable], [role="dialog"]')) return;
    e.preventDefault();
    if (!KEYS[e.key]) return this.push(e.key === 'ArrowDown' ? 100 : -100);
    const way = e.key === ' ' && e.shiftKey ? -1 : KEYS[e.key], from = this.moving ? this.to : scrollY, page = from + way * innerHeight * .85;
    const edges = this.stages().flat().filter(y => (y - from) * way > 4 && (y - page) * way < innerHeight * .4);      // the next stage, or a page further in a tall one
    this.go(edges.length ? edges.at(way > 0 ? 0 : -1) : page, 5.6);
  }

  // One turn of the wheel. Near a stage the same turn leads less far
  push(far) {
    const now = performance.now(), edges = this.stages().flat(), n = 12;
    if (!this.moving) this.aim = this.to = scrollY;
    if (now - this.last > 420 || Math.sign(far) !== this.way) this.start = this.aim = this.to;
    let to = this.aim;
    for (let i = 0; i < n; i++) {
      const near = Math.min(...edges.map(y => Math.abs(y - to))) / (innerHeight * .13);
      to += far * 1.3 / n * (1 - .62 * Math.exp(-near * near));
    }
    this.way = Math.sign(far); this.last = now; this.waits = true;
    this.aim = Math.max(0, Math.min(this.end, to));
    // a stage that is passed holds the page until the wheel has turned a little further
    const held = edges.find(y => (y - this.start) * this.way > innerHeight * .1 && (this.aim - y) * this.way > 0 && (this.aim - y) * this.way < innerHeight * .16);
    this.go(held ?? this.aim, 9.5);
  }

  go(to, pull) {
    if (!this.moving) { this.moving = true; this.y = this.set = scrollY; this.speed = 0; }
    this.to = Math.max(0, Math.min(this.end, to)); this.pull = pull;
  }

  // The wheel has come to rest: on to the next stage if it is under way
  settle() {
    this.waits = false;
    const all = this.stages(), k = all.findIndex(([first]) => first > this.to), a = all[k - 1]?.[1], b = all[k]?.[0], way = this.way;
    this.start = this.aim = this.to;
    if (k < 1 || this.to <= a) return;
    const [ahead, behind] = way > 0 ? [b, a] : [a, b], share = Math.abs(this.to - behind) / (b - a);
    if (share > .26) { this.start = this.aim = ahead; this.go(ahead, 5.6); }
  }

  // Once per frame, seconds since the last one
  step(dt) {
    if (!this.moving) return;
    if (Math.abs(scrollY - this.set) > 2) { this.moving = false; return; }       // somebody else scrolls: the scroll bar, a link
    if (this.waits && performance.now() - this.last > 150) this.settle();
    const w = this.pull, d = this.y - this.to, c = this.speed + w * d, fade = Math.exp(-w * dt);      // a critically damped spring
    this.y = this.to + (d + c * dt) * fade;
    this.speed = (this.speed - w * c * dt) * fade;
    if (!this.waits && Math.abs(this.y - this.to) < .3 && Math.abs(this.speed) < 8) { this.y = this.to; this.moving = false; }
    scrollTo({ top: this.y, behavior: 'instant' });
    this.set = scrollY;
  }
}
