// A sounding on the server, by its code. The browser with the receiver writes it, so that a closed tab does not cost the
// flight. Everybody who has the code can open it, and read along while it is still going on.
import { fromRows, toRow } from './flight.js';

const EVERY = 2000, MOST = 1000, KEPT = 'nfwSounding', DAY = 86400000;       // ms between the requests, frames in one of them
const wait = ms => new Promise(resolve => setTimeout(resolve, ms));

async function ask(address, body, headers = {}) {
  const r = await fetch('/api/sounding' + address, body && { method: 'POST', headers: { 'Content-Type': 'application/json', ...headers }, body: JSON.stringify(body) });
  const answer = await r.json().catch(() => ({}));
  if (!r.ok) throw Object.assign(new Error(answer.error ?? `The server answers with error ${r.status}.`), { status: r.status });
  return answer;
}
export const shaped = code => code.toUpperCase().replace(/[^A-Z0-9]/g, '');
export const spaced = code => code.replace(/(.{4})(?=.)/g, '$1-');

// The session this browser wrote last, for a day: { code, key, at }
export function kept() {
  try { const k = JSON.parse(localStorage.getItem(KEPT)); return k && Date.now() - k.at < DAY ? k : null; } catch { return null; }
}

/* ── Writing ────────────────────────────────────────────────────────────────────────────────── */
export class Recording {
  constructor(changed) { this.changed = changed; this.queue = []; this.code = null; this.saved = 0; this.problem = ''; }

  // Begins a session, or goes on with one that was kept. Throws when the server refuses
  async begin(headers, before = null) {
    const { code, key } = before ?? await ask('', {}, headers);
    Object.assign(this, { code, key, saved: 0, problem: '', queue: [] });
    this._keep();
    this._run();
  }
  add(frames) { if (this.code) this.queue.push(...frames); }
  end() { this.code = null; this.queue = []; this.changed(); }

  _keep() { try { localStorage.setItem(KEPT, JSON.stringify({ code: this.code, key: this.key, at: Date.now() })); } catch { /* not allowed to */ } }

  async _run() {
    const { code, key } = this;
    let pause = 500;
    while (this.code === code) {
      await wait(pause);
      if (this.code !== code) return;
      pause = this.queue.length > MOST ? 500 : EVERY;
      const part = this.queue.slice(0, MOST);
      if (!part.length) continue;
      try {
        const { frames } = await ask('/' + code, { key, frames: part.map(toRow) });
        if (this.code !== code) return;
        this.queue.splice(0, part.length);
        this.saved = frames; this.problem = '';
        this._keep();
      } catch (e) {
        if (this.code !== code) return;
        if (e.status >= 400 && e.status < 500 || e.status === 507) { this.code = null; this.problem = `The session was closed: ${e.message}`; }      // it will not get better
        else { this.problem = 'No connection to the server. The transfer resumes automatically.'; pause = 15000; }
      }
      this.changed();
    }
  }

  // The page is being closed: the browser sends the rest on its own
  hurry() {
    if (!this.code || !this.queue.length) return;
    const rest = this.queue.slice(-300);                     // there is a limit of 64 KB
    navigator.sendBeacon('/api/sounding/' + this.code, new Blob([JSON.stringify({ key: this.key, frames: rest.map(toRow) })], { type: 'application/json' }));
  }
}

/* ── Reading along ──────────────────────────────────────────────────────────────────────────── */
export class Following {
  // heard(frames): new ones have come, changed(): something else is different, gone(): it was deleted from the server
  constructor(heard, changed, gone) { Object.assign(this, { heard, changed, gone, code: null, lost: false, idle: 0 }); }

  // The frames that are there by now. Throws if there is no such session
  async open(text) {
    const code = shaped(text), frames = [];
    let at = 0, part;
    do {
      part = await ask(`/${code || '-'}?at=${at}`);
      for (const f of fromRows(part.frames)) frames.push(f);
      at = part.next;
    } while (part.more);
    return { code, at, idle: part.idle, frames };
  }

  // Goes on with those that come after what open() has found
  async listen({ code, at, idle }) {
    const run = this.run = {};
    let failed = 0, silent = Date.now() - idle * 1000;
    Object.assign(this, { code, lost: false });
    while (this.run === run) {
      const quiet = Date.now() - silent;
      await until(quiet < 120000 ? EVERY : quiet < 1800000 ? 10000 : 60000);
      if (this.run !== run) return;
      try {
        const part = await ask(`/${code}?at=${at}`);
        if (this.run !== run) return;
        at = part.next; failed = 0;
        const frames = fromRows(part.frames);
        if (frames.length) { silent = Date.now() - part.idle * 1000; this.idle = part.idle; this.heard(frames); }
        if (this.lost) { this.lost = false; this.changed(); }
      } catch (e) {
        if (this.run !== run) return;
        if (e.status === 404) return this.gone();
        if (++failed === 2) { this.lost = true; this.changed(); }
      }
    }
  }
  end() { if (!this.code) return; this.run = this.code = null; this.lost = false; this.changed(); }
}
// Some time, or until the page is looked at again: a browser lets hidden pages run only now and then
const until = ms => new Promise(resolve => {
  const seen = () => { if (document.hidden) return; clearTimeout(timer); done(); }, done = () => { document.removeEventListener('visibilitychange', seen); resolve(); }, timer = setTimeout(done, ms);
  document.addEventListener('visibilitychange', seen);
});
