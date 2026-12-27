// A question mark next to a name. It explains the name under the pointer, with the keyboard, and after a tap
const box = Object.assign(document.createElement('div'), { className: 'help-box', id: 'help-box', hidden: true });
box.setAttribute('role', 'tooltip');
document.body.append(box);
let owner = null, pinned = false;

export function help(name, text) {
  const b = Object.assign(document.createElement('button'), { type: 'button', className: 'help', textContent: '?' });
  b.setAttribute('aria-label', `Explain: ${name}`);
  b.addEventListener('pointerenter', e => { if (e.pointerType === 'mouse' && !pinned) show(b, name, text); });
  b.addEventListener('pointerleave', e => { if (e.pointerType === 'mouse' && !pinned) hide(); });
  b.addEventListener('focus', () => { if (b.matches(':focus-visible')) show(b, name, text); });
  b.addEventListener('blur', hide);
  b.addEventListener('click', e => { e.stopPropagation(); if (pinned && owner === b) return hide(); show(b, name, text); pinned = true; });
  return b;
}

function show(b, name, text) {
  owner?.removeAttribute('aria-describedby');
  owner = b;
  b.setAttribute('aria-describedby', box.id);
  box.replaceChildren(...[name, ...text.split('\n')].map((t, i) => Object.assign(document.createElement(i ? 'p' : 'b'), { textContent: t })));
  box.hidden = false;
  const at = b.getBoundingClientRect(), w = box.offsetWidth, h = box.offsetHeight, room = document.documentElement.clientWidth;
  box.style.left = Math.max(10, Math.min(at.left + at.width / 2 - w / 2, room - w - 10)) + 'px';
  box.style.top = (at.top - h - 9 > 70 ? at.top - h - 9 : at.bottom + 9) + 'px';
}
function hide() { pinned = false; box.hidden = true; owner?.removeAttribute('aria-describedby'); owner = null; }
addEventListener('scroll', () => { if (owner) hide(); }, { passive: true, capture: true });
addEventListener('click', e => { if (pinned && !box.contains(e.target)) hide(); });
addEventListener('keydown', e => { if (e.key === 'Escape' && owner) hide(); });
