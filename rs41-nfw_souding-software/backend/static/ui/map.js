// Maps of the page, with the tiles of OpenStreetMap. Leaflet is loaded with the first of them.
const make = (tag, props = {}) => Object.assign(document.createElement(tag), props);

export async function createMap(box, options) {
  const from = new URL('../vendor/leaflet/', import.meta.url).href;
  if (!window.L) await new Promise((resolve, reject) => document.head.append(make('link', { rel: 'stylesheet', href: from + 'leaflet.css' }), make('script', { src: from + 'leaflet.js', onload: resolve, onerror: reject })));
  if (!box.isConnected || box._leaflet_id) return null;              // it was removed meanwhile, or has its map already
  const map = L.map(box, options).setView([52, 19], 4);
  map.attributionControl.setPrefix(false);
  // OpenStreetMap refuses requests that do not name the website, and the page sends no referrer otherwise
  L.tileLayer('https://{s}.tile.openstreetmap.org/{z}/{x}/{y}.png', { maxZoom: 18, referrerPolicy: 'strict-origin', attribution: '© <a href="https://www.openstreetmap.org/copyright" target="_blank" rel="noopener">OpenStreetMap</a> contributors' }).addTo(map);
  return map;
}
export const dot = at => L.circleMarker(at, { radius: 7, color: '#fff', weight: 2.5, fillColor: '#ff6b2c', fillOpacity: 1 });

// Where a sonde is and has been
export class TrackMap {
  constructor(box) { this.box = box; this.marks = {}; }
  async open() {
    if (this.map) return this.map.invalidateSize();
    const map = await createMap(this.box);
    if (!map) return;
    this.map = map;
    this.line = L.polyline([], { color: '#ff6b2c', weight: 3 }).addTo(map);
  }
  // path: [[lat, lon], ...], here: [lat, lon] or null, places: { name: [lat, lon] or null }. follow: keep the sonde in view
  draw(path, here, { zoom = 14, follow = false, places = {} } = {}) {
    if (!this.map) return;
    this.line.setLatLngs(path);
    for (const name in places) {
      const at = places[name];
      if (!at) { this.marks[name]?.remove(); delete this.marks[name]; continue; }
      this.marks[name] ??= L.circleMarker(at, { radius: 5, color: '#ff6b2c', weight: 2.5, fillColor: '#fff', fillOpacity: 1 }).bindTooltip(name, { permanent: true, direction: 'top', offset: [0, -6] }).addTo(this.map);
      this.marks[name].setLatLng(at);
    }
    if (!here) { this.sonde?.remove(); this.sonde = null; return; }
    if (!this.sonde) { this.sonde = dot(here).addTo(this.map); this.map.setView(here, zoom); }
    this.sonde.setLatLng(here).bringToFront();
    if (follow && !this.map.getBounds().pad(-.1).contains(here)) this.map.panTo(here);
  }
  // Everything in view, for a flight that is over
  fit() { const b = this.line?.getBounds(); if (b?.isValid()) this.map.fitBounds(b, { padding: [30, 30] }); }
}
