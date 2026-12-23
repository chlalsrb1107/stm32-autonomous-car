// Tiny z-buffer renderer -> PNG preview of the brackets on the board (assembly check)
const fs = require('fs'), zlib = require('zlib');
const { box, cyl } = require('./csg.js');
const { parts } = require('./brackets.js');
const S = JSON.parse(fs.readFileSync(__dirname + '/symbb.json', 'utf8')).filter(s => s.ref);
const H = { MOLEX_5267_06: 11, MOLEX_5267_02: 11, JMP_2P_P254: 8.5, MOD_GY6500: 3, SKT1X20_P254_D1143: 8.5 };
const scene = [];
const add = (csg, col) => { for (const t of csg.tris()) scene.push([t, col]); };
add(box(0, 0, -1.6, 200, 100, 0), [40, 120, 60]);
for (const s of S) { if (s.name === 'MTG_M3') continue; const [x1, y1, x2, y2] = s.bb; if (x1 > 70 && !/^J[3-9]|JP2/.test(s.ref)) continue;
  add(box(x1, y1, 0, x2, y2, H[s.name] || 1.5), /MOLEX/.test(s.name) ? [235, 235, 225] : [70, 70, 80]); }
for (const p of Object.values(parts)) add(p, [255, 150, 40]);
add(box(2, 32.5, 18, 15.5, 67.5, 39.25), [25, 25, 25]);                 // TF-Luna dummy
add(cyl('x', 0, 50 - 5.25, 18 + 12.25, 5.25, 1.2, 2.1), [90, 90, 160]); add(cyl('x', 0, 50 + 5.25, 18 + 12.25, 5.25, 1.2, 2.1), [90, 90, 160]);
add(box(-10.1, 0.4, 1.1, 0.6, 2, 25.9), [120, 40, 150]); add(box(-10.1, 98, 1.1, 0.6, 99.6, 25.9), [120, 40, 150]);   // VL53 boards
function render(file, eye, look, W, Hh, scale) {
  const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]], cr = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]], nz = a => { const l = Math.hypot(...a); return a.map(v => v / l); }, dt = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  const f = nz(sub(look, eye)), r = nz(cr(f, [0, 0, 1])), u = cr(r, f);
  const pr = v => { const d = sub([v.x, v.y, v.z], look); return [W / 2 + dt(d, r) * scale, Hh / 2 - dt(d, u) * scale, -dt(d, f)]; };
  const img = Buffer.alloc(W * Hh * 3, 255), zb = new Float32Array(W * Hh).fill(-1e9), L = nz([-0.4, -0.6, 1]);
  for (const [t, col] of scene) {
    const n = nz(cr(sub([t[1].x, t[1].y, t[1].z], [t[0].x, t[0].y, t[0].z]), sub([t[2].x, t[2].y, t[2].z], [t[0].x, t[0].y, t[0].z])));
    const sh = 0.35 + 0.65 * Math.abs(dt(n, L)); const P = t.map(pr);
    const minx = Math.max(0, Math.floor(Math.min(...P.map(p => p[0])))), maxx = Math.min(W - 1, Math.ceil(Math.max(...P.map(p => p[0]))));
    const miny = Math.max(0, Math.floor(Math.min(...P.map(p => p[1])))), maxy = Math.min(Hh - 1, Math.ceil(Math.max(...P.map(p => p[1]))));
    const [a, b, c] = P, den = (b[1] - c[1]) * (a[0] - c[0]) + (c[0] - b[0]) * (a[1] - c[1]); if (Math.abs(den) < 1e-9) continue;
    for (let y = miny; y <= maxy; y++) for (let x = minx; x <= maxx; x++) {
      const w1 = ((b[1] - c[1]) * (x - c[0]) + (c[0] - b[0]) * (y - c[1])) / den, w2 = ((c[1] - a[1]) * (x - c[0]) + (a[0] - c[0]) * (y - c[1])) / den, w3 = 1 - w1 - w2;
      if (w1 < 0 || w2 < 0 || w3 < 0) continue; const z = w1 * a[2] + w2 * b[2] + w3 * c[2], i = y * W + x;
      if (z > zb[i]) { zb[i] = z; img[i * 3] = col[0] * sh; img[i * 3 + 1] = col[1] * sh; img[i * 3 + 2] = col[2] * sh; } }
  }
  const raw = Buffer.alloc((W * 3 + 1) * Hh); for (let y = 0; y < Hh; y++) { raw[y * (W * 3 + 1)] = 0; img.copy(raw, y * (W * 3 + 1) + 1, y * W * 3, (y + 1) * W * 3); }
  const crc = (() => { const T = []; for (let n = 0; n < 256; n++) { let c = n; for (let k = 0; k < 8; k++) c = c & 1 ? 0xedb88320 ^ (c >>> 1) : c >>> 1; T[n] = c >>> 0; } return d => { let c = ~0; for (const x of d) c = T[(c ^ x) & 255] ^ (c >>> 8); return (~c) >>> 0; }; })();
  const chunk = (ty, d) => { const l = Buffer.alloc(4); l.writeUInt32BE(d.length); const td = Buffer.concat([Buffer.from(ty), d]); const c = Buffer.alloc(4); c.writeUInt32BE(crc(td)); return Buffer.concat([l, td, c]); };
  const ih = Buffer.alloc(13); ih.writeUInt32BE(W, 0); ih.writeUInt32BE(Hh, 4); ih[8] = 8; ih[9] = 2;
  fs.writeFileSync(file, Buffer.concat([Buffer.from([137, 80, 78, 71, 13, 10, 26, 10]), chunk('IHDR', ih), chunk('IDAT', zlib.deflateSync(raw)), chunk('IEND', Buffer.alloc(0))]));
}
render(__dirname + '/preview_front_iso.png', [-90, -80, 90], [20, 50, 10], 1000, 700, 7.5);
render(__dirname + '/preview_top.png', [20, 50, 300], [20, 50.01, 0], 900, 900, 7);
console.log('rendered', scene.length, 'tris');
