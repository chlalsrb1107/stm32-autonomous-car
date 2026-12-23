// 2nd deck for three TF-Luna: front (0 deg) + left / right (90 deg, straight sideways). One printed part.
// Board coordinates: x=0 front edge, y=0 left edge (J4 side), z=0 board top. Units mm.
// Sits on 6 posts over the existing sensor-bracket holes (21,42)(21,58) (22,14)(30,14) (19,93)(27,93);
// M3 x 8 screws from under the board self-tap into the posts.
// TF-Luna: 35 wide x 21.25 high x 13.5 deep, 2 ears dia 2.2, 30.5 apart, 9 mm below the top, on the back flange.
//   Each Luna stands on the deck, lens outward, back flange screwed (M2 x 6 self-tap) to an upright plate.
// Usage: node lunadeck.js  -> lunadeck.stl (print), lunadeck_assembly_pos.stl, lunadeck_preview_*.png
'use strict';
const fs = require('fs'), zlib = require('zlib');
const { CSG, V, box, cyl, prism, U } = require('./csg.js');

const POST_H = 20, DECK_T = 3, ZT = POST_H + DECK_T;      // deck underside 20 (clears 5264 plugs ~11 mm + wire bend), top 23
const POST_R = 3.5, TAP_M3 = 1.45, TAP_M2 = 0.9;
const HOLES = [[21, 42], [21, 58], [22, 14], [30, 14], [19, 93], [27, 93]];
const LUNA = { w: 35, h: 21.25, d: 13.5, ear: 15.25, earDown: 9 };
// lens-centre position and outward direction of each Luna (deg: 180 = facing -x = straight ahead)
// hole: cable hole position behind the lens (u range), chosen clear of the posts
const MOUNTS = [
  { name: 'front', L: [1, 50], rot: 0, hole: [24, 32] },       // faces -x (ahead), lens 1 mm behind the board front edge
  { name: 'left', L: [20, 0.5], rot: 90, hole: [18, 26] },     // faces -y, centre x=20 (ahead of the front wheel, beam ~10 mm above its top)
  { name: 'right', L: [20, 99.5], rot: -90, hole: [18, 26] },  // faces +y
];

CSG.prototype.rotZ = function (deg) {
  const c = Math.cos(deg * Math.PI / 180), s = Math.sin(deg * Math.PI / 180);
  return new CSG(this.p.map(q => new q.constructor(q.v.map(v => new V(c * v.x - s * v.y, s * v.x + c * v.y, v.z)))));
};

// one Luna seat in local coordinates: lens face at u=0 looking -u, width along v (centred), z from deck top
function seat(m) {
  const up0 = LUNA.d, up1 = LUNA.d + 2.5, hw = LUNA.w / 2 + 2.5;
  const add = U(
    box(up0, -hw, -0.5, up1, hw, LUNA.h + 0.75),                                  // upright plate
    prism('y', [[up1, -0.5], [up1 + 7, -0.5], [up1, 13]], -hw, -LUNA.w / 2),      // gussets, outside the M2 screws
    prism('y', [[up1, -0.5], [up1 + 7, -0.5], [up1, 13]], LUNA.w / 2, hw),
    box(2, -hw, -0.5, up0 + 0.01, -LUNA.w / 2 - 0.3, 3),                          // side stops (locate the Luna body)
    box(2, LUNA.w / 2 + 0.3, -0.5, up0 + 0.01, hw, 3));
  const zEar = LUNA.h - LUNA.earDown;
  const cut = U(
    cyl('x', 0, -LUNA.ear, zEar, TAP_M2, up0 - 1, up1 + 1), cyl('x', 0, LUNA.ear, zEar, TAP_M2, up0 - 1, up1 + 1),
    box(up0 - 1, -6, 0, up1 + 1, 6, 8),                  // slot for the Luna connector + cable (back, lower centre)
    box(m.hole[0], -7, -DECK_T - 1, m.hole[1], 7, 0.5));  // cable hole through the deck behind the upright
  return { add, cut };
}

function place(c, m) { return c.rotZ(m.rot).translate(m.L[0], m.L[1], ZT); }

function deck() {
  const outline = [[0, 0], [0, 100], [40, 100], [40, 0]];
  let d = prism('z', outline, POST_H, ZT);
  d = U(d, ...HOLES.map(([x, y]) => cyl('z', x, y, 0, POST_R, 0, POST_H + 0.5)));
  const S = MOUNTS.map(m => { const s = seat(m); return { a: place(s.add, m), c: place(s.cut, m) }; });
  d = U(d, ...S.map(s => s.a));
  d = d.subtract(U(...S.map(s => s.c), ...HOLES.map(([x, y]) => cyl('z', x, y, 0, TAP_M3, -1, 12))));
  return d;
}

// rotated rectangle footprint of each Luna body (for the overlap check + preview)
function lunaBody(m) { return place(box(0, -LUNA.w / 2, 0, LUNA.d, LUNA.w / 2, LUNA.h), m); }

function watertight(csg) {
  const T = csg.cleanTris(), E = new Map(), k = v => `${v.x.toFixed(4)},${v.y.toFixed(4)},${v.z.toFixed(4)}`;
  for (const t of T) for (let i = 0; i < 3; i++) { const a = k(t[i]), b = k(t[(i + 1) % 3]); const key = a < b ? a + '|' + b : b + '|' + a; E.set(key, (E.get(key) || 0) + 1); }
  let bad = 0; for (const n of E.values()) if (n !== 2) bad++; return { tris: T.length, badEdges: bad };
}

const part = deck();
const [a, b] = part.bbox();
const res = { bbox: [a.map(v => +v.toFixed(2)), b.map(v => +v.toFixed(2))], vol_cm3: +(part.volume() / 1000).toFixed(2), ...watertight(part) };
part.stl(`${__dirname}/lunadeck_assembly_pos.stl`, 'lunadeck');
part.translate(-a[0], -a[1], -a[2]).stl(`${__dirname}/lunadeck.stl`, 'lunadeck');

// checks: Luna bodies must not overlap each other or the deck; beams must leave unobstructed
const bodies = MOUNTS.map(lunaBody);
res.lunaOverlap = [];
for (let i = 0; i < 3; i++) for (let j = i + 1; j < 3; j++) { const v = bodies[i].clone().subtract(bodies[i].subtract(bodies[j])).volume(); res.lunaOverlap.push(`${MOUNTS[i].name}-${MOUNTS[j].name}: ${v.toFixed(1)} mm3`); }
res.lunaInPart = MOUNTS.map((m, i) => `${m.name}: ${bodies[i].clone().subtract(bodies[i].subtract(part)).volume().toFixed(1)} mm3`);
// board parts under the deck must be lower than the deck underside
const H = { MOLEX_5267_06: 11, MOLEX_5267_02: 11, JMP_2P_P254: 8.5, MOD_GY6500: 3 };
const S = JSON.parse(fs.readFileSync(__dirname + '/symbb.json', 'utf8')).filter(s => s.ref && s.name !== 'MTG_M3');
res.partsUnderPosts = S.filter(s => { const [x1, y1, x2, y2] = s.bb; return HOLES.some(([x, y]) => Math.max(x1 - x, 0, x - x2) ** 2 + Math.max(y1 - y, 0, y - y2) ** 2 < POST_R ** 2); }).map(s => s.ref);
res.tallUnderDeck = S.filter(s => s.bb[0] < 40 && (H[s.name] || 1.5) > POST_H - 4).map(s => s.ref);
console.log(JSON.stringify(res, null, 1));

// ---- preview render (board, parts, deck, Luna dummies with beam lines, front wheels/motors) ----
const scene = []; const add = (c, col) => { for (const t of c.tris()) scene.push([t, col]); };
add(box(0, 0, -1.6, 120, 100, 0), [40, 120, 60]);
for (const s of S) { const [x1, y1, x2, y2] = s.bb; if (x1 > 120) continue; add(box(x1, y1, 0, x2, y2, H[s.name] || 1.5), /MOLEX/.test(s.name) ? [235, 235, 225] : [70, 70, 80]); }
add(part, [255, 150, 40]);
MOUNTS.forEach((m, i) => { add(bodies[i], [25, 25, 25]); add(place(box(-60, -0.6, 10.6, 0, 0.6, 11.8), m), [220, 30, 30]); });
for (const yy of [[-28, -2], [102, 128]]) add(cyl('y', 53, 0, -13.1, 32.5, yy[0], yy[1], 40), [30, 30, 30]);
function render(file, eye, look, W, Hh, scale) {
  const sub = (p, q) => [p[0] - q[0], p[1] - q[1], p[2] - q[2]], cr = (p, q) => [p[1] * q[2] - p[2] * q[1], p[2] * q[0] - p[0] * q[2], p[0] * q[1] - p[1] * q[0]], nz = p => { const l = Math.hypot(...p); return p.map(v => v / l); }, dt = (p, q) => p[0] * q[0] + p[1] * q[1] + p[2] * q[2];
  const f = nz(sub(look, eye)), r = Math.abs(f[2]) > 0.99 ? [0, -1, 0] : nz(cr(f, [0, 0, 1])), u = cr(r, f);
  const pr = v => { const d = sub([v.x, v.y, v.z], look); return [W / 2 + dt(d, r) * scale, Hh / 2 - dt(d, u) * scale, -dt(d, f)]; };
  const img = Buffer.alloc(W * Hh * 3, 255), zb = new Float32Array(W * Hh).fill(-1e9), Lt = nz([-0.4, -0.6, 1]);
  for (const [t, col] of scene) {
    const n = nz(cr(sub([t[1].x, t[1].y, t[1].z], [t[0].x, t[0].y, t[0].z]), sub([t[2].x, t[2].y, t[2].z], [t[0].x, t[0].y, t[0].z])));
    const sh = 0.35 + 0.65 * Math.abs(dt(n, Lt)); const P = t.map(pr);
    const [p, q, s] = P, den = (q[1] - s[1]) * (p[0] - s[0]) + (s[0] - q[0]) * (p[1] - s[1]); if (Math.abs(den) < 1e-9) continue;
    for (let y = Math.max(0, Math.floor(Math.min(p[1], q[1], s[1]))); y <= Math.min(Hh - 1, Math.ceil(Math.max(p[1], q[1], s[1]))); y++)
      for (let x = Math.max(0, Math.floor(Math.min(p[0], q[0], s[0]))); x <= Math.min(W - 1, Math.ceil(Math.max(p[0], q[0], s[0]))); x++) {
        const w1 = ((q[1] - s[1]) * (x - s[0]) + (s[0] - q[0]) * (y - s[1])) / den, w2 = ((s[1] - p[1]) * (x - s[0]) + (p[0] - s[0]) * (y - s[1])) / den, w3 = 1 - w1 - w2;
        if (w1 < 0 || w2 < 0 || w3 < 0) continue; const z = w1 * p[2] + w2 * q[2] + w3 * s[2], i = y * W + x;
        if (z > zb[i]) { zb[i] = z; img[i * 3] = col[0] * sh; img[i * 3 + 1] = col[1] * sh; img[i * 3 + 2] = col[2] * sh; } } }
  const raw = Buffer.alloc((W * 3 + 1) * Hh); for (let y = 0; y < Hh; y++) img.copy(raw, y * (W * 3 + 1) + 1, y * W * 3, (y + 1) * W * 3);
  const T = []; for (let n = 0; n < 256; n++) { let c = n; for (let k = 0; k < 8; k++) c = c & 1 ? 0xedb88320 ^ (c >>> 1) : c >>> 1; T[n] = c >>> 0; }
  const crc = d => { let c = ~0; for (const x of d) c = T[(c ^ x) & 255] ^ (c >>> 8); return (~c) >>> 0; };
  const ch = (ty, d) => { const l = Buffer.alloc(4); l.writeUInt32BE(d.length); const td = Buffer.concat([Buffer.from(ty), d]); const cc = Buffer.alloc(4); cc.writeUInt32BE(crc(td)); return Buffer.concat([l, td, cc]); };
  const ih = Buffer.alloc(13); ih.writeUInt32BE(W, 0); ih.writeUInt32BE(Hh, 4); ih[8] = 8; ih[9] = 2;
  fs.writeFileSync(file, Buffer.concat([Buffer.from([137, 80, 78, 71, 13, 10, 26, 10]), ch('IHDR', ih), ch('IDAT', zlib.deflateSync(raw)), ch('IEND', Buffer.alloc(0))]));
}
render(`${__dirname}/lunadeck_preview_iso.png`, [-110, -90, 120], [30, 50, 15], 1000, 700, 5.0);
render(`${__dirname}/lunadeck_preview_top.png`, [30, 50.001, 300], [30, 50, 0], 900, 900, 6.0);
