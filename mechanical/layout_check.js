// Motor / wheel / sensor clearance check: renders the car with TT motors UNDER vs ON TOP of the board.
// TT motor (approx): body 70 long x 19 wide x 22.5 high, shaft 11 mm from the gearbox end, shaft centre 11 mm above the body bottom.
// Wheel 65 dia x 26 wide. Axles at x = 53 (front) and 141 (rear) = centres of the motor drill zones.
const fs = require('fs'), zlib = require('zlib');
const { box, cyl } = require('./csg.js');
const { parts } = require('./brackets.js');
const S = JSON.parse(fs.readFileSync(__dirname + '/symbb.json', 'utf8')).filter(s => s.ref);
const H = { MOLEX_5267_06: 11, MOLEX_5267_02: 11, JMP_2P_P254: 8.5, MOD_GY6500: 3, SKT1X20_P254_D1143: 8.5, MOD_LM2596S_VC021: 14, MOD_AMS1117_33: 5, MOD_TB6612FNG: 6, BH_18650X2: 21, CAPPOL_D6R3: 11 };

function scene(motorsOnTop) {
  const sc = [];
  const add = (c, col) => { for (const t of c.tris()) sc.push([t, col]); };
  add(box(0, 0, -1.6, 200, 100, 0), [40, 120, 60]);
  for (const s of S) { if (s.name === 'MTG_M3') continue; const [x1, y1, x2, y2] = s.bb; add(box(x1, y1, 0, x2, y2, H[s.name] || 1.5), /MOLEX/.test(s.name) ? [235, 235, 225] : [70, 70, 80]); }
  for (const p of Object.values(parts)) add(p, [255, 150, 40]);
  add(box(2, 32.5, 18, 15.5, 67.5, 39.25), [25, 25, 25]);                                   // TF-Luna
  add(box(-10.1, 0.4, 1.1, 0.6, 2, 25.9), [120, 40, 150]); add(box(-10.1, 98, 1.1, 0.6, 99.6, 25.9), [120, 40, 150]);   // VL53
  // motors: gearbox end at the axle, body running toward the rear (front: x 42..112, rear: x 130..200)
  const zt = motorsOnTop ? 0 : -1.6 - 22.5, zb2 = zt + 22.5, axleZ = zt + 11;
  for (const [x0, x1] of [[42, 112], [130, 200]]) for (const [y0, y1] of [[0, 19], [81, 100]]) add(box(x0, y0, zt, x1, y1, zb2), [240, 200, 40]);
  for (const ax of [53, 141]) { add(cyl('y', ax, 0, axleZ, 32.5, -28, -2, 40), [30, 30, 30]); add(cyl('y', ax, 0, axleZ, 32.5, 102, 128, 40), [30, 30, 30]); }
  return { sc, floorZ: axleZ - 32.5 };
}
function render(sc, file, eye, look, W, Hh, scale, floorZ) {
  const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]], cr = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]], nz = a => { const l = Math.hypot(...a); return a.map(v => v / l); }, dt = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
  const f = nz(sub(look, eye)), r = nz(cr(f, [0, 0, 1])), u = cr(r, f);
  const pr = v => { const d = sub([v.x, v.y, v.z], look); return [W / 2 + dt(d, r) * scale, Hh / 2 - dt(d, u) * scale, -dt(d, f)]; };
  const img = Buffer.alloc(W * Hh * 3, 255), zb = new Float32Array(W * Hh).fill(-1e9), L = nz([-0.4, -0.6, 1]);
  const all = sc.concat(box(-60, -60, floorZ - 0.5, 260, 160, floorZ).tris().map(t => [t, [215, 215, 215]]));
  for (const [t, col] of all) {
    const n = nz(cr(sub([t[1].x, t[1].y, t[1].z], [t[0].x, t[0].y, t[0].z]), sub([t[2].x, t[2].y, t[2].z], [t[0].x, t[0].y, t[0].z])));
    const sh = 0.35 + 0.65 * Math.abs(dt(n, L)); const P = t.map(pr);
    const [a, b, c] = P, den = (b[1] - c[1]) * (a[0] - c[0]) + (c[0] - b[0]) * (a[1] - c[1]); if (Math.abs(den) < 1e-9) continue;
    for (let y = Math.max(0, Math.floor(Math.min(a[1], b[1], c[1]))); y <= Math.min(Hh - 1, Math.ceil(Math.max(a[1], b[1], c[1]))); y++)
      for (let x = Math.max(0, Math.floor(Math.min(a[0], b[0], c[0]))); x <= Math.min(W - 1, Math.ceil(Math.max(a[0], b[0], c[0]))); x++) {
        const w1 = ((b[1] - c[1]) * (x - c[0]) + (c[0] - b[0]) * (y - c[1])) / den, w2 = ((c[1] - a[1]) * (x - c[0]) + (a[0] - c[0]) * (y - c[1])) / den, w3 = 1 - w1 - w2;
        if (w1 < 0 || w2 < 0 || w3 < 0) continue; const z = w1 * a[2] + w2 * b[2] + w3 * c[2], i = y * W + x;
        if (z > zb[i]) { zb[i] = z; img[i * 3] = col[0] * sh; img[i * 3 + 1] = col[1] * sh; img[i * 3 + 2] = col[2] * sh; } }
  }
  const raw = Buffer.alloc((W * 3 + 1) * Hh); for (let y = 0; y < Hh; y++) { raw[y * (W * 3 + 1)] = 0; img.copy(raw, y * (W * 3 + 1) + 1, y * W * 3, (y + 1) * W * 3); }
  const T = []; for (let n = 0; n < 256; n++) { let c = n; for (let k = 0; k < 8; k++) c = c & 1 ? 0xedb88320 ^ (c >>> 1) : c >>> 1; T[n] = c >>> 0; }
  const crc = d => { let c = ~0; for (const x of d) c = T[(c ^ x) & 255] ^ (c >>> 8); return (~c) >>> 0; };
  const ch = (ty, d) => { const l = Buffer.alloc(4); l.writeUInt32BE(d.length); const td = Buffer.concat([Buffer.from(ty), d]); const cc = Buffer.alloc(4); cc.writeUInt32BE(crc(td)); return Buffer.concat([l, td, cc]); };
  const ih = Buffer.alloc(13); ih.writeUInt32BE(W, 0); ih.writeUInt32BE(Hh, 4); ih[8] = 8; ih[9] = 2;
  fs.writeFileSync(file, Buffer.concat([Buffer.from([137, 80, 78, 71, 13, 10, 26, 10]), ch('IHDR', ih), ch('IDAT', zlib.deflateSync(raw)), ch('IEND', Buffer.alloc(0))]));
}
for (const [tag, top] of [['under', false], ['ontop', true]]) {
  const { sc, floorZ } = scene(top);
  render(sc, `${__dirname}/check_${tag}_iso.png`, [-120, -110, 110], [60, 50, 0], 1100, 650, 4.2, floorZ);
  render(sc, `${__dirname}/check_${tag}_side.png`, [60, -400, 5], [60, 50, 5.01], 1100, 400, 4.0, floorZ);
  console.log(tag, 'floor z =', floorZ.toFixed(1), 'mm (board top = 0)');
}
