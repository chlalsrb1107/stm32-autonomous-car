// Minimal CSG (BSP) after Evan Wallace's csg.js, plus primitives and binary STL export. Units: mm.
'use strict';
const EPS = 1e-5;
class V { constructor(x, y, z) { this.x = x; this.y = y; this.z = z; }
  plus(a) { return new V(this.x + a.x, this.y + a.y, this.z + a.z); } minus(a) { return new V(this.x - a.x, this.y - a.y, this.z - a.z); }
  times(k) { return new V(this.x * k, this.y * k, this.z * k); } dot(a) { return this.x * a.x + this.y * a.y + this.z * a.z; }
  lerp(a, t) { return this.plus(a.minus(this).times(t)); } len() { return Math.sqrt(this.dot(this)); } unit() { return this.times(1 / this.len()); }
  cross(a) { return new V(this.y * a.z - this.z * a.y, this.z * a.x - this.x * a.z, this.x * a.y - this.y * a.x); } neg() { return this.times(-1); } }
class Plane { constructor(n, w) { this.n = n; this.w = w; }
  static from(a, b, c) { const n = b.minus(a).cross(c.minus(a)).unit(); return new Plane(n, n.dot(a)); }
  clone() { return new Plane(this.n, this.w); } flip() { this.n = this.n.neg(); this.w = -this.w; }
  split(poly, cpf, cpb, front, back) {
    const COP = 0, FR = 1, BK = 2, SP = 3; let pt = 0; const types = [];
    for (const v of poly.v) { const t = this.n.dot(v) - this.w; const ty = t < -EPS ? BK : t > EPS ? FR : COP; pt |= ty; types.push(ty); }
    if (pt === COP) (this.n.dot(poly.plane.n) > 0 ? cpf : cpb).push(poly);
    else if (pt === FR) front.push(poly); else if (pt === BK) back.push(poly);
    else { const f = [], b = [];
      for (let i = 0; i < poly.v.length; i++) { const j = (i + 1) % poly.v.length, ti = types[i], tj = types[j], vi = poly.v[i], vj = poly.v[j];
        if (ti !== BK) f.push(vi); if (ti !== FR) b.push(vi);
        if ((ti | tj) === SP) { const t = (this.w - this.n.dot(vi)) / this.n.dot(vj.minus(vi)); const v = vi.lerp(vj, t); f.push(v); b.push(v); } }
      if (f.length >= 3) front.push(new Poly(f)); if (b.length >= 3) back.push(new Poly(b)); } } }
class Poly { constructor(v, plane) { this.v = v; this.plane = plane || Plane.from(v[0], v[1], v[2]); }
  clone() { return new Poly(this.v.slice(), this.plane.clone()); } flip() { this.v.reverse(); this.plane.flip(); } }
class Node { constructor(p) { this.plane = null; this.front = null; this.back = null; this.p = []; if (p) this.build(p); }
  invert() { for (const q of this.p) q.flip(); this.plane.flip(); if (this.front) this.front.invert(); if (this.back) this.back.invert(); const t = this.front; this.front = this.back; this.back = t; }
  clip(ps) { if (!this.plane) return ps.slice(); let f = [], b = []; for (const q of ps) this.plane.split(q, f, b, f, b);
    if (this.front) f = this.front.clip(f); b = this.back ? this.back.clip(b) : []; return f.concat(b); }
  clipTo(bsp) { this.p = bsp.clip(this.p); if (this.front) this.front.clipTo(bsp); if (this.back) this.back.clipTo(bsp); }
  all() { let r = this.p.slice(); if (this.front) r = r.concat(this.front.all()); if (this.back) r = r.concat(this.back.all()); return r; }
  build(ps) { if (!ps.length) return; if (!this.plane) this.plane = ps[0].plane.clone(); const f = [], b = [];
    for (const q of ps) this.plane.split(q, this.p, this.p, f, b);
    if (f.length) { if (!this.front) this.front = new Node(); this.front.build(f); } if (b.length) { if (!this.back) this.back = new Node(); this.back.build(b); } } }
class CSG { constructor(p) { this.p = p || []; } clone() { return new CSG(this.p.map(q => q.clone())); }
  union(o) { const a = new Node(this.clone().p), b = new Node(o.clone().p); a.clipTo(b); b.clipTo(a); b.invert(); b.clipTo(a); b.invert(); a.build(b.all()); return new CSG(a.all()); }
  subtract(o) { const a = new Node(this.clone().p), b = new Node(o.clone().p); a.invert(); a.clipTo(b); b.clipTo(a); b.invert(); b.clipTo(a); b.invert(); a.build(b.all()); a.invert(); return new CSG(a.all()); }
  translate(dx, dy, dz) { const d = new V(dx, dy, dz); return new CSG(this.p.map(q => new Poly(q.v.map(v => v.plus(d))))); }
  // mirror across plane y = c
  mirrorY(c) { return new CSG(this.p.map(q => new Poly(q.v.map(v => new V(v.x, 2 * c - v.y, v.z)).reverse()))); }
  bbox() { const a = [1e9, 1e9, 1e9], b = [-1e9, -1e9, -1e9]; for (const q of this.p) for (const v of q.v) { a[0] = Math.min(a[0], v.x); a[1] = Math.min(a[1], v.y); a[2] = Math.min(a[2], v.z); b[0] = Math.max(b[0], v.x); b[1] = Math.max(b[1], v.y); b[2] = Math.max(b[2], v.z); } return [a, b]; }
  tris() { const t = []; for (const q of this.p) for (let i = 1; i + 1 < q.v.length; i++) t.push([q.v[0], q.v[i], q.v[i + 1]]); return t; }
  volume() { let s = 0; for (const [a, b, c] of this.tris()) s += a.dot(b.cross(c)) / 6; return s; }
  stl(file, name) { const T = this.tris(), buf = Buffer.alloc(84 + 50 * T.length); buf.write((name || 'part').padEnd(80, ' ').slice(0, 80), 0); buf.writeUInt32LE(T.length, 80);
    let o = 84; for (const [a, b, c] of T) { const n = b.minus(a).cross(c.minus(a)); const l = n.len() || 1; for (const k of [n.times(1 / l), a, b, c]) { buf.writeFloatLE(k.x, o); buf.writeFloatLE(k.y, o + 4); buf.writeFloatLE(k.z, o + 8); o += 12; } buf.writeUInt16LE(0, o); o += 2; }
    require('fs').writeFileSync(file, buf); return T.length; } }
function poly(pts) { return new Poly(pts.map(p => new V(p[0], p[1], p[2]))); }
function box(x1, y1, z1, x2, y2, z2) { const c = [[x1, y1, z1], [x2, y1, z1], [x2, y2, z1], [x1, y2, z1], [x1, y1, z2], [x2, y1, z2], [x2, y2, z2], [x1, y2, z2]];
  const f = [[0, 3, 2, 1], [4, 5, 6, 7], [0, 1, 5, 4], [1, 2, 6, 5], [2, 3, 7, 6], [3, 0, 4, 7]]; return new CSG(f.map(ix => poly(ix.map(i => c[i])))); }
// cylinder along axis 'x'|'y'|'z', centre (cx,cy,cz), radius r, from s to e along that axis
function cyl(axis, cx, cy, cz, r, s, e, n = 32) { const pts = (t) => { const a = []; for (let i = 0; i < n; i++) { const th = 2 * Math.PI * i / n, u = r * Math.cos(th), w = r * Math.sin(th);
      a.push(axis === 'z' ? [cx + u, cy + w, t] : axis === 'y' ? [cx + w, t, cz + u] : [t, cy + u, cz + w]); } return a; };
  const A = pts(s), B = pts(e), P = []; P.push(poly(A.slice().reverse())); P.push(poly(B));
  for (let i = 0; i < n; i++) { const j = (i + 1) % n; P.push(poly([A[i], A[j], B[j], B[i]])); }
  const c = new CSG(P); return c.volume() < 0 ? new CSG(c.p.map(q => { const k = q.clone(); k.flip(); return k; })) : c; }
// extrude a 2D polygon given in (u,v) along axis: axis 'y' => (u,v)=(x,z) extruded y from s to e
function prism(axis, pts2, s, e) { const m = (u, v, t) => axis === 'y' ? [u, t, v] : axis === 'x' ? [t, u, v] : [u, v, t];
  const A = pts2.map(([u, v]) => m(u, v, s)), B = pts2.map(([u, v]) => m(u, v, e)), P = [poly(A.slice().reverse()), poly(B)];
  for (let i = 0; i < A.length; i++) { const j = (i + 1) % A.length; P.push(poly([A[i], A[j], B[j], B[i]])); }
  const c = new CSG(P); return c.volume() < 0 ? new CSG(c.p.map(q => { const k = q.clone(); k.flip(); return k; })) : c; }
const U = (...a) => a.reduce((x, y) => x.union(y));
module.exports = { CSG, box, cyl, prism, U, V };
// --- watertight export: weld vertices, insert T-junction vertices on polygon edges, then fan-triangulate from a corner
CSG.prototype.cleanTris = function () {
  // snap: cluster vertices closer than 1e-3 mm to one canonical vertex
  const G = 1e-3, cell = new Map(), canon = [];
  const find = v => { const cx = Math.round(v.x / G), cy = Math.round(v.y / G), cz = Math.round(v.z / G);
    for (let dx = -1; dx <= 1; dx++) for (let dy = -1; dy <= 1; dy++) for (let dz = -1; dz <= 1; dz++) { const l = cell.get(`${cx + dx},${cy + dy},${cz + dz}`); if (l) for (const c of l) if (c.minus(v).len() < G) return c; }
    const k = `${cx},${cy},${cz}`; if (!cell.has(k)) cell.set(k, []); cell.get(k).push(v); canon.push(v); return v; };
  const polys = this.p.map(q => { const r = []; for (const v of q.v) { const c = find(v); if (!r.length || r[r.length - 1] !== c) r.push(c); } if (r.length > 1 && r[0] === r[r.length - 1]) r.pop(); return { r, n: q.plane.n }; }).filter(o => o.r.length >= 3);
  const P = canon;
  
  const out = [];
  for (let qi = 0; qi < polys.length; qi++) { const qv = polys[qi].r; const q0n = polys[qi].n;
    const vs = [];
    for (let i = 0; i < qv.length; i++) {
      const a = qv[i], b = qv[(i + 1) % qv.length], d = b.minus(a), L2 = d.dot(d);
      vs.push(a);
      const ins = [];
      for (const p of P) { const t = p.minus(a).dot(d) / L2; if (t <= 1e-6 || t >= 1 - 1e-6) continue;
        const c = a.plus(d.times(t)); if (c.minus(p).len() < 1e-3) ins.push([t, p]); }
      ins.sort((x, y) => x[0] - y[0]); for (const [, p] of ins) vs.push(p);
    }
    // ear clipping on a convex polygon that may contain collinear (T-junction) vertices: always clip a true corner
    const r = vs.slice();
    let guard = 0;
    while (r.length > 3 && guard++ < 10000) {
      const n = r.length; let k = -1;
      for (let i = 0; i < n && k < 0; i++) { const p = r[(i + n - 1) % n], c = r[i], nx = r[(i + 1) % n]; if (c.minus(p).cross(nx.minus(c)).dot(q0n) <= 1e-9) continue;
        // a valid ear: no other polygon vertex inside or on the triangle (this keeps chords off collinear T-junction points)
        let ok = true; for (let m = 0; m < n && ok; m++) { if (m === i || m === (i + n - 1) % n || m === (i + 1) % n) continue; const v = r[m];
          const e = (u, w) => w.minus(u).cross(v.minus(u)).dot(q0n); if (e(p, c) >= -1e-9 && e(c, nx) >= -1e-9 && e(nx, p) >= -1e-9) ok = false; }
        if (ok) k = i; }
      if (k < 0) break;
      out.push([r[(k + n - 1) % n], r[k], r[(k + 1) % n]]); r.splice(k, 1);
    }
    if (r.length === 3 && r[1].minus(r[0]).cross(r[2].minus(r[0])).len() > 1e-10) out.push(r);
  }
  return out;
};
CSG.prototype.stl = function (file, name) { const T = this.cleanTris(), buf = Buffer.alloc(84 + 50 * T.length); buf.write((name || 'part').padEnd(80, ' ').slice(0, 80), 0); buf.writeUInt32LE(T.length, 80);
  let o = 84; for (const [a, b, c] of T) { const n = b.minus(a).cross(c.minus(a)); const l = n.len() || 1; for (const k of [n.times(1 / l), a, b, c]) { buf.writeFloatLE(k.x, o); buf.writeFloatLE(k.y, o + 4); buf.writeFloatLE(k.z, o + 8); o += 12; } buf.writeUInt16LE(0, o); o += 2; }
  require('fs').writeFileSync(file, buf); return T.length; };
