const T0=Date.now();// Independent Gerber/Excellon checker: raster at RES mm
const fs = require('fs'), path = require('path');
const DIR = process.argv[2];
const RES = 0.025;
const W = 200, H = 100, PAD = 1; // board mm, margin
const NX = Math.round((W + 2 * PAD) / RES), NY = Math.round((H + 2 * PAD) / RES);
const px = x => (x + PAD) / RES, py = y => (y + PAD) / RES;

function parseGerber(file) {
  const txt = fs.readFileSync(path.join(DIR, file), 'utf8').replace(/\r/g, '');
  const ap = {}; const objs = []; let fmt = null, units = null;
  let x = 0, y = 0, cur = null, interp = 1, region = false, pol = 1, contour = [], ended = false;
  const errs = [];
  const toks = txt.split('\n').join('').match(/%[^%]*%|[^*%]*\*/g) || [];
  const num = s => parseInt(s, 10) / 1e5;
  for (let t of toks) {
    if (t.startsWith('%')) {
      const b = t.slice(1, -1);
      for (let c of b.split('*').filter(Boolean)) {
        let m;
        if ((m = c.match(/^FSLAX(\d)(\d)Y(\d)(\d)/))) fmt = c;
        else if (c.startsWith('MO')) units = c.slice(2);
        else if ((m = c.match(/^ADD(\d+)([CRO]),([\d.]+)(?:X([\d.]+))?/))) ap[m[1]] = { t: m[2], a: +m[3], b: m[4] ? +m[4] : +m[3] };
        else if (c.startsWith('AD')) errs.push('unsupported aperture ' + c);
        else if (c === 'LPD') pol = 1; else if (c === 'LPC') pol = 0;
      }
      continue;
    }
    t = t.slice(0, -1);
    if (t.startsWith('G04') || t === '') continue;
    if (t === 'M02') { ended = true; continue; }
    if (t === 'G36') { region = true; contour = []; continue; }
    if (t === 'G37') { if (contour.length > 2) objs.push({ k: 'reg', pts: contour, pol }); region = false; contour = []; continue; }
    if (t === 'G74') errs.push('single-quadrant mode G74 used');
    let m;
    if ((m = t.match(/^G54D(\d+)$/)) || (m = t.match(/^D(\d+)$/)) && +m[1] >= 10) { cur = m[1]; if (!ap[cur]) errs.push('undefined aperture D' + cur); continue; }
    let g = t.match(/^G0?([123])/); if (g) interp = +g[1];
    const X = t.match(/X(-?\d+)/), Y = t.match(/Y(-?\d+)/), I = t.match(/I(-?\d+)/), J = t.match(/J(-?\d+)/), D = t.match(/D0?([123])$/);
    if (!D) { if (!/^G(0?[123]|75|74)$/.test(t)) errs.push('unhandled ' + t); continue; }
    const nx = X ? num(X[1]) : x, ny = Y ? num(Y[1]) : y, d = +D[1];
    if (d === 2) { if (region) { if (contour.length > 2) objs.push({ k: 'reg', pts: contour, pol }); contour = [[nx, ny]]; } }
    else if (d === 3) objs.push({ k: 'fl', x: nx, y: ny, ap: ap[cur], d: cur, pol });
    else {
      let pts;
      if (interp === 1) pts = [[x, y], [nx, ny]];
      else {
        const cx = x + (I ? num(I[1]) : 0), cy = y + (J ? num(J[1]) : 0);
        const r = Math.hypot(x - cx, y - cy);
        let a0 = Math.atan2(y - cy, x - cx), a1 = Math.atan2(ny - cy, nx - cx);
        if (interp === 2) { while (a1 >= a0) a1 -= 2 * Math.PI; } else { while (a1 <= a0) a1 += 2 * Math.PI; }
        if (Math.abs(nx - x) < 1e-9 && Math.abs(ny - y) < 1e-9) a1 = a0 + (interp === 2 ? -2 : 2) * Math.PI;
        const n = Math.max(4, Math.ceil(Math.abs(a1 - a0) * r / 0.01));
        pts = []; for (let i = 0; i <= n; i++) { const a = a0 + (a1 - a0) * i / n; pts.push([cx + r * Math.cos(a), cy + r * Math.sin(a)]); }
        pts[pts.length - 1] = [nx, ny];
      }
      if (region) { if (!contour.length) contour.push([x, y]); contour.push(...pts.slice(1)); }
      else objs.push({ k: 'dr', pts, ap: ap[cur], d: cur, pol });
    }
    x = nx; y = ny;
  }
  if (!ended) errs.push('missing M02');
  return { fmt, units, ap, objs, errs };
}

function raster(g) {
  const A = new Uint8Array(NX * NY);
  const set = (i0, i1, j, v) => { if (j < 0 || j >= NY) return; i0 = Math.max(0, i0); i1 = Math.min(NX - 1, i1); A.fill(v, j * NX + i0, j * NX + i1 + 1); };
  const disc = (x, y, r, v) => { const cx = px(x), cy = py(y), R = r / RES; for (let j = Math.ceil(cy - R); j <= Math.floor(cy + R); j++) { const h = Math.sqrt(Math.max(0, R * R - (j - cy) ** 2)); set(Math.ceil(cx - h), Math.floor(cx + h), j, v); } };
  const rect = (x, y, w, h, v) => { for (let j = Math.ceil(py(y - h / 2) - 1e-6); j <= Math.floor(py(y + h / 2) + 1e-6); j++) set(Math.ceil(px(x - w / 2) - 1e-6), Math.floor(px(x + w / 2) + 1e-6), j, v); };
  const poly = (pts, v) => { // even-odd scanline
    const P = pts.map(p => [px(p[0]), py(p[1])]);
    let ymin = Infinity, ymax = -Infinity; for (const p of P) { ymin = Math.min(ymin, p[1]); ymax = Math.max(ymax, p[1]); }
    for (let j = Math.ceil(ymin); j <= Math.floor(ymax); j++) {
      const xs = []; for (let k = 0; k < P.length; k++) { const a = P[k], b = P[(k + 1) % P.length]; if ((a[1] <= j) !== (b[1] <= j)) xs.push(a[0] + (j - a[1]) * (b[0] - a[0]) / (b[1] - a[1])); }
      xs.sort((a, b) => a - b); for (let k = 0; k + 1 < xs.length; k += 2) set(Math.ceil(xs[k]), Math.floor(xs[k + 1]), j, v);
    }
  };
  const capsule = (a, b, r, v) => { // via polygon of hull + end discs
    const dx = b[0] - a[0], dy = b[1] - a[1], L = Math.hypot(dx, dy);
    disc(a[0], a[1], r, v); disc(b[0], b[1], r, v);
    if (L < 1e-9) return; const nx = -dy / L * r, ny = dx / L * r;
    poly([[a[0] + nx, a[1] + ny], [b[0] + nx, b[1] + ny], [b[0] - nx, b[1] - ny], [a[0] - nx, a[1] - ny]], v);
  };
  for (const o of g.objs) {
    if (o.k === 'reg') poly(o.pts, o.pol);
    else if (o.k === 'fl') { if (o.ap.t === 'C') disc(o.x, o.y, o.ap.a / 2, o.pol); else if (o.ap.t === 'O') { const r = Math.min(o.ap.a, o.ap.b) / 2, hx = o.ap.a / 2 - r, hy = o.ap.b / 2 - r; capsule([o.x - hx, o.y - hy], [o.x + hx, o.y + hy], r, o.pol); } else rect(o.x, o.y, o.ap.a, o.ap.b, o.pol); }
    else { if (o.ap.t !== 'C') throw 'rect draw'; for (let i = 0; i + 1 < o.pts.length; i++) capsule(o.pts[i], o.pts[i + 1], o.ap.a / 2, o.pol); }
  }
  return A;
}

function label(A) { // 4-connected CCL
  const L = new Int32Array(NX * NY); let n = 0; const st = new Int32Array(NX * NY);
  for (let p = 0; p < A.length; p++) if (A[p] && !L[p]) { n++; let sp = 0; st[sp++] = p; L[p] = n; while (sp) { const q = st[--sp], i = q % NX; for (const r of [q - 1, q + 1, q - NX, q + NX]) { if (r < 0 || r >= A.length) continue; if ((r === q - 1 && i === 0) || (r === q + 1 && i === NX - 1)) continue; if (A[r] && !L[r]) { L[r] = n; st[sp++] = r; } } } }
  return { L, n };
}

function parseDrill(file) {
  const txt = fs.readFileSync(path.join(DIR, file), 'utf8').replace(/\r/g, '').split('\n');
  const tools = {}; let t = null, x = 0, y = 0; const hits = []; const notes = [];
  let hdr = true;
  for (const l of txt) {
    let m;
    if (l === '%') { hdr = false; continue; }
    if (hdr) { if ((m = l.match(/^T(\d+)C([\d.]+)/))) tools[m[1]] = +m[2]; if (/FORMAT|TZ|LZ|INCH|METRIC/.test(l)) notes.push(l); continue; }
    if ((m = l.match(/^T(\d+)$/))) { t = m[1]; continue; }
    if ((m = l.match(/^X(-?\d+)Y(-?\d+)G85X(-?\d+)Y(-?\d+)$/))) { const [x1, y1, x2, y2] = m.slice(1).map(v => +v / 1e5); const n = Math.max(1, Math.ceil(Math.hypot(x2 - x1, y2 - y1) / 0.1)); for (let k = 0; k <= n; k++) hits.push({ x: x1 + (x2 - x1) * k / n, y: y1 + (y2 - y1) * k / n, d: tools[t], slot: true }); x = x2; y = y2; notes.push('slot ' + l); continue; }
    if ((m = l.match(/^R(\d+)(?:X(-?\d+))?(?:Y(-?\d+))?/))) { const dx = m[2] ? +m[2] / 1e5 : 0, dy = m[3] ? +m[3] / 1e5 : 0; for (let k = 0; k < +m[1]; k++) { x += dx; y += dy; hits.push({ x, y, d: tools[t] }); } continue; }
    if ((m = l.match(/^(?:X(-?\d+))?(?:Y(-?\d+))?$/)) && (m[1] || m[2])) { if (m[1]) x = +m[1] / 1e5; if (m[2]) y = +m[2] / 1e5; hits.push({ x, y, d: tools[t] }); continue; }
  }
  return { tools, hits, notes };
}

// ---------------- run
const files = fs.readdirSync(DIR).filter(f => /\.g(tl|bl|ts|bs|tp|bp|to|bo|ko)$/.test(f));
const G = {}; const out = { files: {} };
for (const f of files) { G[f] = parseGerber(f); const xs = []; let bb = [1e9, 1e9, -1e9, -1e9];
  for (const o of G[f].objs) { const pts = o.k === 'fl' ? [[o.x, o.y]] : o.pts; const r = o.ap ? Math.max(o.ap.a, o.ap.b) / 2 : 0; for (const p of pts) { bb[0] = Math.min(bb[0], p[0] - r); bb[1] = Math.min(bb[1], p[1] - r); bb[2] = Math.max(bb[2], p[0] + r); bb[3] = Math.max(bb[3], p[1] + r); } }
  const drawW = {}; for (const o of G[f].objs) if (o.k === 'dr') drawW[o.ap.a] = (drawW[o.ap.a] || 0) + 1;
  out.files[f] = { fmt: G[f].fmt, units: G[f].units, objs: G[f].objs.length, flashes: G[f].objs.filter(o => o.k === 'fl').length, regions: G[f].objs.filter(o => o.k === 'reg').length, clear: G[f].objs.filter(o => !o.pol).length, bbox: bb.map(v => +v.toFixed(4)), drawWidths: drawW, errs: G[f].errs };
}
const pth = parseDrill('CAR-PTH.drl'), npth = parseDrill('CAR-NPTH.drl');
const cnt = h => h.reduce((a, b) => (a[b.d] = (a[b.d] || 0) + 1, a), {});
out.drill = { pthCount: pth.hits.length, pthTools: cnt(pth.hits), npthCount: npth.hits.length, npth: npth.hits, headerFormatLines: pth.notes };
const allH = pth.hits.map(h => ({ ...h, p: 1 })).concat(npth.hits.map(h => ({ ...h, p: 0 })));
out.drill.outOfBoard = allH.filter(h => h.x - h.d / 2 < 0 || h.x + h.d / 2 > W || h.y - h.d / 2 < 0 || h.y + h.d / 2 > H).length;
let hh = { d: 1e9 }; for (let i = 0; i < allH.length; i++) for (let j = i + 1; j < allH.length; j++) { if (allH[i].slot && allH[j].slot && Math.hypot(allH[i].x - allH[j].x, allH[i].y - allH[j].y) < 3) continue; const d = Math.hypot(allH[i].x - allH[j].x, allH[i].y - allH[j].y) - allH[i].d / 2 - allH[j].d / 2; if (d < hh.d) hh = { d: +d.toFixed(4), a: allH[i], b: allH[j] }; }
out.drill.minHoleToHole = hh;
out.drill.minHoleToEdge = +Math.min(...allH.map(h => Math.min(h.x, W - h.x, h.y, H - h.y) - h.d / 2)).toFixed(4);
const dup = []; for (let i = 0; i < allH.length; i++) for (let j = i + 1; j < allH.length; j++) if (!(allH[i].slot && allH[j].slot) && Math.hypot(allH[i].x - allH[j].x, allH[i].y - allH[j].y) < 0.01) dup.push([allH[i], allH[j]]); out.drill.duplicates = dup.length;

// Outline
const ek = G['CAR-Edge_Cuts.gko']; out.outline = ek.objs.map(o => o.pts.map(p => p.map(v => +v.toFixed(4))));

// Copper raster
const F = raster(G['CAR-F_Cu.gtl']), B = raster(G['CAR-B_Cu.gbl']);
const fm = raster(G['CAR-F_Mask.gts']), bm = raster(G['CAR-B_Mask.gbs']);
const fs_ = raster(G['CAR-F_Silk.gto']), bs_ = raster(G['CAR-B_Silk.gbo']);
const fp = raster(G['CAR-F_Paste.gtp']), bp = raster(G['CAR-B_Paste.gbp']);
const idx = (x, y) => Math.round(py(y)) * NX + Math.round(px(x));

// annular ring per PTH per layer: largest r such that full ring of copper around hole (radial scan 72 dirs)
function ring(A, h) { let mn = 1e9; for (let k = 0; k < 72; k++) { const a = k * Math.PI / 36; let r = h.d / 2; while (r < h.d / 2 + 2 && A[idx(h.x + r * Math.cos(a), h.y + r * Math.sin(a))]) r += RES; mn = Math.min(mn, r - h.d / 2); } return mn; }
const rings = pth.hits.map(h => ({ ...h, f: ring(F, h), b: ring(B, h), cf: F[idx(h.x, h.y)], cb: B[idx(h.x, h.y)] }));
out.pth = { missingCopperTop: rings.filter(r => !r.cf).length, missingCopperBot: rings.filter(r => !r.cb).length };
const byTool = {}; for (const r of rings) { const k = r.d; const m = Math.min(r.f, r.b); if (!byTool[k] || m < byTool[k].ring) byTool[k] = { ring: +m.toFixed(3), x: r.x, y: r.y }; } out.pth.minAnnularByTool = byTool;
// NPTH copper clearance
function nearestCu(A, x, y, r0) { let r = r0; while (r < r0 + 3) { for (let k = 0; k < 360; k++) { const a = k * Math.PI / 180; if (A[idx(x + r * Math.cos(a), y + r * Math.sin(a))]) return r - r0; } r += RES; } return 99; }
out.npthClear = npth.hits.map(h => ({ x: h.x, y: h.y, top: +nearestCu(F, h.x, h.y, h.d / 2).toFixed(3), bot: +nearestCu(B, h.x, h.y, h.d / 2).toFixed(3) }));

// Connectivity across layers via PTH
const lf = label(F), lb = label(B);
const par = new Int32Array(lf.n + lb.n + 1).map((_, i) => i); const find = a => { while (par[a] !== a) a = par[a] = par[par[a]]; return a; };
for (const h of pth.hits) { const a = lf.L[idx(h.x, h.y)], b = lb.L[idx(h.x, h.y)]; if (a && b) par[find(a)] = find(lf.n + b); }
const roots = new Set(); for (let i = 1; i <= lf.n; i++) roots.add(find(i)); for (let i = 1; i <= lb.n; i++) roots.add(find(lf.n + i));
out.conn = { topIslands: lf.n, botIslands: lb.n, netsFromCopper: roots.size };
// min copper spacing between different nets per layer
function spacing(A, Lb, off, maxmm) {
  const R = Math.ceil(maxmm / RES); const offs = []; for (let dj = -R; dj <= R; dj++) for (let di = -R; di <= R; di++) { const d = Math.hypot(di, dj); if (d <= R && d > 0) offs.push([di, dj, d]); } offs.sort((a, b) => a[2] - b[2]);
  let best = { d: 1e9 }; const hist = {};
  for (let j = 1; j < NY - 1; j++) for (let i = 1; i < NX - 1; i++) { const p = j * NX + i; if (!A[p]) continue; if (A[p - 1] && A[p + 1] && A[p - NX] && A[p + NX]) continue; const n0 = find(Lb[p] + off);
    for (const [di, dj, d] of offs) {  const q = (j + dj) * NX + i + di; if (q < 0 || q >= A.length || !A[q]) continue; if (find(Lb[q] + off) !== n0) { const mm = d * RES; if (mm < best.d * RES || best.d === 1e9) {} if (d < best.d) best = { d, x: +(i * RES - PAD).toFixed(3), y: +(j * RES - PAD).toFixed(3) }; const b = (Math.floor(mm * 1000 / 25) * 25 / 1000).toFixed(3); hist[b] = (hist[b] || 0) + 1; break; } } }
  return { minmm: +(best.d * RES).toFixed(3), at: [best.x, best.y], hist };
}
console.error("t",Date.now()-T0);out.spacingTop = spacing(F, lf.L, 0, 0.2); out.spacingBot = spacing(B, lb.L, lf.n, 0.2);
// copper to edge
function edge(A) { let m = 1e9, at; for (let j = 0; j < NY; j++) for (let i = 0; i < NX; i++) if (A[j * NX + i]) { const x = i * RES - PAD, y = j * RES - PAD, d = Math.min(x, W - x, y, H - y); if (d < m) { m = d; at = [+x.toFixed(3), +y.toFixed(3)]; } } return { min: +m.toFixed(3), at }; }
out.edgeTop = edge(F); out.edgeBot = edge(B);
// narrow copper (necks) : pixels not covered by opening with radius r
function necks(A, rmm) { const r = Math.round(rmm / RES); const er = new Uint8Array(A.length); const offs = []; for (let dj = -r; dj <= r; dj++) for (let di = -r; di <= r; di++) if (di * di + dj * dj <= r * r) offs.push(dj * NX + di);
  // erosion
  for (let p = 0; p < A.length; p++) { if (!A[p]) continue; let ok = 1; for (const o of offs) if (!A[p + o]) { ok = 0; break; } er[p] = ok; }
  const di_ = new Uint8Array(A.length); for (let p = 0; p < A.length; p++) if (er[p]) for (const o of offs) di_[p + o] = 1;
  let n = 0; const pts = []; for (let p = 0; p < A.length; p++) if (A[p] && !di_[p]) { n++; if (pts.length < 2000) pts.push(p); }
  return n; }
out.thinCopperPixelsBelow0p1mm = { top: necks(F, 0.045), bot: necks(B, 0.045) };
// mask openings over copper / silk on openings / paste without copper
function overlap(A, Bm) { let n = 0; for (let p = 0; p < A.length; p++) if (A[p] && Bm[p]) n++; return +(n * RES * RES).toFixed(4); }
function notIn(A, Bm) { let n = 0; for (let p = 0; p < A.length; p++) if (A[p] && !Bm[p]) n++; return +(n * RES * RES).toFixed(4); }
out.silkOnMaskOpening_mm2 = { top: overlap(fs_, fm), bot: overlap(bs_, bm) };
{ const cells = {}; for (let p = 0; p < fs_.length; p++) if (fs_[p] && fm[p]) { const x = (p % NX) * RES - PAD, y = Math.floor(p / NX) * RES - PAD; const k = Math.round(x) + ',' + Math.round(y); cells[k] = (cells[k] || 0) + 1; } out.silkOnMaskAt = Object.entries(cells).sort((a, b) => b[1] - a[1]).slice(0, 30).map(([k, v]) => k + ':' + (v * RES * RES).toFixed(3)); }
out.silkOutsideBoard = (() => { let n = 0; for (const A of [fs_, bs_]) for (let j = 0; j < NY; j++) for (let i = 0; i < NX; i++) if (A[j * NX + i]) { const x = i * RES - PAD, y = j * RES - PAD; if (x < 0 || x > W || y < 0 || y > H) n++; } return n; })();
out.pasteWithoutCopper_mm2 = { top: notIn(fp, F), bot: notIn(bp, B) };
out.maskOpeningWithoutCopper_mm2 = { top: notIn(fm, F), bot: notIn(bm, B) };
// via tenting: 0.3mm holes whose centre lies in mask opening
out.viasExposed = { top: pth.hits.filter(h => h.d === 0.3 && fm[idx(h.x, h.y)]).length, bot: pth.hits.filter(h => h.d === 0.3 && bm[idx(h.x, h.y)]).length };
out.pthNotInMask = { top: pth.hits.filter(h => h.d > 0.3 && !fm[idx(h.x, h.y)]).length, bot: pth.hits.filter(h => h.d > 0.3 && !bm[idx(h.x, h.y)]).length };
// mask dam (min web between separate openings)
function dam(M) { const l = label(M); const R = Math.ceil(0.15 / RES); let best = 1e9, at; const offs=[]; for (let dj=-R;dj<=R;dj++) for(let di=-R;di<=R;di++){const d=Math.hypot(di,dj); if(d>0&&d<=R) offs.push([di,dj,d]);} offs.sort((a,b)=>a[2]-b[2]);
  for (let j = 1; j < NY - 1; j++) for (let i = 1; i < NX - 1; i++) { const p = j * NX + i; if (!M[p] || (M[p - 1] && M[p + 1] && M[p - NX] && M[p + NX])) continue;
    for (const [di,dj,d] of offs) { if (d >= best) break; const q = (j + dj) * NX + i + di; if (M[q] && l.L[q] !== l.L[p]) { best = d; at = [+(i * RES - PAD).toFixed(3), +(j * RES - PAD).toFixed(3)]; break; } } }
  return { min: best === 1e9 ? '>0.15' : +(best * RES).toFixed(3), at, openings: l.n }; }
out.maskDam = { top: dam(fm), bot: dam(bm) };
// SMD pads (flashes without drill) missing paste
const drillAt = (x, y) => allH.some(h => Math.hypot(h.x - x, h.y - y) < 0.05);
function smdNoPaste(gf, P) { return gf.objs.filter(o => o.k === 'fl' && o.ap.t === 'R' && o.pol && !drillAt(o.x, o.y) && !P[idx(o.x, o.y)]).map(o => [o.x, o.y, o.ap.a, o.ap.b]); }
out.smdPadsWithoutPaste = { top: smdNoPaste(G['CAR-F_Cu.gtl'], fp), bot: smdNoPaste(G['CAR-B_Cu.gbl'], bp) };

// ---- netlist vs copper: every pin of a net must sit on the same copper group, different nets never share one
{ const pins=fs.readFileSync(__dirname+"/pins.txt","utf8").trim().split(/\r?\n/).map(l=>l.split("|")).filter(p=>p[1]!=="");
  const grp=p=>{const x=+p[3],y=+p[4];const a=lf.L[idx(x,y)];if(a)return find(a);const b=lb.L[idx(x,y)];return b?find(lf.n+b):0};
  const byNet={},byGrp={};let noCu=[];
  for(const p of pins){const g=grp(p);if(!g){noCu.push(p[0]+"."+p[1]);continue}const n=p[2]||("NC:"+p[0]+"."+p[1]);(byNet[n]=byNet[n]||new Set()).add(g);(byGrp[g]=byGrp[g]||new Set()).add(n)}
  const split=Object.entries(byNet).filter(([n,v])=>!n.startsWith("NC:")&&v.size>1).map(([n,v])=>n+":"+v.size);
  const shorts=Object.values(byGrp).filter(v=>v.size>1).map(v=>[...v].join("+"));
  const floating=[...roots].filter(r=>!byGrp[r]).length;
  out.netCheck={pins:pins.length,nets:Object.keys(byNet).filter(n=>!n.startsWith("NC:")).length,split,shorts,pinsWithoutCopper:noCu,floatingCopperGroups:floating};
  { const fl=new Set([...roots].filter(r=>!byGrp[r])); const seen={};
    for(let p=0;p<lf.L.length;p++){ if(lf.L[p]){const r=find(lf.L[p]); if(fl.has(r)){const k='T'+r; if(!seen[k])seen[k]={n:0,x:p%NX*RES-PAD,y:Math.floor(p/NX)*RES-PAD}; seen[k].n++;}}
      if(lb.L[p]){const r=find(lf.n+lb.L[p]); if(fl.has(r)){const k='B'+r; if(!seen[k])seen[k]={n:0,x:p%NX*RES-PAD,y:Math.floor(p/NX)*RES-PAD}; seen[k].n++;}}}
    out.netCheck.floatingAt=Object.entries(seen).map(([k,v])=>k[0]+' '+v.x.toFixed(2)+','+v.y.toFixed(2)+' area='+(v.n*RES*RES).toFixed(3)); }
}
console.log(JSON.stringify(out, (k, v) => k === 'npth' ? v.map(h => [h.x, h.y, h.d]) : v, 1));
// save small previews (PGM) for rendering
const S = 4; const w = Math.floor(NX / S), h = Math.floor(NY / S); const img = Buffer.alloc(w * h * 3);
for (let j = 0; j < h; j++) for (let i = 0; i < w; i++) { const p = (NY - 1 - j * S) * NX + i * S; const o = (j * w + i) * 3; let r = 20, g = 60, b = 30; if (B[p]) { r = 40; g = 90; b = 200; } if (F[p]) { r = 220; g = 120; b = 40; } if (F[p] && B[p]) { r = 230; g = 170; b = 90; } if (fs_[p]) { r = g = b = 250; } img[o] = r; img[o + 1] = g; img[o + 2] = b; }
for (const hd of allH) { const ci = Math.round(px(hd.x) / S), cj = h - 1 - Math.round(py(hd.y) / S), rr = hd.d / 2 / RES / S; for (let dj = -rr; dj <= rr; dj++) for (let di = -rr; di <= rr; di++) if (di * di + dj * dj <= rr * rr) { const o = ((cj + Math.round(dj)) * w + ci + Math.round(di)) * 3; if (o >= 0 && o < img.length) { img[o] = 0; img[o + 1] = 0; img[o + 2] = 0; } } }
fs.writeFileSync(process.argv[3], Buffer.concat([Buffer.from(`P6 ${w} ${h} 255\n`), img]));
