"""Real-building world for simreal.c, from a manual lap log (drive.py csv).

python test/mkworld.py ../pc_tools/logs/run_20261210_070913.csv test/world_2f.txt [--gscale 0.965]

Dead-reckons the car path (gyro heading + speed model 1.15*(cmd-310) mm/s, same as plotlog.py), turns every side / front
TF-Luna reading into a wall point, joins neighbouring points of the same sensor into wall segments.
The log ends ~1.5 m past the start: points after the car comes back to the start are dropped so the start area is not
drawn twice with the dead-reckoning error.
Output (metres): "start x y heading_deg", "turn x y" for each human corner, then "seg x1 y1 x2 y2" lines.
"""
import sys, os, math
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'pc_tools'))
import plotlog as pl

JOIN_M = 0.45      # neighbouring wall points closer than this are one wall
CAR_W = 99


CARVE_N = 1


def main():
    a = sys.argv[1:]
    src, dst = a[0], a[1]
    gs = float(a[a.index('--gscale') + 1]) if '--gscale' in a else 1.0
    global CARVE_N
    CARVE_N = int(a[a.index('--carve') + 1]) if '--carve' in a else 1   # beams through a wall point before it is dropped
    rows = pl.load(src)
    i0 = next(i for i, r in enumerate(rows) if r['ml'] or r['mr'])
    rows = rows[i0:]
    y0 = rows[0]['yaw']
    x = y = d = 0.0
    pts = {'L': [], 'R': [], 'F': []}
    path = []
    rays = []          # (origin x, y, direction x, y, range m): the space before each hit is free
    for i, r in enumerate(rows):
        if i:
            q = rows[i - 1]
            dt = (r['tm'] - q['tm']) / 1000.0
            if not (0 < dt < 1): dt = 0
            v = (pl.speed_mm_s(q['ml'], 1.15, 310, q['vb']) + pl.speed_mm_s(q['mr'], 1.15, 310, q['vb'])) / 2.0
            h = math.radians((q['yaw'] - y0) * gs)
            x += v * dt * math.cos(h); y += v * dt * math.sin(h); d += v * dt
        h = math.radians((r['yaw'] - y0) * gs)
        path.append((x, y, d))
        if d > 150000 and math.hypot(x, y) < 2500:      # back at the start: stop collecting
            break
        c, s = math.cos(h), math.sin(h)
        for key, val, nx, ny in (('L', r['L'], -s, c), ('R', r['R'], s, -c)):
            if 0 < val < 8000:
                off = val + CAR_W / 2
                pts[key].append((i, (x + 110 * c + off * nx) / 1000, (y + 110 * s + off * ny) / 1000))
                rays.append(((x + 110 * c) / 1000, (y + 110 * s) / 1000, nx, ny, off / 1000))
            else:
                pts[key].append(None)
        if 0 < r['F'] < 8000:
            pts['F'].append((i, (x + (r['F'] + 120) * c) / 1000, (y + (r['F'] + 120) * s) / 1000))
            rays.append(((x + 120 * c) / 1000, (y + 120 * s) / 1000, c, s, r['F'] / 1000))
        else:
            pts['F'].append(None)
    # chains of joined points: long chains are walls, short ones (< 0.4 m) may be door frames, furniture, people or
    # sensor saturation (< 20 cm reads 150): the car still sees them, but touching one is a warning, not a crash
    segs, obs = [], []

    def flush(key, chain):
        if not chain: return
        length = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(chain, chain[1:]))
        if len(chain) == 1:
            if key == 'F': return                      # lone front hit: people walking by
            pcs = [(chain[0][0] - 0.02, chain[0][1], chain[0][0] + 0.02, chain[0][1])]
        else:
            pcs = [(a[0], a[1], b[0], b[1]) for a, b in zip(chain, chain[1:])]
        (segs if length >= 0.4 else obs).extend(pcs)

    # free-space carving: a wall point that later (or earlier) beams went straight through is a mis-placed hit
    # (heading error while turning), not a wall. Count beams through each 10 cm cell, stop 25 cm short of each hit.
    G = 0.10
    free = {}
    for ox, oy, dx, dy, rng in rays:
        k = 0.0
        while k < rng - 0.25:
            cell = (int(math.floor((ox + dx * k) / G)), int(math.floor((oy + dy * k) / G)))
            free[cell] = free.get(cell, 0) + 1
            k += G
    carved = 0
    for key in 'LRF':
        for n, p in enumerate(pts[key]):
            if p and free.get((int(math.floor(p[1] / G)), int(math.floor(p[2] / G))), 0) >= CARVE_N:
                pts[key][n] = None; carved += 1
    print('carved %d wall points that beams passed through' % carved)
    for key in 'LRF':
        prev, chain = None, []
        for p in pts[key]:
            if p and prev and math.hypot(p[1] - prev[1], p[2] - prev[2]) < JOIN_M:
                chain.append((p[1], p[2]))
            else:
                flush(key, chain); chain = [(p[1], p[2])] if p else []
            prev = p
        flush(key, chain)
    turns = pl.replay_turns(os.path.abspath(src), 850, gs) or []
    with open(dst, 'w') as f:
        f.write('start 0 0 0\n')
        for kind, t, left in turns:
            j = min(range(len(path)), key=lambda k: abs(rows[min(k, len(rows) - 1)]['t'] - t))
            f.write('turn %.3f %.3f\n' % (path[j][0] / 1000, path[j][1] / 1000))
        for k in range(0, len(path), 3):
            f.write('hp %.3f %.3f\n' % (path[k][0] / 1000, path[k][1] / 1000))
        for s in segs:
            f.write('seg %.3f %.3f %.3f %.3f\n' % s)
        for s in obs:
            f.write('obs %.3f %.3f %.3f %.3f\n' % s)
    print('rows used %d of %d, path %.1f m, walls %d, short pieces %d, end %.2f m from start' % (len(path), len(rows), path[-1][2] / 1000, len(segs), len(obs),
          math.hypot(path[-1][0], path[-1][1]) / 1000))


if __name__ == '__main__':
    main()
