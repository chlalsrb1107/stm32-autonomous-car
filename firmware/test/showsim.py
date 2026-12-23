"""Draw simreal runs over the real-building world: python test/showsim.py test/world_2f.txt out.html run1.csv [run2.csv ...]"""
import sys, csv, html

COL = {'RUN': '#1f6feb', 'TURN': '#e8590c', 'SETTLE': '#2f9e44', 'DIAG': '#9c36b5', 'STOP': '#000'}


def main():
    world, out, runs = sys.argv[1], sys.argv[2], sys.argv[3:]
    segs, turns, hp, obs = [], [], [], []
    for line in open(world):
        p = line.split()
        if p[0] == 'seg': segs.append(tuple(map(float, p[1:5])))
        elif p[0] == 'turn': turns.append(tuple(map(float, p[1:3])))
        elif p[0] == 'hp': hp.append(tuple(map(float, p[1:3])))
        elif p[0] == 'obs': obs.append(tuple(map(float, p[1:5])))
    xs = [s[0] for s in segs] + [s[2] for s in segs]; ys = [s[1] for s in segs] + [s[3] for s in segs]
    x0, x1, y0, y1 = min(xs) - 1, max(xs) + 1, min(ys) - 1, max(ys) + 1
    S = 900 / max(x1 - x0, y1 - y0)
    W, H = int((x1 - x0) * S), int((y1 - y0) * S)
    X = lambda x: (x - x0) * S
    Y = lambda y: H - (y - y0) * S
    o = ['<!doctype html><meta charset="utf-8"><body style="font-family:sans-serif">']
    for r in runs:
        o.append('<h3>%s</h3>' % html.escape(r))
        o.append('<svg width="%d" height="%d" data-x0="%.3f" data-y0="%.3f" data-s="%.4f" data-h="%d" style="border:1px solid #ccc;background:#fff">' % (W, H, x0, y0, S, H))
        o.append('<path d="%s" stroke="#999" stroke-width="1.2" fill="none"/>' % ''.join('M%.1f %.1fL%.1f %.1f' % (X(a), Y(b), X(c), Y(d)) for a, b, c, d in segs))
        o.append('<path d="%s" stroke="#c92a2a" stroke-width="2" fill="none"/>' % ''.join('M%.1f %.1fL%.1f %.1f' % (X(a), Y(b), X(c), Y(d)) for a, b, c, d in obs))
        o.append('<polyline points="%s" fill="none" stroke="#f08c00" stroke-width="1.5" stroke-dasharray="4,3"/>' % ' '.join('%.1f,%.1f' % (X(a), Y(b)) for a, b in hp))
        for i, (a, b) in enumerate(turns):
            o.append('<circle cx="%.1f" cy="%.1f" r="7" fill="none" stroke="#e8590c" stroke-width="2"/><text x="%.1f" y="%.1f" font-size="11" fill="#e8590c">사람 %d</text>' % (X(a), Y(b), X(a) + 9, Y(b) - 6, i + 1))
        rows = list(csv.DictReader(open(r)))
        for i in range(1, len(rows)):
            a, b = rows[i - 1], rows[i]
            o.append('<line x1="%.1f" y1="%.1f" x2="%.1f" y2="%.1f" stroke="%s" stroke-width="2.5"/>' % (X(float(a['x'])), Y(float(a['y'])), X(float(b['x'])), Y(float(b['y'])), COL.get(b['state'], '#888')))
        if rows:
            e = rows[-1]; o.append('<circle cx="%.1f" cy="%.1f" r="5" fill="#000"/>' % (X(float(e['x'])), Y(float(e['y']))))
        o.append('<circle cx="%.1f" cy="%.1f" r="5" fill="#1f6feb"/>' % (X(0), Y(0)))
        o.append('<text x="8" y="16" font-size="12">회색 = 벽(기록) · 빨강 = 짧은 물체(문틀/사람?) · 파랑 RUN · 주황 TURN · 초록 SETTLE · 보라 DIAG · 주황 점선 = 사람 경로 · ○ = 사람 기록의 코너 판단 지점 · 검은 점 = 끝</text></svg>')
    open(out, 'w', encoding='utf-8').write('\n'.join(o))
    print('saved', out)


if __name__ == '__main__':
    main()
