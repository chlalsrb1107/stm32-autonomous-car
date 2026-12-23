"""주행 기록(csv) -> 그래프 HTML (외부 라이브러리 없음)

python plotlog.py logs/run_20261209_190000.csv [--k 1.15] [--dead 310] [--gscale 1] [--speed 0]
  --k, --dead  속도 추정 mm/s = k × (모터 명령 − dead)  (2026-12-10 실측: 650 → 0.39 m/s, 850 → 0.655 m/s)
  --gscale     기록된 yaw에 곱할 자이로 배율 (gscale 넣기 전 펌웨어로 찍은 기록은 0.965)
  --speed      모터를 안 쓴 기록(손으로 민 경우) 일정 속도 mm/s 로 가정
결과: 같은 이름의 .html (브라우저로 열기)
 - 요약: 시간, 수신 끊김, 센서 무효 비율, 배터리
 - 시간 그래프: 왼쪽/오른쪽/정면 거리, 복도 폭, 방향(yaw), 모터, 표시(M)
 - 추정 지도: 방향 + 추정 속도로 경로를 그리고 좌우 벽 점을 찍음 (엔코더가 없어 길이는 대략값)
 - 코너 목록: 방향이 크게 바뀐 구간과 그 직전 정면 거리
"""
import sys, csv, math, os, html

CAR_W = 99        # mm between the two side-Luna lenses
INVALID = 8190
CLIP = 4000       # side distance shown up to 4 m


def load(path):
    rows = []
    with open(path, encoding='utf-8') as f:
        for r in csv.DictReader(f):
            try:
                rows.append({'t': float(r['pc_s']), 'tm': int(r['t_ms']), 'L': int(r['L_mm']), 'R': int(r['R_mm']), 'F': int(r['F_mm']),
                             'yaw': float(r['yaw_deg']), 'ml': int(r['ml']), 'mr': int(r['mr']), 'state': r['state'],
                             'vb': float(r['vbat']) if r['vbat'] not in ('', 'nan') else float('nan'), 'mark': r.get('mark', '')})
            except (ValueError, KeyError):
                pass
    return rows


def svg_chart(title, rows, series, ymin, ymax, h=170, marks=True):
    """series: list of (label, color, fn(row)->value or None)"""
    W, L, R, T, B = 1000, 55, 10, 22, 22
    t0, t1 = rows[0]['t'], rows[-1]['t'] if rows[-1]['t'] > rows[0]['t'] else rows[0]['t'] + 1
    X = lambda t: L + (t - t0) / (t1 - t0) * (W - L - R)
    Y = lambda v: T + (1 - (min(max(v, ymin), ymax) - ymin) / (ymax - ymin)) * (h - T - B)
    o = ['<svg width="%d" height="%d" style="background:#fff;border:1px solid #ccc">' % (W, h),
         '<text x="%d" y="15" font-size="13" font-weight="bold">%s</text>' % (L, html.escape(title))]
    for i in range(6):
        v = ymin + (ymax - ymin) * i / 5; y = Y(v)
        o.append('<line x1="%d" x2="%d" y1="%.1f" y2="%.1f" stroke="#eee"/><text x="%d" y="%.1f" font-size="10" text-anchor="end">%g</text>' % (L, W - R, y, y, L - 4, y + 3, round(v, 1)))
    step = max(1, int((t1 - t0) / 10 / 5) * 5) if t1 - t0 > 20 else 2
    t = 0.0
    while t0 + t <= t1:
        x = X(t0 + t); o.append('<line x1="%.1f" x2="%.1f" y1="%d" y2="%d" stroke="#f3f3f3"/><text x="%.1f" y="%d" font-size="10" text-anchor="middle">%gs</text>' % (x, x, T, h - B, x, h - 6, t)); t += step
    if marks:
        for r in rows:
            if r['mark']:
                x = X(r['t']); o.append('<line x1="%.1f" x2="%.1f" y1="%d" y2="%d" stroke="#e0a000" stroke-dasharray="3,2"/><text x="%.1f" y="%d" font-size="10" fill="#b07000">%s</text>' % (x, x, T, h - B, x + 2, T + 10, html.escape(r['mark'])))
    for k, (label, color, fn) in enumerate(series):
        pts, segs = [], []
        for r in rows:
            v = fn(r)
            if v is None:
                if pts: segs.append(pts); pts = []
            else:
                pts.append('%.1f,%.1f' % (X(r['t']), Y(v)))
        if pts: segs.append(pts)
        for s in segs:
            o.append('<polyline fill="none" stroke="%s" stroke-width="1.4" points="%s"/>' % (color, ' '.join(s)))
        o.append('<text x="%d" y="15" font-size="12" fill="%s">■ %s</text>' % (L + 260 + k * 150, color, html.escape(label)))
    o.append('</svg>')
    return '\n'.join(o)


def side(v):
    return None if v >= INVALID or v <= 0 else min(v, CLIP)


VREF = 6.09   # battery volts under load when k 1.15 was fitted (2026-12-10 lap median)


def speed_mm_s(pm, k, dead, vb=None):
    """floor speed from the motor command: 2026-12-10 corridor, 650 -> 0.39 m/s, 850 -> 0.655 m/s (k 1.15, dead 310) at 6.09 V.
    Speed goes with the battery voltage (2026-12-11 lap at 7.6 V: 1.23x faster), so pass the logged vbat"""
    pm = abs(pm)
    sc = vb / VREF if vb and vb == vb and 3.0 < vb < 10.0 else 1.0
    return max(0.0, k * sc * (pm - dead))


def estimate_path(rows, k, dead, const_speed, gscale):
    """returns path points, wall points and the travel (mm) at each row. Heading = (yaw - start yaw) * gscale,
    so the first corridor is drawn along +x"""
    x = y = 0.0; P, WL, WR, D = [], [], [], []; dist = 0.0
    y0 = rows[0]['yaw']
    head = lambda r: math.radians((r['yaw'] - y0) * gscale)
    for i, r in enumerate(rows):
        if i:
            dt = (r['tm'] - rows[i - 1]['tm']) / 1000.0
            if not (0 < dt < 1): dt = 0
            q = rows[i - 1]
            v = const_speed if const_speed else (speed_mm_s(q['ml'], k, dead, q['vb']) + speed_mm_s(q['mr'], k, dead, q['vb'])) / 2.0
            a = head(q)
            x += v * dt * math.cos(a); y += v * dt * math.sin(a); dist += v * dt
        a = head(r); P.append((x, y)); D.append(dist)
        if side(r['L']) and r['L'] < CLIP: WL.append((x - (r['L'] + CAR_W / 2) * math.sin(a), y + (r['L'] + CAR_W / 2) * math.cos(a)))   # left normal (-sin, cos)
        if side(r['R']) and r['R'] < CLIP: WR.append((x + (r['R'] + CAR_W / 2) * math.sin(a), y - (r['R'] + CAR_W / 2) * math.cos(a)))
    return P, WL, WR, D


# course-map windows (m) of the firmware (control.c ctrl_defaults): window 0 = start -> corner 1, i = corner i -> next
MAP_WIN = [(10, 40), (30, 62), (36, 72), (27, 56), (35, 68)]


def replay_turns(path, base, gscale, course=0, map_on=1):
    """run the firmware corner logic (firmware/test/replay.exe) on this log -> list of pc times where it would turn"""
    import subprocess
    exe = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'firmware', 'test', 'replay.exe')
    if not os.path.exists(exe): return None
    try:
        args = [exe, path, str(int(base)), str(gscale)] + (['1', '5000', str(map_on), '0', str(course)] if course or not map_on else [])
        out = subprocess.run(args, capture_output=True, text=True, timeout=30).stdout
    except (OSError, subprocess.SubprocessError):
        return None
    res = []
    for line in out.splitlines():
        if line.startswith('TURN'):
            try: res.append(('turn', float(line.split('t=')[1].split('s')[0]), 'LEFT' in line))
            except (IndexError, ValueError): pass
        elif line.startswith('MISSED'):
            try: res.append(('miss', float(line.split('t=')[1].split('s')[0]), True))
            except (IndexError, ValueError): pass
    return res


def crossings(rows, D, turn_idx, cross_mm=5000, open_mm=1500):
    """rows where both sides are wide open (left > open_mm and right >= cross_mm) while driving straight, away from
    the corners: the firmware goes straight here"""
    out = []
    for i, r in enumerate(rows):
        if not (r['ml'] or r['mr']) or r['L'] <= open_mm or r['R'] < cross_mm: continue
        a, b = rows[max(0, i - 10)], rows[min(len(rows) - 1, i + 10)]
        if abs(b['yaw'] - a['yaw']) > 10: continue                       # turning
        if any(abs(D[i] - D[j]) < 8000 for j in turn_idx): continue        # part of a corner lobby
        out.append(i)
    return out


def svg_map(P, WL, WR, D, rows, turns, cross_idx, show_windows=True):
    """top-down map. turns: [(kind, pc_time, left)] from replay_turns; cross_idx: row indexes of crossings"""
    allp = P + WL + WR
    xs, ys = [p[0] for p in allp], [p[1] for p in allp]
    x0, x1, y0, y1 = min(xs), max(xs), min(ys), max(ys)
    span = max(x1 - x0, y1 - y0, 1000)
    S = 820 / span; W = int((x1 - x0) * S) + 90; H = int((y1 - y0) * S) + 90
    X = lambda x: 45 + (x - x0) * S
    Y = lambda y: H - 45 - (y - y0) * S          # y up = left of the start heading
    o = ['<svg width="%d" height="%d" style="background:#fff;border:1px solid #ccc;max-width:100%%;height:auto" viewBox="0 0 %d %d">' % (W, H, W, H)]
    # 5 m grid
    g = 5000
    gx = math.floor(x0 / g) * g
    while gx <= x1:
        o.append('<line x1="%.1f" x2="%.1f" y1="30" y2="%d" stroke="#f0f0f0"/>' % (X(gx), X(gx), H - 30)); gx += g
    gy = math.floor(y0 / g) * g
    while gy <= y1:
        o.append('<line y1="%.1f" y2="%.1f" x1="30" x2="%d" stroke="#f0f0f0"/>' % (Y(gy), Y(gy), W - 30)); gy += g
    # course-map windows: path stretches where the firmware accepts the next corner
    tidx = []
    for kind, tt, left in (turns or []):
        j = min(range(len(rows)), key=lambda i: abs(rows[i]['t'] - tt)); tidx.append((kind, j, left))
    if show_windows and turns is not None:
        seg_start, w = 0, 0
        bounds = [j for _, j, _ in tidx] + [len(rows) - 1]
        for b in bounds:
            lo, hi = MAP_WIN[min(w, len(MAP_WIN) - 1)] if w < len(MAP_WIN) else MAP_WIN[1 + (w - 1) % 4]
            pts = [P[i] for i in range(seg_start, b + 1) if lo * 1000 <= D[i] - D[seg_start] <= hi * 1000]
            if len(pts) > 1:
                o.append('<polyline fill="none" stroke="#ffd34d" stroke-opacity="0.55" stroke-width="16" stroke-linecap="round" points="%s"/>' % ' '.join('%.1f,%.1f' % (X(a), Y(b2)) for a, b2 in pts))
            seg_start, w = b, w + 1
    for p in WL: o.append('<circle cx="%.1f" cy="%.1f" r="1.3" fill="#2a7"/>' % (X(p[0]), Y(p[1])))
    for p in WR: o.append('<circle cx="%.1f" cy="%.1f" r="1.3" fill="#c33"/>' % (X(p[0]), Y(p[1])))
    o.append('<polyline fill="none" stroke="#24c" stroke-width="2" points="%s"/>' % ' '.join('%.1f,%.1f' % (X(a), Y(b)) for a, b in P))
    # crossings (group consecutive rows)
    last = -99; drawn = []
    for i in cross_idx:
        near = any(math.hypot(P[i][0] - q[0], P[i][1] - q[1]) < 4000 for q in drawn)   # same crossing seen again (lap end)
        if i - last > 20 and not near:
            drawn.append(P[i])
            o.append('<g><circle cx="%.1f" cy="%.1f" r="9" fill="none" stroke="#8a2be2" stroke-width="2.5"/><text x="%.1f" y="%.1f" font-size="12" fill="#8a2be2" font-weight="bold">교차로 → 직진</text></g>' % (X(P[i][0]), Y(P[i][1]), X(P[i][0]) + 12, Y(P[i][1]) - 12))
        last = i
    # firmware turn decisions
    n = 0; prev = 0
    for kind, j, left in tidx:
        px, py = X(P[j][0]), Y(P[j][1])
        if kind == 'turn':
            n += 1
            o.append('<g><circle cx="%.1f" cy="%.1f" r="11" fill="#e8590c"/><text x="%.1f" y="%.1f" font-size="12" fill="#fff" text-anchor="middle" font-weight="bold">%d</text>'
                     '<text x="%.1f" y="%.1f" font-size="12" fill="#e8590c" font-weight="bold">%s (+%.0f m)</text></g>' % (px, py, px, py + 4, n, px - 14, py - 15, '좌회전' if left else '우회전', (D[j] - D[prev]) / 1000))
            prev = j
        else:
            o.append('<text x="%.1f" y="%.1f" font-size="12" fill="#c00">✕ 놓침</text>' % (px + 6, py))
    o.append('<circle cx="%.1f" cy="%.1f" r="6" fill="#24c"/><text x="%.1f" y="%.1f" font-size="13" font-weight="bold" fill="#24c">출발</text>' % (X(P[0][0]), Y(P[0][1]), X(P[0][0]) - 14, Y(P[0][1]) + 22))
    o.append('<circle cx="%.1f" cy="%.1f" r="5" fill="none" stroke="#24c" stroke-width="2"/><text x="%.1f" y="%.1f" font-size="12" fill="#24c">끝</text>' % (X(P[-1][0]), Y(P[-1][1]), X(P[-1][0]) + 8, Y(P[-1][1]) + 22))
    for r, p in zip(rows, P):
        if r['mark']: o.append('<text x="%.1f" y="%.1f" font-size="11" fill="#b07000">★%s</text>' % (X(p[0]), Y(p[1]), html.escape(r['mark'])))
    # scale bar 10 m
    sx, sy = 45, H - 14
    o.append('<line x1="%d" x2="%.1f" y1="%d" y2="%d" stroke="#333" stroke-width="3"/><text x="%.1f" y="%d" font-size="11">10 m</text>' % (sx, sx + 10000 * S, sy, sy, sx + 10000 * S + 6, sy + 4))
    o.append('<text x="10" y="18" font-size="12">초록 = 왼쪽 벽 · 빨강 = 오른쪽 벽 · 파랑 = 차 경로(추정) · 주황 ● = 자동주행이 꺾을 지점 · 노란 띠 = 코스 지도 허용 구간 · 격자 5 m</text>')
    o.append('</svg>')
    return '\n'.join(o)


def corners(rows, min_deg=45, win_s=3.0):
    out, i = [], 0
    while i < len(rows):
        j = i
        while j < len(rows) and rows[j]['t'] - rows[i]['t'] < win_s: j += 1
        if j >= len(rows): break
        d = rows[j]['yaw'] - rows[i]['yaw']
        if abs(d) >= min_deg:
            k = j
            while k + 1 < len(rows) and abs(rows[k + 1]['yaw'] - rows[k]['yaw']) > 0.3: k += 1       # extend to the end of the turn
            fr = [r['F'] for r in rows[max(0, i - 10):i + 1] if r['F'] > 0]
            out.append((rows[i]['t'], rows[k]['t'], rows[k]['yaw'] - rows[i]['yaw'], fr[-1] if fr else 0))
            i = k + 1
        else:
            i += 1
    return out


def main():
    a = sys.argv[1:]
    if not a: print(__doc__); return
    path = a[0]; k = 1.15; dead = 310.0; cs = 0.0; gs = 1.0
    if '--k' in a: k = float(a[a.index('--k') + 1])
    if '--dead' in a: dead = float(a[a.index('--dead') + 1])
    if '--speed' in a: cs = float(a[a.index('--speed') + 1])
    if '--gscale' in a: gs = float(a[a.index('--gscale') + 1])
    rows = load(path)
    if len(rows) < 5: print('기록이 너무 짧음'); return
    dur = rows[-1]['t'] - rows[0]['t']
    gaps = sum(1 for i in range(1, len(rows)) if rows[i]['tm'] - rows[i - 1]['tm'] > 250)
    pct = lambda c: 100.0 * c / len(rows)
    nL = sum(r['L'] >= INVALID for r in rows); nR = sum(r['R'] >= INVALID for r in rows); nF = sum(r['F'] == 0 for r in rows)
    cL = sum(r['L'] == 150 for r in rows); cR = sum(r['R'] == 150 for r in rows)
    widths = sorted(r['L'] + r['R'] + CAR_W for r in rows if side(r['L']) and side(r['R']) and r['L'] < 3000 and r['R'] < 3000)
    vb = [r['vb'] for r in rows if r['vb'] == r['vb']]
    P, WL, WR, D = estimate_path(rows, k, dead, cs, gs)
    C = corners(rows)
    moving = any(r['ml'] or r['mr'] for r in rows)
    fw = sorted((r['ml'] + r['mr']) / 2 for r in rows if r['ml'] > 0 and r['mr'] > 0)
    base = fw[len(fw) // 2] if fw else 650
    turns = replay_turns(os.path.abspath(path), base, gs) if moving else None
    tix = [min(range(len(rows)), key=lambda i: abs(rows[i]['t'] - tt)) for _, tt, _ in (turns or [])]
    xing = crossings(rows, D, tix)
    summ = [('기록 시간', '%.1f s, %d 샘플 (%.1f Hz)' % (dur, len(rows), len(rows) / max(dur, 0.1))),
            ('수신 끊김 (0.25 s 이상)', '%d 번' % gaps),
            ('왼쪽 무효(벽 없음/측정 실패)', '%.1f %%  · 매우 가까움(<20 cm) %.1f %%' % (pct(nL), pct(cL))),
            ('오른쪽 무효', '%.1f %%  · 매우 가까움 %.1f %%' % (pct(nR), pct(cR))),
            ('정면 무효', '%.1f %%' % pct(nF)),
            ('복도 폭 (양쪽 다 보일 때)', ('중앙값 %d mm, 10%%~90%%: %d ~ %d mm' % (widths[len(widths) // 2], widths[len(widths) // 10], widths[len(widths) * 9 // 10])) if widths else '-'),
            ('배터리', ('%.2f ~ %.2f V' % (min(vb), max(vb))) if vb else '-'),
            ('지도 속도 추정', ('일정 %g mm/s' % cs) if cs else ('%g × (모터 명령 − %g) mm/s' % (k, dead)) + ('' if moving else ' (모터 기록 없음 → --speed 로 다시 그리세요)')),
            ('추정 주행 거리', '%.0f m' % (D[-1] / 1000)),
            ('자동주행 코너 판단 (기록 재생)', ('없음 (firmware/test/replay.exe 필요)' if turns is None else
                                       '%d번 꺾음, %d번 놓침 (기준 속도 %d, 자이로 배율 %g)' % (sum(1 for t in turns if t[0] == 'turn'), sum(1 for t in turns if t[0] == 'miss'), base, gs)))]
    T = lambda r: r['t']
    out = ['<!doctype html><meta charset="utf-8"><title>%s</title><body style="font-family:sans-serif;margin:16px">' % html.escape(os.path.basename(path)),
           '<h2>주행 기록 %s</h2><table border="1" cellpadding="4" style="border-collapse:collapse">' % html.escape(os.path.basename(path))]
    out += ['<tr><td>%s</td><td>%s</td></tr>' % (html.escape(a1), html.escape(b1)) for a1, b1 in summ]
    out.append('</table><h3>코너 (3초 안에 45° 이상 회전)</h3><table border="1" cellpadding="4" style="border-collapse:collapse"><tr><th>#</th><th>시작 s</th><th>끝 s</th><th>회전 °(+ = 왼쪽)</th><th>직전 정면 거리 mm</th></tr>')
    out += ['<tr><td>%d</td><td>%.1f</td><td>%.1f</td><td>%.0f</td><td>%d</td></tr>' % (i + 1, s - rows[0]['t'], e - rows[0]['t'], d, f) for i, (s, e, d, f) in enumerate(C)]
    out.append('</table><h3>시간 그래프</h3>')
    out.append(svg_chart('측면 거리 mm (4 m 이상·무효는 끊김)', rows, [('왼쪽', '#2a7', lambda r: side(r['L'])), ('오른쪽', '#c33', lambda r: side(r['R']))], 0, CLIP))
    out.append(svg_chart('정면 거리 mm (0 = 무효)', rows, [('정면', '#24c', lambda r: r['F'] if r['F'] > 0 else None)], 0, max([r['F'] for r in rows] + [1000])))
    out.append(svg_chart('복도 폭 mm (왼쪽+오른쪽+차폭)', rows, [('폭', '#715', lambda r: r['L'] + r['R'] + CAR_W if side(r['L']) and side(r['R']) and r['L'] < 3000 and r['R'] < 3000 else None)], 0, 4000))
    ys = [r['yaw'] for r in rows]
    out.append(svg_chart('방향 yaw ° (+ = 왼쪽)', rows, [('yaw', '#333', lambda r: r['yaw'])], math.floor(min(ys) / 90) * 90, math.ceil(max(ys) / 90) * 90 if max(ys) > min(ys) else min(ys) + 90))
    out.append(svg_chart('모터 명령 (‰)', rows, [('왼쪽', '#2a7', lambda r: r['ml']), ('오른쪽', '#c33', lambda r: r['mr'])], -1000, 1000))
    out.append('<h3>추정 지도 (위에서 본 2D)</h3><p style="font-size:13px">엔코더가 없어서 거리는 모터 명령으로 추정한 값입니다(배터리·바닥에 따라 ±20% 정도). '
               '첫 복도를 가로로 돌려 그렸고, 주황 ●는 이 기록을 펌웨어 코너 로직에 그대로 넣었을 때 꺾는 지점입니다.</p>')
    out.append(svg_map(P, WL, WR, D, rows, turns, xing))
    dst = os.path.splitext(path)[0] + '.html'
    open(dst, 'w', encoding='utf-8').write('\n'.join(out))
    print('saved', dst)
    for a1, b1 in summ: print(' ', a1, ':', b1)
    print('  코너', len(C), '개')


if __name__ == '__main__':
    main()
