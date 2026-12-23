"""CW lap from the CCW manual lap: drive the same path backwards and mirror it (left <-> right, yaw negated).

python test/revlog.py ../pc_tools/logs/run_20261210_070913.csv ../pc_tools/logs/rev_cw_850.csv
python test/revlog.py CW_MANUAL_LAP.csv ../pc_tools/logs/mir_cw.csv --mirror     (a real CW manual lap: mirror only)

Backwards: rows in reverse order, the car faces the other way -> left/right sensors swap, yaw goes the other way round,
left/right wheels swap. Mirrored again (the firmware drives the CW lap as a mirrored CCW lap): the swaps cancel, so the
mirrored CW log is the CCW log in reverse order with the yaw negated. The front sensor looked backwards: invalid (0).
Every row is marked DRIVE (manual lap) so test/replay.exe and test/genarcs.py read it like a taught lap.
"""
import sys, csv

src, dst = sys.argv[1], sys.argv[2]
mirror_only = '--mirror' in sys.argv
rows = list(csv.DictReader(open(src, encoding='utf-8')))
mv = [i for i, r in enumerate(rows) if r['ml'] not in ('0', '') or r['mr'] not in ('0', '')]
rows = rows[mv[0]:mv[-1] + 1]
t_end, pc_end = int(rows[-1]['t_ms']), float(rows[-1]['pc_s'])
t0, pc0 = int(rows[0]['t_ms']), float(rows[0]['pc_s'])
out = []
for r in (rows if mirror_only else reversed(rows)):
    q = dict(r)
    if mirror_only:   # real CW lap: left <-> right sensors and wheels, yaw negated, time and front sensor as they were
        q['L_mm'], q['R_mm'] = r['R_mm'], r['L_mm']
        q['ml'], q['mr'] = r['mr'], r['ml']
    else:
        q['t_ms'] = str(t0 + (t_end - int(r['t_ms'])))
        q['pc_s'] = '%.3f' % (pc0 + (pc_end - float(r['pc_s'])))
        q['F_mm'] = '0'
    q['yaw_deg'] = '%.2f' % (-float(r['yaw_deg']))
    q['state'] = 'DRIVE'
    q['mark'] = ''
    out.append(q)
with open(dst, 'w', newline='', encoding='utf-8') as f:
    w = csv.DictWriter(f, fieldnames=list(rows[0].keys())); w.writeheader(); w.writerows(out)
print('saved', dst, len(out), 'rows')
