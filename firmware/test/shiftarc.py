"""shiftarc.py IN.h OUT.h K N : corner K (0-based) starts its taught path N*ARC_STEP later (N>0: N straight steps first) or earlier (N<0: drop N steps)."""
import sys, re
src, dst, k, n = sys.argv[1], sys.argv[2], int(sys.argv[3]), int(sys.argv[4])
s = open(src).read()
def edit(name, pad):
    global s
    m = re.search(r'(%s\[\] = \{ )([^}]*)( \};)' % re.escape(name), s)
    v = [x.strip() for x in m.group(2).split(',')]
    v = [sys.argv[5] if len(sys.argv) > 5 else pad] * n + v if n >= 0 else v[-n:]
    s = s[:m.start(2)] + ', '.join(v) + s[m.end(2):]
    return len(v)
pre = 'cw_' if 'CW_ARC' in s else ''
ln = edit('%sarc%d' % (pre, k), '0.0'); edit('%sarc%d_l' % (pre, k), '0'); edit('%sarc%d_r' % (pre, k), '0')
m = re.search(r'(ARC_LEN\[5\] = \{ )([^}]*)( \};)', s); v = [x.strip() for x in m.group(2).split(',')]; v[k] = str(ln)
if k == 0: v[4] = str(ln)
s = s[:m.start(2)] + ', '.join(v) + s[m.end(2):]
open(dst, 'w').write(s)
