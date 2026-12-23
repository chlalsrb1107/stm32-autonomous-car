#!/bin/sh
# Real-building stress matrix: every case must finish one lap (4 corners, stop near the start, no wall contact).
# speed x real/estimated speed x wheel imbalance x gyro scale error x gyro bias x start offset
cd "$(dirname "$0")/.." || exit 1
W=${WORLD:-test/world_2f.txt}; pass=0; fail=0
run() { out=$(./test/simreal.exe $W "$@" $XARGS | grep -v "^  warn"); case "$out" in OK*) pass=$((pass+1));; *) fail=$((fail+1)); echo "  $* -> $out" | cut -c1-230;; esac; }
for b in ${BASES:-700 850 1000}; do
  for spd in 0.8 1.0 1.2; do run $b spd=$spd; done
  for imb in -0.03 0.03; do run $b imb=$imb; done
  for gs in 0.98 1.02; do run $b gs=$gs; done
  for bias in -0.2 0.2; do run $b bias=$bias; done
  for y0 in -0.3 0.3; do run $b y0=$y0; done
  for h0 in -4 4; do run $b h0=$h0; done
  for seed in 2 3 4; do run $b seed=$seed; done
  run $b spd=0.85 imb=0.02 gs=1.01 bias=0.1 y0=0.2 h0=2 seed=5
  run $b spd=1.15 imb=-0.02 gs=0.99 bias=-0.1 y0=-0.2 h0=-2 seed=6
done
echo "real 2nd floor stress: pass=$pass fail=$fail"
[ $fail -eq 0 ]
