#!/bin/sh
# Corridor simulation sweep: widths x speeds x seeds x lap direction. Every case must finish one lap with exactly 4 correct turns.
cd "$(dirname "$0")/.." || exit 1
pass=0; fail=0
for side in vl53 luna; do
for d in ccw cw; do for w in 1.4 1.6 2.0 2.5 3.0; do for sp in 450 600 750 900; do for seed in 1 2 3; do
  out=$(./test/sim.exe $w $sp $seed - $d $side | tail -1)
  case "$out" in "LAP OK"*) pass=$((pass+1));; *) fail=$((fail+1)); echo "$side $d $w $sp $seed: $out";; esac
done; done; done; done; done
echo "simulation (side VL53L0X + side TF-Luna): pass=$pass fail=$fail"
[ $fail -eq 0 ]
