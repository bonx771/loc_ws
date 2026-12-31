#!/bin/bash
# drives.sh <name> <seeds> <drives per seed> <seconds> [config]: simulated drives on the real map, in parallel
source ~/loc_ws/env.sh; O=~/loc_ws/results/li; C=${5:-$CFG}
for s in $2; do OMP_NUM_THREADS=${TH:-3} timeout ${TO:-100} $T/eval_drive $C $PLY $CACHE $3 $4 $s $O/$1_$s.csv > $O/$1_$s.txt 2>&1 & done; wait
for s in $2; do sed "s/^/seed $s /" $O/$1_$s.txt; done
