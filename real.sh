#!/bin/bash
# real.sh: maps from the even scans of two real drives, then the odd scans localized on them
source ~/loc_ws/env.sh; O=~/loc_ws/results/li; C=$O/sparse.yaml
bag() { [ $1 = a ] && echo $RUN3A || echo $RUN3B; }
for n in a b; do rm -f $O/m$n.bin; ($T/map_from_bag $C $O/m$n $LIDAR $(bag $n); $T/run_bag $C $O/m$n.ply $O/m$n.bin $O/none_$n $LIDAR $(bag $n) --to 1 > /dev/null) & done; wait
for n in a b; do
  timeout 75 $T/run_bag $C $O/m$n.ply $O/m$n.bin $O/odd_$n $LIDAR $(bag $n) --every 2 --phase 1 > $O/odd_$n.txt 2>&1 &
  timeout 75 $T/run_bag $C $O/m$n.ply $O/m$n.bin $O/all_$n $LIDAR $(bag $n) > $O/all_$n.txt 2>&1 &
  timeout 75 $T/run_bag $C $O/m$n.ply $O/m$n.bin $O/find_$n $LIDAR $(bag $n) --every 2 --phase 1 --searches 20 > $O/find_$n.txt 2>&1 &
done; wait; rm -f $O/none_*
