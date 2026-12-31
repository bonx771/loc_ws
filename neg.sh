#!/bin/bash
# real scans outside of the map (none may be accepted), and simulated scans inside of it with new seeds
source ~/loc_ws/env.sh; O=~/loc_ws/results/li
$T/run_bag $O/few.yaml $PLY $CACHE $O/neg_a $LIDAR $RUN3A --searches 20 > $O/neg_a.txt 2>&1 &
$T/run_bag $O/few.yaml $PLY $CACHE $O/neg_b $LIDAR $RUN3B --searches 20 > $O/neg_b.txt 2>&1 &
for s in 31 32; do THREADS=3 OMP_NUM_THREADS=3 timeout 170 $T/eval_global $PLY $CACHE 38 $s $O/sim_$s.csv > $O/sim_$s.txt 2>&1 & done; wait
for n in a b; do awk -F, -v n=$n 'NR>1{t++; a+=$2; if($7>m)m=$7; s+=$14} END{printf "outside, real scans %s: %d tries, %d ACCEPTED, best match %.3f, %.1f s each\n",n,t,a,m,s/t}' $O/neg_$n.csv; done; cat $O/sim_3?.txt
