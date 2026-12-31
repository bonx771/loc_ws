#!/bin/bash
# lo.sh: scan odometry of both parts of the recording, three ways to align, compared with the wheels (diagnosis only)
source ~/loc_ws/env.sh; O=/tmp/claude-1000/s/690973273108/scratchpad
one() { B=$RUN3A; [ $4 = b ] && B=$RUN3B; OMP_NUM_THREADS=3 LO_MODE=$2 LO_KEYS=$3 $T/map_from_bag $CFG $O/$1_$4 $LIDAR $B > $O/$1_$4.txt 2>&1; }
for n in a b; do one plane8 0 8 $n & one gicp8 1 8 $n & one gicp1 1 1 $n & done; wait
for k in plane8 gicp8 gicp1; do for n in a b; do echo "$k $n: $(tail -1 $O/${k}_$n.txt)"; done; done
