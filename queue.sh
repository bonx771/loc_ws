#!/bin/bash
# queue.sh <name> <command>...: runs the commands one after another through
# heavy.sh, waits while the robot runs and starts a stopped command again.
N=$1; shift; L=~/loc_ws/results/queue_$N.log; : > $L
for c in "$@"; do
  while true; do
    while ~/loc_ws/robot_busy.sh; do sleep 15; done
    echo "### $(date +%T) $c" >> $L
    ~/loc_ws/heavy.sh "$c" >> $L 2>&1; r=$?
    [ $r = 75 ] || break
  done
  echo "### exit $r" >> $L
done
cat $L | tail -${TAIL:-120}
