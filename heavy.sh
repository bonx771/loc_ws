#!/bin/bash
# heavy.sh <command>: runs it at low priority, only while the robot is idle, and
# stops it as soon as a launch file of the real robot starts on this machine.
~/loc_ws/robot_busy.sh && { echo "NOT STARTED: the robot is running"; exit 75; }
setsid nice -n 15 bash -c "$1" & P=$!
while kill -0 $P 2>/dev/null; do
  if ~/loc_ws/robot_busy.sh; then kill -TERM -- -$P 2>/dev/null; echo "STOPPED at $(date +%T): the robot was started"; exit 75; fi
  sleep 2
done
wait $P
