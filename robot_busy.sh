#!/bin/bash
# exit 0 while a launch file of the real robot runs on this machine
for p in $(pgrep -f "bin/roslaunch"); do
  tr '\0' '\n' 2>/dev/null < /proc/$p/environ | grep -q '^ROS_MASTER_URI=http://192.168.166.1:11311' || continue
  tr '\0' ' ' 2>/dev/null < /proc/$p/cmdline | grep -qE "final_3D|final_2D|system_campus|record_3D|outdoor|navigation" || continue
  tr '\0' ' ' < /proc/$p/cmdline | grep -q "start_on_boot" && continue
  exit 0
done
exit 1
