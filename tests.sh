#!/bin/bash
# all unit tests, seven parts at the same time
source ~/loc_ws/env.sh; O=~/loc_ws/results/li; rm -f $O/t_*.txt; i=0
for f in 'Map.*:Search.*:Clock.*:Drive.*' 'Odometry.*:*StopsAndGoes*' '*Tracks*' '*DrivesOn*' '*SilentImu*' '*Loses*' 'DriveWheels.*'; do
  i=$((i+1)); OMP_NUM_THREADS=2 timeout 170 $T/map_localization_test --gtest_filter="$f" > $O/t_$i.txt 2>&1 &
done; wait
echo "listed: $($T/map_localization_test --gtest_list_tests | grep -c '^  ')  passed: $(cat $O/t_*.txt | grep -c '^\[       OK')  failed: $(cat $O/t_*.txt | grep -cE '^\[  FAILED  \].*ms\)')  skipped: $(cat $O/t_*.txt | grep -cE '^\[  SKIPPED \].*ms\)')"
grep -hE "Failure|FAILED|Expected|actual|Which is|core dumped" $O/t_*.txt
