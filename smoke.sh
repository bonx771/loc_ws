#!/bin/bash
# short run on the private master: the test map, and the real map with the parameters of the launch file
source ~/loc_ws/env.sh; export ROS_MASTER_URI=http://127.0.0.1:11999 ROS_IP=127.0.0.1; unset ROS_HOSTNAME; O=~/loc_ws/results/li
roscore -p 11999 > /dev/null 2>&1 & C=$!; sleep 3; rosparam set use_sim_time true
$T/mapLocalization _config_file:=$O/sparse4.yaml _map_file:=$O/mb.ply _map_cache:=$O/mb.bin _cloud_topic:=$LIDAR > $O/n1.txt 2>&1 & A=$!
$T/mapLocalization __name:=mapLocalization2 _config_file:=$CFG _map_file:=$PLY _map_cache:=$CACHE _cloud_topic:=$LIDAR > $O/n2.txt 2>&1 & N=$!
timeout -s INT 36 python3 ~/loc_ws/xem_vi_tri.py > $O/v1.txt 2>&1 & V=$!; timeout -s INT 36 python3 ~/loc_ws/xem_vi_tri.py /mapLocalization2 > $O/v2.txt 2>&1 & U=$!; sleep 4
/opt/ros/noetic/lib/topic_tools/relay /tf_bag /tf > /dev/null 2>&1 & Y=$!
rosbag play -q --clock -u 30 --topics $LIDAR /imu/data_new /tf --bags $RUN3B /tf:=/tf_bag > /dev/null 2>&1 & B=$!
wait $V $U; kill -INT $B $A $N $Y 2>/dev/null; sleep 1; kill -INT $C; wait $C 2>/dev/null
echo "== test map"; sed -n '3p;10,40p' $O/v1.txt | awk 'NR%3==1'; echo "== real map, robot outside of it"; awk 'NR%8==1' $O/v2.txt; sed 's/\x1b\[[0-9;]*m//g' $O/n2.txt | tail -3
