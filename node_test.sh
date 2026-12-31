#!/bin/bash
# the ROS node on a private master, fed from the recording. Never touches the master of the robot.
source ~/loc_ws/env.sh; source ~/loc_ws/devel/setup.bash
export ROS_MASTER_URI=http://127.0.0.1:11999 ROS_IP=127.0.0.1; unset ROS_HOSTNAME
O=~/loc_ws/results/li; S=${1:-55}; echo "master: $ROS_MASTER_URI"
roscore -p 11999 > $O/n_core.txt 2>&1 & C=$!; sleep 3; rosparam set use_sim_time true
$T/mapLocalization _config_file:=$O/sparse4.yaml _map_file:=$O/mb.ply _map_cache:=$O/mb.bin _cloud_topic:=$LIDAR __name:=mapLocalization > $O/n_node.txt 2>&1 & N=$!
python3 ~/loc_ws/node_test.py $O/mb.tum $((S+4)) > $O/n_watch.txt 2>&1 & W=$!; sleep 4
rosbag play -q --clock -u $S --topics $LIDAR /imu/data_new /tf --bags $RUN3B /tf:=/tf_bag > $O/n_play.txt 2>&1 & B=$!
wait $W; kill -INT $B $N 2>/dev/null; sleep 1; kill -INT $C; wait $C 2>/dev/null; cat $O/n_watch.txt; sed 's/\x1b\[[0-9;]*m//g' $O/n_node.txt | tail -12
