#!/bin/bash
# build the package and its tests, errors only
source ~/loc_ws/moi_truong.sh > /dev/null; unset ROS_MASTER_URI; cd ~/loc_ws/build && cmake . > cmake_refresh.log 2>&1; nice -n 10 make -j8 map_localization_test run_bag map_from_bag run_baseline eval_global eval_drive mapLocalization 2>&1 | grep -E "error|\*\*\*|warning:"
