# source ~/loc_ws/moi_truong.sh
# Môi trường để chạy định vị, giống nhau ở mọi terminal: ROS -> warthog ->
# autonomous_exploration -> loc_ws. Không phụ thuộc terminal đã source gì trước đó
# hay ~/loc_ws được build từ terminal nào. Giữ nguyên ROS_MASTER_URI.
_ae=/home/cuong/autonomous_exploration_development_environment; _lo=/home/cuong/loc_ws
for _v in PATH LD_LIBRARY_PATH PYTHONPATH PKG_CONFIG_PATH; do   # bỏ đường dẫn devel của các workspace
  export $_v="$(printf %s "${!_v}" | tr ':' '\n' | grep -vE '^/home/cuong/[^/]+/devel[^/]*(/|$)' | paste -sd:)"
done
unset CMAKE_PREFIX_PATH ROS_PACKAGE_PATH ROSLISP_PACKAGE_DIRECTORIES _CATKIN_SETUP_DIR
source /opt/ros/noetic/setup.bash; source $_ae/devel/setup.bash
export CMAKE_PREFIX_PATH=$_lo/devel:$CMAKE_PREFIX_PATH ROS_PACKAGE_PATH=$_lo/src:$ROS_PACKAGE_PATH
export LD_LIBRARY_PATH=$_lo/devel/lib:$LD_LIBRARY_PATH PYTHONPATH=$_lo/devel/lib/python3/dist-packages:$PYTHONPATH
_ok=1
for _p in map_localization velicle_outdoor outdoor_waypoint_nav imu_pkg; do rospack find $_p > /dev/null 2>&1 || { echo "THIẾU package $_p"; _ok=0; }; done
[ $_ok = 1 ] && echo "Môi trường đủ. ROS master: $ROS_MASTER_URI"
unset _ae _lo _v _p _ok
