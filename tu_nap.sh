# ~/.bashrc gọi file này: roslaunch, rosrun với package của ~/autonomous_exploration_development_environment
# và ~/loc_ws (map_localization, velicle_outdoor, helios_slam...) tự nạp ~/loc_ws/moi_truong.sh, không cần
# source tay. Package khác chạy như cũ, môi trường của terminal không đổi.
# Trong script (.sh) các hàm này không có: ở đó vẫn source moi_truong.sh.

# Để Tab, rostopic, rosservice, rosmsg biết các package này; xếp cuối nên không che package nào đang dùng.
for _w in autonomous_exploration_development_environment loc_ws; do
  case ":$ROS_PACKAGE_PATH:" in *":/home/cuong/$_w/src:"*) continue;; esac
  export ROS_PACKAGE_PATH=$ROS_PACKAGE_PATH:/home/cuong/$_w/src
  export PYTHONPATH=$PYTHONPATH:/home/cuong/$_w/devel/lib/python3/dist-packages
done
unset _w

_nap_moi_truong() {   # hàm riêng, để tham số của roslaunch không lọt vào setup.bash
  source ~/loc_ws/moi_truong.sh > /dev/null
  local f=/home/cuong/warthog_full   # aloam_velodyne chỉ có ở đây; xếp sau các workspace kia
  export ROS_PACKAGE_PATH=${ROS_PACKAGE_PATH%:/opt/ros/noetic/share}:$f/src:/opt/ros/noetic/share
  export CMAKE_PREFIX_PATH=${CMAKE_PREFIX_PATH%:/opt/ros/noetic}:$f/devel:/opt/ros/noetic
  export LD_LIBRARY_PATH=$LD_LIBRARY_PATH:$f/devel/lib PYTHONPATH=$PYTHONPATH:$f/devel/lib/python3/dist-packages
}

_ros_tu_nap() {   # _ros_tu_nap roslaunch|rosrun tham số...
  local cmd=$1 a at="" w; shift
  for a in "$@"; do case $a in -*) ;; *) break;; esac; done   # tên package hay đường dẫn file launch
  if [ -f "$a" ]; then at=$(realpath "$a"); else at=$(rospack find "$a" 2>/dev/null); fi
  w=$(printf %s "$at" | grep -oE '^/home/cuong/(autonomous_exploration_development_environment|loc_ws)/')
  [ -z "$at" ] && w=/home/cuong/loc_ws/     # không thấy: có thể terminal đã source workspace khác
  if [ -n "$a" ] && [ -n "$w" ] && [ -f ~/loc_ws/moi_truong.sh ] && [[ ":$CMAKE_PREFIX_PATH:" != *":${w}devel:"* ]]; then
    ( _nap_moi_truong; exec "$cmd" "$@" )
  else
    command "$cmd" "$@"
  fi
}
roslaunch() { _ros_tu_nap roslaunch "$@"; }
rosrun() { _ros_tu_nap rosrun "$@"; }
