cmake_minimum_required(VERSION 3.13)
project(map_localization)

# Matching is too slow for real time without optimization.
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra)
# RPATH instead of RUNPATH: libgtsam itself needs libmetis-gtsam from the same folder.
add_link_options(-Wl,--disable-new-dtags)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs lidar_localization nav_msgs pcl_conversions rosbag roscpp sensor_msgs std_msgs std_srvs tf2 tf2_ros)
find_package(OpenMP REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common kdtree)
find_package(yaml-cpp REQUIRED)

# Built without sudo by deps/build.sh of this workspace.
set(LOC_DEPS "$ENV{HOME}/loc_ws/deps/install" CACHE PATH "GTSAM and small_gicp")
find_package(GTSAM 4.2 REQUIRED CONFIG PATHS ${LOC_DEPS} NO_DEFAULT_PATH)
find_package(GTSAM_UNSTABLE 4.2 REQUIRED CONFIG PATHS ${LOC_DEPS} NO_DEFAULT_PATH)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES ${PROJECT_NAME}
  CATKIN_DEPENDS geometry_msgs lidar_localization nav_msgs roscpp sensor_msgs std_msgs std_srvs tf2 tf2_ros
)

include_directories(include)
include_directories(SYSTEM ${catkin_INCLUDE_DIRS} ${EIGEN3_INCLUDE_DIRS} ${LOC_DEPS}/include)

add_library(${PROJECT_NAME}
  src/prior_map.cpp src/scan_match.cpp src/global_search.cpp src/simulator.cpp
  src/motion.cpp src/lidar_odometry.cpp src/window.cpp src/localizer.cpp src/config_yaml.cpp)
target_link_libraries(${PROJECT_NAME} gtsam gtsam_unstable yaml-cpp OpenMP::OpenMP_CXX)

add_library(${PROJECT_NAME}_ros src/ros_input.cpp)
add_dependencies(${PROJECT_NAME}_ros ${catkin_EXPORTED_TARGETS})
target_link_libraries(${PROJECT_NAME}_ros ${PROJECT_NAME} ${catkin_LIBRARIES})

foreach(tool build_map eval_global eval_drive)
  add_executable(${tool} tools/${tool}.cpp)
  target_link_libraries(${tool} ${PROJECT_NAME})
endforeach()
foreach(tool run_bag map_from_bag)
  add_executable(${tool} tools/${tool}.cpp)
  target_link_libraries(${tool} ${PROJECT_NAME}_ros)
endforeach()
add_executable(run_baseline tools/run_baseline.cpp)
target_include_directories(run_baseline SYSTEM PRIVATE ${PCL_INCLUDE_DIRS})
target_link_libraries(run_baseline ${PROJECT_NAME}_ros ${PCL_LIBRARIES})

if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/src/node.cpp)
  add_executable(mapLocalization src/node.cpp)
  add_dependencies(mapLocalization ${catkin_EXPORTED_TARGETS})
  target_link_libraries(mapLocalization ${PROJECT_NAME}_ros)
endif()

if(CATKIN_ENABLE_TESTING AND EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/test/map_localization_test.cpp)
  catkin_add_gtest(map_localization_test test/map_localization_test.cpp)
  target_link_libraries(map_localization_test ${PROJECT_NAME})
endif()
