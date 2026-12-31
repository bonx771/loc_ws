cmake_minimum_required(VERSION 3.0.2)
project(lidar_localization)

# Matching is too slow for real time without optimization.
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-std=c++14 -Wall -Wextra)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  message_generation
  pcl_conversions
  roscpp
  sensor_msgs
  std_msgs
  tf2
  tf2_ros
)
find_package(PCL REQUIRED COMPONENTS common io kdtree)
find_package(OpenMP REQUIRED)

add_message_files(FILES LocalizationStatus.msg)
generate_messages(DEPENDENCIES geometry_msgs std_msgs)

catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS geometry_msgs message_runtime pcl_conversions roscpp sensor_msgs std_msgs tf2 tf2_ros
)

include_directories(include)
include_directories(SYSTEM ${catkin_INCLUDE_DIRS} ${PCL_INCLUDE_DIRS})

add_executable(lidarLocalization src/lidarLocalization.cpp)
add_dependencies(lidarLocalization ${${PROJECT_NAME}_EXPORTED_TARGETS} ${catkin_EXPORTED_TARGETS})
target_link_libraries(lidarLocalization ${catkin_LIBRARIES} ${PCL_LIBRARIES} OpenMP::OpenMP_CXX)

install(TARGETS lidarLocalization
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
)
install(DIRECTORY config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

if(CATKIN_ENABLE_TESTING)
  catkin_add_gtest(localization_test test/localization_test.cpp)
  target_link_libraries(localization_test ${PCL_LIBRARIES} OpenMP::OpenMP_CXX)
endif()
