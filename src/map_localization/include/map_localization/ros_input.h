#pragma once
#include <nav_msgs/Odometry.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/PointCloud2.h>

#include <map_localization/motion.h>

namespace map_localization {

ImuSample toSample(const sensor_msgs::Imu& m);
WheelSample toSample(const nav_msgs::Odometry& m);
// Times relative to the stamp. duration: the latest of them. False: unusable cloud.
bool toScan(const sensor_msgs::PointCloud2& m, Scan& scan, double& duration, std::string& error);

}  // namespace map_localization
