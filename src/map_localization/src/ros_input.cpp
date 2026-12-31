#include <map_localization/ros_input.h>

#include <cstring>

namespace map_localization {

ImuSample toSample(const sensor_msgs::Imu& m) {
  ImuSample s;
  s.t = m.header.stamp.toSec();
  s.q = Quaterniond(m.orientation.w, m.orientation.x, m.orientation.y, m.orientation.z);
  s.gyro = Vector3d(m.angular_velocity.x, m.angular_velocity.y, m.angular_velocity.z);
  s.acc = Vector3d(m.linear_acceleration.x, m.linear_acceleration.y, m.linear_acceleration.z);
  return s;
}
WheelSample toSample(const nav_msgs::Odometry& m) {
  WheelSample s;
  s.t = m.header.stamp.toSec(); s.vx = m.twist.twist.linear.x; s.vy = m.twist.twist.linear.y; s.wz = m.twist.twist.angular.z;
  return s;
}

bool toScan(const sensor_msgs::PointCloud2& m, Scan& scan, double& duration, std::string& error) {
  int at[4] = {-1, -1, -1, -1};
  const char* names[4] = {"x", "y", "z", "timestamp"};
  for (const auto& f : m.fields) for (int i = 0; i < 4; ++i)
    if (f.name == names[i]) {
      const uint8_t want = i < 3 ? sensor_msgs::PointField::FLOAT32 : sensor_msgs::PointField::FLOAT64;
      if (f.datatype != want || f.offset + (i < 3 ? 4 : 8) > m.point_step) { error = "field " + f.name + " has an unexpected type"; return false; }
      at[i] = static_cast<int>(f.offset);
    }
  if (at[0] < 0 || at[1] < 0 || at[2] < 0) { error = "the cloud has no x, y, z"; return false; }
  if (at[3] < 0) { error = "the cloud has no timestamp per point"; return false; }
  if (m.is_bigendian || m.data.size() < static_cast<size_t>(m.row_step)*m.height || m.row_step < m.width*m.point_step) { error = "broken cloud"; return false; }
  const double stamp = m.header.stamp.toSec();
  scan.clear(); scan.reserve(static_cast<size_t>(m.width)*m.height);
  duration = 0;
  size_t late = 0;
  for (uint32_t r = 0; r < m.height; ++r) for (uint32_t c = 0; c < m.width; ++c) {
    const uint8_t* p = m.data.data() + r*m.row_step + c*m.point_step;
    ScanPoint q; double t;
    std::memcpy(&q.p[0], p + at[0], 4); std::memcpy(&q.p[1], p + at[1], 4); std::memcpy(&q.p[2], p + at[2], 4); std::memcpy(&t, p + at[3], 8);
    if (!q.p.allFinite()) continue;
    if (t > 1e8) t -= stamp;          // absolute, else already relative
    if (!(t > -0.005 && t < 0.25)) { ++late; continue; }
    q.t = static_cast<float>(std::max(0.0, t));
    duration = std::max(duration, t);
    scan.push_back(q);
  }
  if (late > scan.size()) { error = "the point times do not belong to the stamp of the scan"; return false; }
  return true;
}

}  // namespace map_localization
