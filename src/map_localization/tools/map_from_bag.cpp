// map_from_bag <config.yaml> <out prefix> <LiDAR topic> <bag>... [--every n]
// A map out of a recording, with LiDAR and IMU only, to try the localizer where
// no surveyed map exists. Every n-th scan enters the map, the others stay for the
// test. The map bends slowly with the drift of the odometry: it is good for
// tests against its own trajectory, not as a map of the site.
//
// <out>.ply   points      <out>.tum   pose of base_link for every scan
#include <cstdio>

#include <rosbag/bag.h>
#include <rosbag/view.h>

#include <map_localization/config_yaml.h>
#include <map_localization/lidar_odometry.h>
#include <map_localization/ros_input.h>
using namespace map_localization;

int main(int argc, char** argv) {
  std::vector<std::string> a; int every = 2;
  for (int i = 1; i < argc; ++i) { const std::string s = argv[i]; if (s == "--every" && i + 1 < argc) every = atoi(argv[++i]); else a.push_back(s); }
  if (a.size() < 4 || every < 1) { fprintf(stderr, "usage: map_from_bag <config.yaml> <out prefix> <LiDAR topic> <bag>... [--every n]\n"); return 2; }
  MapConfig mc; LocalizerConfig lc; std::string error;
  if (!loadConfig(a[0], mc, lc, error)) { fprintf(stderr, "%s\n", error.c_str()); return 1; }
  std::vector<std::unique_ptr<rosbag::Bag>> bags; rosbag::View view;
  for (size_t i = 3; i < a.size(); ++i) {
    bags.emplace_back(new rosbag::Bag); bags.back()->open(a[i], rosbag::bagmode::Read);
    view.addQuery(*bags.back(), rosbag::TopicQuery(std::vector<std::string>{a[2], "/imu/data_new"}));
  }
  FILE* tum = fopen((a[1] + ".tum").c_str(), "w");
  if (!tum) { fprintf(stderr, "cannot write %s\n", a[1].c_str()); return 1; }
  Motion motion{MotionConfig()}; SteadyClock clock(lc.imu_period); LidarOdometry odometry;
  Points map; Isometry3d origin = Isometry3d::Identity();
  std::deque<std::pair<double, std::pair<Scan, double>>> queue;
  int scans = 0, breaks = 0; double way = 0; Vector3d before = Vector3d::Zero();
  for (const rosbag::MessageInstance& m : view) {
    if (const auto i = m.instantiate<sensor_msgs::Imu>()) {
      ImuSample s = toSample(*i); s.t = clock(s.t) - lc.imu_delay; s.q = Quaterniond(s.q.toRotationMatrix()*lc.imu_mount.transpose()); motion.add(s);
    } else if (const auto c = m.instantiate<sensor_msgs::PointCloud2>()) {
      Scan s; double d = 0;
      if (toScan(*c, s, d, error)) queue.push_back({c->header.stamp.toSec(), {std::move(s), d}}); else fprintf(stderr, "scan skipped: %s\n", error.c_str());
    }
    while (!queue.empty() && motion.lastImu() >= queue.front().first + queue.front().second.second) {
      const double t = queue.front().first; const Scan scan = std::move(queue.front().second.first); queue.pop_front();
      const Points p = deskew(motion, t, scan, lc.base_to_lidar, lc.min_range, lc.max_range, odometry.twist());
      Quaterniond q;
      if (!scans) {   // level, heading as the IMU gives it, base_link above z = 0
        if (!motion.orientation(t, q)) continue;
        origin.linear() = q.toRotationMatrix(); origin.translation().z() = lc.base_height;
      }
      if (!odometry.add(t, voxelFilter(p, lc.scan_voxel), motion, 4) && scans) { ++breaks; fprintf(stderr, "motion unknown at %.1f\n", t); }
      const Isometry3d T = origin*odometry.pose(); const Quaterniond r(T.linear()); const Vector3d x = T.translation();
      if (scans) way += (x - before).norm();
      before = x;
      fprintf(tum, "%.6f %.4f %.4f %.4f %.6f %.6f %.6f %.6f\n", t, x.x(), x.y(), x.z(), r.x(), r.y(), r.z(), r.w());
      if (scans++ % every == 0) for (const Vector3d& v : voxelFilter(p, 0.05)) map.push_back(T*v);
    }
  }
  fclose(tum);
  map = voxelFilter(map, 0.05);
  FILE* f = fopen((a[1] + ".ply").c_str(), "wb");
  if (!f) { fprintf(stderr, "cannot write %s.ply\n", a[1].c_str()); return 1; }
  fprintf(f, "ply\nformat binary_little_endian 1.0\nelement vertex %zu\nproperty float x\nproperty float y\nproperty float z\nend_header\n", map.size());
  for (const Vector3d& p : map) { const float v[3] = {static_cast<float>(p.x()), static_cast<float>(p.y()), static_cast<float>(p.z())}; fwrite(v, 4, 3, f); }
  fclose(f);
  printf("%d scans, %.0f m, %d breaks, %zu points\n", scans, way, breaks, map.size());
  return 0;
}
