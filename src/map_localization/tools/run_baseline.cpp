// The localization written before (lidar_localization: 4 degrees of freedom on top
// of the EKF) on the same bags, as the yardstick. It needs a rough start pose.
//
//  run_baseline <map.ply> <out.tum> <LiDAR topic> <x> <y> <yaw deg> <bag>... [--from s]
#include <rosbag/bag.h>
#include <rosbag/view.h>

#include <chrono>
#include <cstdio>

#include <lidar_localization/localization_core.h>
#include <map_localization/prior_map.h>
#include <map_localization/ros_input.h>
namespace ml = map_localization;
using namespace lidar_localization;

struct Odom { double t, x, y, yaw; };

int main(int argc, char** argv) {
  double from = 0; std::vector<std::string> a;
  for (int i = 1; i < argc; ++i) { if (std::string(argv[i]) == "--from" && i + 1 < argc) from = atof(argv[++i]); else a.push_back(argv[i]); }
  if (a.size() < 7) { fprintf(stderr, "usage: run_baseline <map.ply> <out.tum> <LiDAR topic> <x> <y> <yaw deg> <bag>... [--from s]\n"); return 2; }
  Map map;
  {
    // The same cloud as the node loads, thinned while reading: 58 million points do not fit its filter quickly.
    ml::PriorMap p; std::string message; ml::MapConfig c; c.voxel = 0.05; c.min_points = 1; c.normal_radius = 0.05;
    if (!p.load(a[0], c, a[1] + ".map005", message)) { fprintf(stderr, "%s\n", message.c_str()); return 1; }
    Cloud raw; for (size_t i = 0; i < p.size(); ++i) raw.push_back(pcl::PointXYZ(p.point(i).x(), p.point(i).y(), p.point(i).z()));
    if (!map.build(raw, 0.20)) return 1;
  }
  const Eigen::Vector3d lidar(0, 0, 0.93);
  std::vector<std::unique_ptr<rosbag::Bag>> bags; rosbag::View view;
  const std::vector<std::string> topics = {a[2], "/imu/data_new", "/outdoor_waypoint_nav/odometry/filtered"};
  for (size_t i = 6; i < a.size(); ++i) { bags.emplace_back(new rosbag::Bag); bags.back()->open(a[i], rosbag::bagmode::Read); view.addQuery(*bags.back(), rosbag::TopicQuery(topics)); }
  const double start = view.getBeginTime().toSec();
  FILE* out = fopen(a[1].c_str(), "w");
  std::deque<Odom> odom; ml::Motion imu{ml::MotionConfig()};
  const auto base_at = [&](double t, Eigen::Isometry3d& T) {   // as outdoorSensorInterface: EKF for x, y, yaw, IMU for roll and pitch
    size_t i = 0; while (i < odom.size() && odom[i].t < t) ++i;
    if (odom.empty()) return false;
    const Odom &q = odom[std::min(i, odom.size() - 1)], &p = odom[i ? i - 1 : 0];
    const double f = q.t > p.t ? std::max(0.0, std::min(1.0, (t - p.t)/(q.t - p.t))) : 0;
    const double yaw = p.yaw + f*wrapAngle(q.yaw - p.yaw);
    Eigen::Quaterniond o; if (!imu.orientation(t, o)) return false;
    const Eigen::Matrix3d R = o.toRotationMatrix();
    T = Eigen::Isometry3d::Identity();
    T.linear() = Eigen::AngleAxisd(yaw - ml::yawOf(R), Eigen::Vector3d::UnitZ()).toRotationMatrix()*R;
    T.translation() = Eigen::Vector3d(p.x + f*(q.x - p.x), p.y + f*(q.y - p.y), 0);
    return true;
  };
  MatchConfig mc; mc.threads = 4;
  std::unique_ptr<LocalizationCore> core; int count[4] = {0, 0, 0, 0}; double last = -1; Eigen::Vector3d last_centre; std::vector<double> ms;
  std::deque<std::pair<double, ml::Scan>> queue;
  for (const rosbag::MessageInstance& m : view) {
    if (m.getTime().toSec() - start < from - 3) continue;
    if (const auto i = m.instantiate<sensor_msgs::Imu>()) imu.add(ml::toSample(*i));
    else if (const auto o = m.instantiate<nav_msgs::Odometry>()) {
      const auto& q = o->pose.pose.orientation;
      odom.push_back({o->header.stamp.toSec(), o->pose.pose.position.x, o->pose.pose.position.y, 2*std::atan2(q.z, q.w)});
      while (odom.size() > 400) odom.pop_front();
    } else if (const auto c = m.instantiate<sensor_msgs::PointCloud2>()) {
      if (m.getTime().toSec() - start < from) continue;
      ml::Scan s; double d = 0; std::string error;
      if (ml::toScan(*c, s, d, error)) queue.emplace_back(c->header.stamp.toSec(), std::move(s));
    }
    while (!queue.empty() && !odom.empty() && odom.back().t > queue.front().first + 0.06 && imu.lastImu() > queue.front().first + 0.06) {
      const double t = queue.front().first; const ml::Scan scan = std::move(queue.front().second); queue.pop_front();
      const auto begin = std::chrono::steady_clock::now();
      Eigen::Isometry3d base; if (!base_at(t, base)) continue;
      std::vector<Eigen::Isometry3d> bins(60); bool ok = true;
      for (int b = 0; b < 60; ++b) ok = ok && base_at(t + 0.001*b, bins[b]);
      if (!ok) continue;
      Cloud all; const Eigen::Vector3d centre = base*lidar;
      for (const auto& p : scan) {
        const Eigen::Vector3d w = bins[std::min(59, static_cast<int>(p.t*1000))]*(p.p.cast<double>() + lidar);
        const double r = (w - centre).norm(); if (r >= 2.0 && r <= 60) all.push_back(pcl::PointXYZ(w.x(), w.y(), w.z()));
      }
      Cloud::Ptr thin = voxelFilter(all, 0.4);
      const double yaw = ml::yawOf(base.linear());
      if (!core) {
        double g = 0; map.ground(atof(a[3].c_str()), atof(a[4].c_str()), g);
        Pose4 guess; guess.yaw = wrapAngle(ml::radians(atof(a[5].c_str())) - yaw);
        const Eigen::Vector3d r = guess*base.translation(); guess.x = atof(a[3].c_str()) - r.x(); guess.y = atof(a[4].c_str()) - r.y(); guess.z = g + 0.30;
        core.reset(new LocalizationCore(CoreConfig(), guess));
      }
      MatchResult r;
      if (core->state() == State::INITIALIZING) {
        const Eigen::Vector3d g = core->estimate()*base.translation();
        core->initialize(search(map, *thin, centre, base.translation(), yaw, g.x(), g.y(), wrapAngle(core->estimate().yaw + yaw), SearchConfig(), mc));
      } else if (core->state() != State::LOST) {
        r = match(map, *thin, centre, core->estimate(), mc);
        const double driven = (centre - last_centre).head<2>().norm(), dt = t - last;
        if (driven > 1.0 + 2.0*dt) core->lose("odometry jumped"); else core->update(r, centre, driven, dt);
      }
      last = t; last_centre = centre; ++count[static_cast<int>(core->state())];
      ms.push_back(1e3*std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count());
      if (core->usable()) {
        const Pose4 e = core->estimate();   // the estimate, not the slowly moving output: the best this method can do
        const Eigen::Isometry3d T = ml::yawPose(e.x, e.y, e.z, e.yaw)*base; const Eigen::Quaterniond q(T.linear());
        fprintf(out, "%.6f %.4f %.4f %.4f %.6f %.6f %.6f %.6f\n", t, T.translation().x(), T.translation().y(), T.translation().z(), q.x(), q.y(), q.z(), q.w());
      }
    }
  }
  fclose(out);
  std::sort(ms.begin(), ms.end());
  printf("baseline %zu scans: TRACKING %d, DEGRADED %d, INITIALIZING %d, LOST %d; %.0f ms median\n", ms.size(), count[1], count[2], count[0], count[3], ms.empty() ? 0.0 : ms[ms.size()/2]);
  return 0;
}
