#include <map_localization/config_yaml.h>

#include <functional>
#include <map>

#include <yaml-cpp/yaml.h>

namespace map_localization {
namespace {
Isometry3d pose(const YAML::Node& n) {   // x y z roll pitch yaw, m and deg
  const auto v = n.as<std::vector<double>>();
  if (v.size() != 6) throw std::runtime_error("a pose needs six numbers: x y z roll pitch yaw");
  Isometry3d T = Isometry3d::Identity();
  T.linear() = (Eigen::AngleAxisd(radians(v[5]), Vector3d::UnitZ())*Eigen::AngleAxisd(radians(v[4]), Vector3d::UnitY())*
                Eigen::AngleAxisd(radians(v[3]), Vector3d::UnitX())).toRotationMatrix();
  T.translation() = Vector3d(v[0], v[1], v[2]);
  return T;
}
}  // namespace

bool loadConfig(const std::string& file, MapConfig& map, LocalizerConfig& c, std::string& error) {
  using N = const YAML::Node&;
  using Set = std::function<void(N)>;
  const auto number = [](double& v) { return Set([&v](N n) { v = n.as<double>(); }); };
  const auto angle = [](double& v) { return Set([&v](N n) { v = radians(n.as<double>()); }); };
  const auto integer = [](int& v) { return Set([&v](N n) { v = n.as<int>(); }); };
  const auto flag = [](bool& v) { return Set([&v](N n) { v = n.as<bool>(); }); };
  const std::map<std::string, Set> keys = {
      {"map/voxel", number(map.voxel)}, {"map/normal_radius", number(map.normal_radius)}, {"map/min_points", integer(map.min_points)},
      {"map/ground_cell", number(map.ground_cell)},
      {"robot/base_to_lidar", [&](N n) { c.base_to_lidar = pose(n); }},
      {"robot/base_to_imu", [&](N n) { const Isometry3d T = pose(n); c.imu_mount = T.linear(); c.window.base_to_imu = T; }},
      {"robot/base_height", number(c.base_height)}, {"robot/use_wheels", flag(c.use_wheels)}, {"robot/imu_delay", number(c.imu_delay)}, {"robot/wheel_delay", number(c.wheel_delay)}, {"robot/imu_period", number(c.imu_period)},
      {"scan/min_range", number(c.min_range)}, {"scan/max_range", number(c.max_range)}, {"scan/voxel", number(c.scan_voxel)}, {"scan/max_points", integer(c.max_points)},
      {"search/yaw_step", angle(c.search.yaw_step)}, {"search/probes", integer(c.search.probes)}, {"search/probe_range", number(c.search.probe_range)},
      {"search/keep", integer(c.search.keep)}, {"search/refine", integer(c.search.refine)}, {"search/threads", integer(c.search.threads)},
      {"search/min_inlier_ratio", number(c.search.min_inlier_ratio)}, {"search/min_margin", number(c.search.min_margin)}, {"search/max_rms", number(c.search.max_rms)},
      {"search/max_penetration", number(c.search.max_penetration)}, {"search/min_structure", integer(c.search.min_structure)}, {"search/min_information", number(c.search.min_information)},
      {"search/gather_time", number(c.gather_time)}, {"search/gather_scans", integer(c.gather_scans)}, {"search/confirm", integer(c.confirm)},
      {"search/absolute_heading", flag(c.absolute_heading)}, {"search/heading_offset", angle(c.heading_offset)}, {"search/heading_tolerance", angle(c.heading_tolerance)},
      {"match/iterations", integer(c.match.iterations)}, {"match/max_distance", number(c.match.max_distance)}, {"match/min_distance", number(c.match.min_distance)},
      {"match/huber", number(c.match.huber)}, {"match/inlier_distance", number(c.match.inlier_distance)}, {"match/min_information", number(c.match.min_information)}, {"match/threads", integer(c.match.threads)},
      {"track/use_map", flag(c.use_map)}, {"track/use_scan_scan", flag(c.use_scan_scan)}, {"track/map_sigma", number(c.map_sigma)}, {"track/map_points", number(c.map_points)},
      {"track/scan_points", number(c.scan_points)}, {"track/min_inlier_ratio", number(c.min_inlier_ratio)}, {"track/max_rms", number(c.max_rms)},
      {"track/contradiction_ratio", number(c.contradiction_ratio)}, {"track/lost_after", integer(c.lost_after)}, {"track/blind_distance", number(c.blind_distance)}, {"track/blind_time", number(c.blind_time)},
      {"track/max_correction", number(c.max_correction)}, {"track/max_turn", angle(c.max_turn)},
      {"window/lag", number(c.window.lag)}, {"window/imu", [&](N n) { const auto s = n.as<std::string>();
        if (s == "none") c.window.imu = ImuMode::kNone; else if (s == "rotation") c.window.imu = ImuMode::kRotation;
        else if (s == "preintegration") c.window.imu = ImuMode::kPreintegration; else throw std::runtime_error("window/imu: none, rotation or preintegration"); }},
      {"window/rotation_floor", angle(c.window.rotation_floor)}, {"window/rotation_rate", angle(c.window.rotation_rate)}, {"window/rotation_timing", number(c.window.rotation_timing)},
      {"window/tilt_sigma", angle(c.window.tilt_sigma)}, {"window/wheel_floor", number(c.window.wheel_floor)}, {"window/wheel_scale", number(c.window.wheel_scale)}, {"window/wheel_side", number(c.window.wheel_side)},
      {"window/gravity_tilt", [&](N n) { const auto v = n.as<std::vector<double>>(); if (v.size() != 2) throw std::runtime_error("window/gravity_tilt needs two angles");
        c.window.gravity = expSO3(Vector3d(radians(v[0]), radians(v[1]), 0))*Vector3d(0, 0, -9.81); }},
  };
  try {
    const YAML::Node root = YAML::LoadFile(file);
    for (const auto& section : root) for (const auto& item : section.second) {
      const std::string key = section.first.as<std::string>() + "/" + item.first.as<std::string>();
      const auto found = keys.find(key);
      if (found == keys.end()) { error = "unknown key " + key + " in " + file; return false; }
      try { found->second(item.second); } catch (const std::exception& e) { error = key + ": " + e.what(); return false; }
    }
  } catch (const std::exception& e) { error = file + ": " + e.what(); return false; }
  return true;
}

}  // namespace map_localization
