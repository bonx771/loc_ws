#pragma once
// From raw sensors to a trusted pose of base_link in the map. ROS free.
// Inputs: 3D LiDAR and IMU. Wheels are an option and off by default.
//
//   INITIALIZING  searching the whole map, then confirming the place found
//   TRACKING      the scans match the map
//   DEGRADED      they do not, or leave a direction open: odometry carries the pose
//   LOST          nothing to rely on, the search starts again by itself
#include <functional>
#include <future>
#include <string>

#include <map_localization/global_search.h>
#include <map_localization/lidar_odometry.h>
#include <map_localization/motion.h>
#include <map_localization/window.h>

namespace map_localization {

enum class State : uint8_t { INITIALIZING, TRACKING, DEGRADED, LOST };
const char* stateName(State s);

struct LocalizerConfig {
  Isometry3d base_to_lidar = Isometry3d::Identity();   // extrinsic, base <- lidar
  Matrix3d imu_mount = Matrix3d::Identity();           // base <- imu
  bool use_wheels = false;
  double imu_delay = 0, wheel_delay = 0;               // s, taken off the time stamps
  double imu_period = 0;                               // s, evens out the time stamps of the IMU, 0: off
  double base_height = 0.30;                           // m, base_link above the ground
  double min_range = 1.5, max_range = 80.0;            // m
  double scan_voxel = 0.30; int max_points = 5000;
  // Search
  SearchConfig search;
  double gather_time = 3.0;                            // s of scans that enter one search
  int gather_scans = 10;
  int confirm = 5;                                     // scans that must agree fully before the pose is usable,
                                                       // out of six times as many, with less than three that contradict
  bool background = false;                             // search in a thread of its own
  bool absolute_heading = false;                       // only after the heading of the IMU has been verified
  double heading_offset = 0, heading_tolerance = radians(15);   // yaw(map) = yaw(imu) + offset
  // Tracking
  MatchConfig match;
  WindowConfig window;
  bool use_map = true, use_scan_scan = true;
  double map_sigma = 0.05, map_points = 300;           // m, and the points that count as independent
  double scan_points = 100;
  double min_inlier_ratio = 0.45, max_rms = 0.12;
  double contradiction_ratio = 0.25; int lost_after = 10;
  double blind_distance = 20.0, blind_time = 60.0;     // m, s
  double max_correction = 0.50, max_turn = radians(5);
};

struct Estimate {
  double t = 0;
  State state = State::INITIALIZING;
  std::string message;
  bool usable = false;
  Isometry3d pose = Isometry3d::Identity();            // map <- base_link at t
  Matrix6d covariance = Matrix6d::Identity();          // rotation first
  MatchResult match;
  double blind_distance = 0;
  double compute_ms = 0;
  bool searched = false; SearchResult search;          // a search has ended with this scan
};

class Localizer {
 public:
  Localizer(const PriorMap& map, const LocalizerConfig& config);
  ~Localizer();

  void imu(ImuSample s);
  void wheels(WheelSample s);                          // ignored unless use_wheels
  // Scans in the frame of the LiDAR, in order of time. Call when the IMU
  // (and the wheels, if used) have reached the end of the scan, see ready().
  Estimate scan(double t, const Scan& scan);
  bool ready(double end_of_scan) const;

  // Starts again. With a guess the search looks around it only.
  void restart(const std::string& why, const Isometry3d* guess = nullptr);
  Isometry3d extrapolate(double t) const;               // pose at a moment after the last scan
  const Points& places() const { return places_; }
  State state() const { return state_; }

 private:
  struct Gathered { double t; Points points; Isometry3d pose; };   // deskewed, base frame at t, pose in odometry_

  void initialize(double t, const Points& points, Estimate& e);
  void search(double t, const Points& points, Estimate& e);
  void track(double t, const Points& points, Estimate& e);
  void alignWithScans(double t, const Points& points, Window::Frame& f) const;
  std::string judge(const MatchResult& m, const Isometry3d& predicted, double distance, double dt) const;
  void lose(const std::string& why);

  const PriorMap& map_;
  LocalizerConfig config_;
  Points places_;
  Motion motion_;
  SteadyClock imu_clock_;
  Window window_;
  LidarOdometry odometry_;                              // only while the place is unknown
  State state_ = State::INITIALIZING;
  std::string message_ = "waiting for the first scan";
  std::deque<Gathered> gathered_;
  LocalMap recent_;                                     // the last scans, with the poses of the window
  bool has_guess_ = false; Isometry3d guess_ = Isometry3d::Identity();
  int confirmed_ = 0, confirm_tries_ = 0, confirm_doubts_ = 0; bool tracking_ = false;
  int contradictions_ = 0;
  double blind_distance_ = 0, blind_time_ = 0;

  struct Job { Isometry3d pose, level_to_base; int breaks = 0; std::future<SearchResult> result; };
  std::unique_ptr<Job> job_;
};

}  // namespace map_localization
