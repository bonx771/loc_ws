#pragma once
// Sliding window over the last poses (GTSAM). Couples, for every scan:
//   scan to map, scan to an earlier scan, rotation and tilt of the IMU, wheels if there are any.
#include <deque>
#include <memory>
#include <vector>

#include <map_localization/common.h>
#include <map_localization/motion.h>

namespace map_localization {

enum class ImuMode { kNone, kRotation, kPreintegration };

struct WindowConfig {
  double lag = 3.0;                      // s
  ImuMode imu = ImuMode::kRotation;      // see README: raw gyro and accelerometer need a better clock
  // Relative rotation of the IMU between two scans, rad. The floor covers the
  // error of its time stamps while the robot turns.
  double rotation_floor = radians(0.05), rotation_rate = radians(0.02);   // rad, rad per s
  double rotation_timing = 0.010;        // s, times the turn rate
  double tilt_sigma = radians(0.7);      // roll and pitch against gravity: mounting and map tilt
  // Wheels: distance between two scans
  double wheel_floor = 0.010, wheel_scale = 0.05, wheel_side = 0.03;      // m, share of the distance
  // Accelerometer and gyro, only for kPreintegration
  double gyro_noise = 5e-4, acc_noise = 2e-2, gyro_walk = 1e-5, acc_walk = 1e-3;
  Vector3d gravity = Vector3d(0, 0, -9.81);   // in the map
  Isometry3d base_to_imu = Isometry3d::Identity();
};

// Quadratic cost of a pose around the point where it was linearized. The match
// with the map is kept in this form, so that no scan is matched twice.
struct PoseCost { Isometry3d at = Isometry3d::Identity(); Matrix6d H = Matrix6d::Zero(); Vector6d g = Vector6d::Zero(); };

class Window {
 public:
  explicit Window(const WindowConfig& config);
  ~Window();

  void reset(double t, const Isometry3d& pose, const Vector3d& velocity, double sigma_position, double sigma_rotation);

  struct Frame {
    double t = 0;
    Isometry3d guess = Isometry3d::Identity();
    Motion::Relative motion;                    // from the frame before
    std::vector<ImuSample> imu;                 // from the frame before to this one, both ends interpolated
    bool has_tilt = false; Quaterniond tilt = Quaterniond::Identity();
    bool has_map = false; PoseCost map;
    int against = -1;                           // number of an earlier frame that this scan was aligned with
    Isometry3d scan_relative = Isometry3d::Identity(); Matrix6d scan_information = Matrix6d::Zero();
  };
  // Adds a frame, returns its number.
  int add(const Frame& frame);

  int last() const { return count_ - 1; }
  double lastTime() const { return last_time_; }
  bool contains(int number) const;
  Isometry3d pose(int number) const;
  Isometry3d pose() const { return pose(last()); }
  Vector3d velocity() const { return velocity_; }        // in the map
  Twist twist() const;                                    // the same in the base frame, with the turn rate
  double speed() const { return speed_; }                 // mean over about a second, zero while standing
  const Vector3d& gyroBias() const { return gyro_bias_; }
  Matrix6d covariance() const;                            // of the last pose, rotation first

 private:
  struct Graph;
  WindowConfig config_;
  std::unique_ptr<Graph> graph_;
  int count_ = 0;
  double last_time_ = 0;
  std::deque<std::pair<int, double>> times_;              // number and time of the frames in the window
  Vector3d velocity_ = Vector3d::Zero(), turn_ = Vector3d::Zero(), gyro_bias_ = Vector3d::Zero();
  double speed_ = 0;
};

}  // namespace map_localization
