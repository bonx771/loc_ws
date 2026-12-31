#pragma once
// IMU and wheel samples, and the motion between two moments that follows from them.
#include <deque>

#include <map_localization/common.h>

namespace map_localization {

struct ImuSample {
  double t = 0;
  Quaterniond q = Quaterniond::Identity();   // roll and pitch against gravity, yaw as the device gives it
  Vector3d gyro = Vector3d::Zero(), acc = Vector3d::Zero();
};
struct WheelSample { double t = 0, vx = 0, vy = 0, wz = 0; };

// Velocity and turn rate in the base frame, for the time that no sensor covers.
struct Twist { Vector3d v = Vector3d::Zero(), w = Vector3d::Zero(); };

// The driver stamps a sample when it is decoded: late by a varying time, several
// at once. The device measures at a steady rate, which gives the times back. An
// arrival can only be late, so early ones count and late ones hardly do.
class SteadyClock {
 public:
  explicit SteadyClock(double period) : period_(period) {}
  double operator()(double arrival) {
    if (!(period_ > 0)) return arrival;
    const double expected = last_ + period_, late = arrival - expected;
    if (!started_ || late > 0.5 || late < -1.0) { started_ = true; return last_ = arrival; }
    return last_ = late < 0 ? std::max(arrival, last_ + 0.2*period_) : expected + 0.01*late;
  }
 private:
  double period_, last_ = 0;
  bool started_ = false;
};

struct MotionConfig {
  double keep = 60.0;             // s of history
  double max_gap = 0.25;          // s without a sample before the sensor counts as silent
  double max_speed = 3.0;         // m/s, wheel samples beyond are faults (jumps of the odometry)
  bool use_imu = true, use_wheels = false;
};

class Motion {
 public:
  explicit Motion(const MotionConfig& config) : config_(config) {}
  void add(const ImuSample& s);
  void add(const WheelSample& s);

  double lastImu() const { return imu_.empty() ? -1e18 : imu_.back().t; }
  double lastWheel() const { return wheels_.empty() ? -1e18 : wheels_.back().t; }
  // False when no sample is near: q is then the last known one.
  bool orientation(double t, Quaterniond& q) const;
  bool velocity(double t, WheelSample& v) const;
  const std::deque<ImuSample>& imu() const { return imu_; }

  struct Relative {
    Isometry3d T = Isometry3d::Identity();   // base at t0 <- base at t1
    bool imu = false, wheels = false;        // measured, not guessed
    double distance = 0;
  };
  // guess: v while there are no wheels, w while there is no IMU.
  Relative relative(double t0, double t1, const Twist& guess = Twist()) const;

 private:
  MotionConfig config_;
  std::deque<ImuSample> imu_;
  std::deque<WheelSample> wheels_;
};

// Every point moved to where base_link was at the stamp t of the scan.
Points deskew(const Motion& motion, double t, const Scan& scan, const Isometry3d& base_to_lidar, double min_range,
              double max_range, const Twist& guess = Twist());

}  // namespace map_localization
