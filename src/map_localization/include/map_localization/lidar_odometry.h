#pragma once
// Motion of the robot from its own scans: every scan against the last few put
// together, started with the rotation of the IMU. Needs neither map nor wheels.
// A single scan of 32 rings is not enough to compare with: its rings on the
// ground go along with the robot and pull the result towards standing still.
#include <deque>
#include <memory>

#include <map_localization/common.h>
#include <map_localization/motion.h>

namespace map_localization {

struct ScanCloud;

struct Alignment {
  bool ok = false;                        // converged, on enough points and near the start
  Isometry3d T = Isometry3d::Identity();  // key <- base
  Matrix6d information = Matrix6d::Zero();
};

// The surroundings from the last keys, in the frame of the newest one.
class LocalMap {
 public:
  void clear() { keys_.clear(); cloud_.reset(); }
  bool empty() const { return keys_.empty(); }
  int number() const { return keys_.back().number; }
  const Isometry3d& pose() const { return keys_.back().pose; }
  // Has the robot gone far enough, or has the newest key become too old?
  bool due(double t, const Isometry3d& pose, double max_age) const;
  void add(int number, double t, const Isometry3d& pose, const Points& points, int threads);
  // start: key <- base. independent: points that count as independent, the
  // optimizer itself is far too sure.
  Alignment align(const Points& points, const Isometry3d& start, double max_shift, double max_turn, double independent, int threads) const;

 private:
  struct Key { int number; double t; Isometry3d pose; Points points; };
  std::deque<Key> keys_;
  std::shared_ptr<ScanCloud> cloud_;
};

// Used until the place on the map is known: puts scans together and carries the
// place found over the time that the search took.
class LidarOdometry {
 public:
  void reset();
  // points: deskewed, in the base frame at t. False: the motion since the last scan is not known.
  bool add(double t, const Points& points, const Motion& motion, int threads);
  const Isometry3d& pose() const { return pose_; }   // base at the first scan <- base now
  const Twist& twist() const { return twist_; }
  int breaks() const { return breaks_; }              // poses before and after a break do not fit together

 private:
  LocalMap map_;
  Isometry3d pose_ = Isometry3d::Identity();
  Twist twist_;
  double last_ = 0; int breaks_ = 0, count_ = 0;
};

}  // namespace map_localization
