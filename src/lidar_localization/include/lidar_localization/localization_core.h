#pragma once
// Decides which matches to believe and how the correction reaches the rest of
// the robot. ROS free, see test/localization_test.cpp.
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <string>

#include <lidar_localization/scan_matcher.h>

namespace lidar_localization {

enum class State : uint8_t { INITIALIZING, TRACKING, DEGRADED, LOST };

inline const char* stateName(State s) {
  static const char* const names[] = {"INITIALIZING", "TRACKING", "DEGRADED", "LOST"};
  return names[static_cast<int>(s)];
}

struct CoreConfig {
  double min_inlier_ratio = 0.50;      // below: the scan does not confirm the pose
  double init_inlier_ratio = 0.60;     // a first pose needs more evidence
  double init_margin = 0.10;           // and must beat every other pose by this much
  double max_rms = 0.15;               // m
  double max_step = 0.6;               // m, larger corrections between two scans are not believed
  double max_yaw_step = 0.10;          // rad
  double blind_distance = 15.0;        // m on odometry alone before LOST
  double blind_time = 60.0;            // s on odometry alone before LOST, only while driving
  int lost_after = 10;                 // contradicting scans in a row before LOST
  double contradiction_ratio = 0.25;   // below: the map contradicts the pose
  double max_linear_rate = 0.30;       // m/s, how fast map -> odom may move while driving
  double max_vertical_rate = 0.50;     // m/s
  double max_yaw_rate = 0.09;          // rad/s
};

class LocalizationCore {
 public:
  LocalizationCore(const CoreConfig& config, const Pose4& guess) : config_(config), estimate_(guess), output_(guess) {}

  State state() const { return state_; }
  const std::string& message() const { return message_; }
  // INITIALIZING and LOST never allow autonomous driving.
  bool usable() const { return state_ == State::TRACKING || state_ == State::DEGRADED; }
  const Pose4& estimate() const { return estimate_; }  // latest belief, prior of the next match
  const Pose4& output() const { return output_; }      // what is broadcast
  double blindDistance() const { return blind_distance_; }

  // Back to the start with a new guess, for example from RViz.
  void reset(const Pose4& guess, const std::string& why) {
    state_ = State::INITIALIZING;
    message_ = why;
    estimate_ = output_ = guess;
    contradictions_ = 0;
  }

  // First pose. The correction applies at once, the robot is not driving.
  bool initialize(const SearchResult& found) {
    const MatchResult& m = found.match;
    if (!found.found) message_ = "no candidate pose, is the robot inside the map and near the guess?";
    else if (m.unobservable) message_ = "too little structure around the robot to find its pose";
    else if (m.inlier_ratio < config_.init_inlier_ratio) message_ = "best pose matches only " + percent(m.inlier_ratio);
    else if (m.rms > config_.max_rms) message_ = "best pose is " + number(m.rms) + " m rms off the map";
    else if (m.inlier_ratio - found.runner_up < config_.init_margin)
      message_ = "ambiguous: another pose matches " + percent(found.runner_up) + ", the best " + percent(m.inlier_ratio);
    else {
      estimate_ = output_ = m.pose;
      state_ = State::TRACKING;
      message_ = "initialized with " + percent(m.inlier_ratio) + " inliers";
      contradictions_ = 0;
      blind_distance_ = blind_time_ = 0;
      return true;
    }
    return false;
  }

  // One match of a scan. driven, elapsed: m and s since the scan before;
  // centre: LiDAR position in the odom frame.
  void update(const MatchResult& m, const Eigen::Vector3d& centre, double driven, double elapsed) {
    if (!usable()) return;
    const std::string doubt = judge(m, centre);
    if (doubt.empty()) {
      estimate_ = m.pose;
      contradictions_ = 0;
      if (!m.unobservable) {
        state_ = State::TRACKING;
        message_.clear();
        blind_distance_ = blind_time_ = 0;
        return;
      }
      message_ = std::to_string(m.unobservable) + " direction(s) without structure, odometry fills in";
    } else {
      message_ = doubt;
      contradictions_ = m.valid && m.inlier_ratio < config_.contradiction_ratio ? contradictions_ + 1 : 0;
    }
    state_ = State::DEGRADED;
    blind_distance_ += driven;
    if (driven > 0.005) blind_time_ += elapsed;
    if (contradictions_ >= config_.lost_after) lose("scans contradict the map: " + doubt);
    else if (blind_distance_ > config_.blind_distance) lose("no reliable match for " + number(blind_distance_) + " m");
    else if (blind_time_ > config_.blind_time) lose("no reliable match for " + number(blind_time_) + " s of driving");
  }

  void lose(const std::string& why) {
    state_ = State::LOST;
    message_ = why;
  }

  // Moves the broadcast transform towards the estimate, slow enough for the
  // path follower. The limits apply at the robot, not at the odom origin.
  void advance(const Eigen::Vector3d& centre, double dt) {
    if (!usable() || !(dt > 0)) return;
    const Eigen::Vector3d from = output_*centre, to = estimate_*centre;
    Eigen::Vector3d step = to - from;
    const double flat = step.head<2>().norm(), limit = config_.max_linear_rate*dt;
    if (flat > limit) step.head<2>() *= limit/flat;
    step.z() = clamp(step.z(), config_.max_vertical_rate*dt);
    Pose4 next;
    next.yaw = wrapAngle(output_.yaw + clamp(wrapAngle(estimate_.yaw - output_.yaw), config_.max_yaw_rate*dt));
    const Eigen::Vector3d p = from + step, r = next*centre;   // next has no translation yet
    next.x = p.x() - r.x(); next.y = p.y() - r.y(); next.z = p.z() - r.z();
    output_ = next;
  }

 private:
  static double clamp(double v, double limit) { return std::max(-limit, std::min(v, limit)); }
  static std::string number(double v) { char t[32]; snprintf(t, sizeof(t), "%.2f", v); return t; }
  static std::string percent(double v) { char t[32]; snprintf(t, sizeof(t), "%.0f%%", 100*v); return t; }

  // Why a match is not believed. Empty: it is.
  std::string judge(const MatchResult& m, const Eigen::Vector3d& centre) const {
    if (!m.valid) return "too few points on the map";
    if (m.inlier_ratio < config_.min_inlier_ratio) return "only " + percent(m.inlier_ratio) + " of the structures seen are on the map";
    if (m.rms > config_.max_rms) return "match is " + number(m.rms) + " m rms off";
    if (!m.converged) return "match did not converge";
    const double step = (m.pose*centre - estimate_*centre).head<2>().norm();
    const double turn = std::fabs(wrapAngle(m.pose.yaw - estimate_.yaw));
    if (step > config_.max_step || turn > config_.max_yaw_step)
      return "implausible correction of " + number(step) + " m, " + number(turn) + " rad";
    return "";
  }

  CoreConfig config_;
  State state_ = State::INITIALIZING;
  std::string message_ = "waiting for the first scan";
  Pose4 estimate_, output_;
  int contradictions_ = 0;
  double blind_distance_ = 0, blind_time_ = 0;
};

}  // namespace lidar_localization
