#pragma once
// Point to plane alignment of a scan with the prior map, six degrees of freedom.
#include <map_localization/prior_map.h>

namespace map_localization {

struct MatchConfig {
  int iterations = 20;
  double max_distance = 1.0;       // m, correspondence limit at the start
  double min_distance = 0.30;      // m, and at the end
  double huber = 0.08;             // m
  double inlier_distance = 0.20;   // m
  double min_information = 0.003;  // share of the points that must constrain a direction
  int min_points = 150;
  double structure_height = 0.5;   // m above the ground of the map
  int min_structure = 80;
  int threads = 4;
};

// What is known about the pose before the match, as information (rotation first).
struct PosePrior {
  Isometry3d pose = Isometry3d::Identity();
  Matrix6d information = Matrix6d::Zero();
};

struct MatchResult {
  bool valid = false, converged = false;
  Isometry3d pose = Isometry3d::Identity();   // map <- scan frame
  Matrix6d H = Matrix6d::Zero();              // of the map alone at the pose, in units of 1/m^2 per point
  Vector6d g = Vector6d::Zero();              // its gradient, not zero where a prior pulls
  int used = 0;
  int unobservable = 0;                       // directions that the scan does not constrain, 0..6
  double weakest = 0;
  double inlier_ratio = 0;                    // points above the ground that lie on the map
  int structure = 0;
  double rms = 0;                             // m, of the inliers
};

MatchResult match(const PriorMap& map, const Points& scan, const PosePrior& prior, const MatchConfig& config);

// Rates a pose without moving it: inlier_ratio, structure and rms only.
void rate(const PriorMap& map, const Points& scan, const MatchConfig& config, MatchResult& result);

// Share of the rays that pass through a surface of the map before they end.
double penetration(const PriorMap& map, const Points& scan, const Isometry3d& pose, int max_rays = 400);

}  // namespace map_localization
