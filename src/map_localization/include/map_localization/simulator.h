#pragma once
// Synthetic Helios 32 scans, cast into the prior map itself. Good for testing the
// search and the estimator, too kind as a proof of accuracy: the real world has
// changed since the map was made, the synthetic one has not.
#include <random>

#include <map_localization/prior_map.h>

namespace map_localization {

struct Box { Vector3d centre; Vector3d half; double yaw = 0; };   // an object that is not in the map

struct SimConfig {
  double rate = 20.0;              // Hz
  int columns = 900;
  double range_noise = 0.02;       // m
  double dropout = 0.05;
  double min_range = 1.2, max_range = 90.0;
};

const std::vector<double>& heliosElevations();   // deg

// Distance along the ray to the map, negative: nothing hit.
double castRay(const PriorMap& map, const Vector3d& origin, const Vector3d& direction, double max_range);

// pose_at(t): map <- LiDAR at t seconds after the start of the scan. Points are
// in the LiDAR frame at the time they were measured, as the real driver gives them.
template <typename PoseAt>
Scan simulateScan(const PriorMap& map, const PoseAt& pose_at, const std::vector<Box>& objects, const SimConfig& c, std::mt19937& rng);

double castBoxes(const std::vector<Box>& boxes, const Vector3d& o, const Vector3d& d);

template <typename PoseAt>
Scan simulateScan(const PriorMap& map, const PoseAt& pose_at, const std::vector<Box>& objects, const SimConfig& c, std::mt19937& rng) {
  const std::vector<double>& rings = heliosElevations();
  const int nr = static_cast<int>(rings.size());
  std::vector<float> range(static_cast<size_t>(c.columns)*nr, -1.f);
  const auto direction = [&](int col, int ring) {
    const double az = -2*M_PI*col/c.columns, el = radians(rings[ring]);
    return Vector3d(std::cos(el)*std::cos(az), std::cos(el)*std::sin(az), std::sin(el));
  };
#pragma omp parallel for schedule(dynamic, 16)
  for (int col = 0; col < c.columns; ++col) {
    const Isometry3d T = pose_at(col/(c.rate*c.columns));
    for (int ring = 0; ring < nr; ++ring) {
      const Vector3d d = T.linear()*direction(col, ring);
      double r = castRay(map, T.translation(), d, c.max_range);
      const double b = castBoxes(objects, T.translation(), d);
      if (b > 0 && (r < 0 || b < r)) r = b;
      range[static_cast<size_t>(col)*nr + ring] = static_cast<float>(r);
    }
  }
  std::normal_distribution<double> noise(0, c.range_noise);
  std::uniform_real_distribution<double> u(0, 1);
  Scan scan;
  scan.reserve(range.size());
  for (int col = 0; col < c.columns; ++col) for (int ring = 0; ring < nr; ++ring) {
    const double r = range[static_cast<size_t>(col)*nr + ring] + noise(rng);
    if (r < c.min_range || r > c.max_range || u(rng) < c.dropout) continue;
    ScanPoint q;
    q.p = (r*direction(col, ring)).template cast<float>();
    q.t = static_cast<float>(col/(c.rate*c.columns));
    scan.push_back(q);
  }
  return scan;
}

}  // namespace map_localization
