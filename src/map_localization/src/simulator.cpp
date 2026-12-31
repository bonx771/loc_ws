#include <map_localization/simulator.h>

namespace map_localization {

// Approximate: -55..15 deg, dense around the horizon. The rings between -37 and
// -25 deg are those measured on the robot (self_occlusion.yaml).
const std::vector<double>& heliosElevations() {
  static const std::vector<double> rings = {15, 13, 11, 9, 7, 5.5, 4, 2.67, 1.33, 0, -1.33, -2.67, -4, -5.33, -6.67, -8,
                                            -10, -12, -14.5, -17, -19.5, -22.2, -24.9, -27.6, -30.7, -33.6, -36.7, -40, -43.5, -47, -51, -55};
  return rings;
}

double castRay(const PriorMap& map, const Vector3d& o, const Vector3d& d, double max_range) {
  const DistanceGrid& grid = map.fine();
  const double v = map.config().voxel;
  double s = 0.3;
  while (s < max_range) {
    const Vector3d p = o + s*d;
    const double free = grid.distance(p);
    if (free > 0.45) { s += free - 0.30; continue; }   // half the diagonal of a cell is 0.22 m
    const int id = map.at(p);
    if (id >= 0) {
      const Vector3d m = map.point(id).cast<double>();
      if (map.hasNormal(id)) {
        const Vector3d n = map.normal(id).cast<double>();
        const double c = n.dot(d);
        if (std::fabs(c) > 0.02) {
          const double hit = n.dot(m - o)/c;
          if (std::fabs(hit - s) < 2.0*v) return hit;
        }
      }
      return d.dot(m - o);
    }
    s += 0.45*v;
  }
  return -1;
}

double castBoxes(const std::vector<Box>& boxes, const Vector3d& o, const Vector3d& d) {
  double best = -1;
  for (const Box& b : boxes) {
    const Matrix3d R = Eigen::AngleAxisd(-b.yaw, Vector3d::UnitZ()).toRotationMatrix();
    const Vector3d p = R*(o - b.centre), q = R*d;
    double in = -1e9, out = 1e9;
    for (int i = 0; i < 3; ++i) {
      if (std::fabs(q(i)) < 1e-9) { if (std::fabs(p(i)) > b.half(i)) { in = 1e9; } continue; }
      double t1 = (-b.half(i) - p(i))/q(i), t2 = (b.half(i) - p(i))/q(i);
      if (t1 > t2) std::swap(t1, t2);
      in = std::max(in, t1); out = std::min(out, t2);
    }
    if (in <= out && in > 0 && (best < 0 || in < best)) best = in;
  }
  return best;
}

}  // namespace map_localization
