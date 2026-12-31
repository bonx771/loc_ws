#pragma once
#include <cmath>
#include <cstdint>
#include <vector>

#include <Eigen/Dense>
#include <Eigen/Geometry>

namespace map_localization {

using Eigen::Isometry3d;
using Eigen::Matrix3d;
using Eigen::Quaterniond;
using Eigen::Vector3d;
using Eigen::Vector3f;
using Matrix6d = Eigen::Matrix<double, 6, 6>;
using Vector6d = Eigen::Matrix<double, 6, 1>;   // rotation first, as in GTSAM

struct ScanPoint {
  Vector3f p;
  float t = 0;   // s after the stamp of the scan
};
using Scan = std::vector<ScanPoint>;
using Points = std::vector<Vector3d>;

inline double wrapAngle(double a) { return std::atan2(std::sin(a), std::cos(a)); }
inline double degrees(double rad) { return rad*180.0/M_PI; }
inline double radians(double deg) { return deg*M_PI/180.0; }
inline double yawOf(const Matrix3d& R) { return std::atan2(R(1, 0), R(0, 0)); }

inline Matrix3d skew(const Vector3d& v) {
  Matrix3d m;
  m << 0, -v.z(), v.y(), v.z(), 0, -v.x(), -v.y(), v.x(), 0;
  return m;
}
inline Matrix3d expSO3(const Vector3d& w) {
  const double a = w.norm();
  return a < 1e-12 ? Matrix3d(Matrix3d::Identity() + skew(w)) : Eigen::AngleAxisd(a, w/a).toRotationMatrix();
}
// T*exp(d) with the rotation and the translation applied in the frame of T.
inline Isometry3d retract(const Isometry3d& T, const Vector6d& d) {
  Isometry3d r = T;
  r.linear() = Quaterniond(T.linear()*expSO3(d.head<3>())).normalized().toRotationMatrix();
  r.translation() += T.linear()*d.tail<3>();
  return r;
}
inline Isometry3d yawPose(double x, double y, double z, double yaw) {
  Isometry3d T = Isometry3d::Identity();
  T.linear() = Eigen::AngleAxisd(yaw, Vector3d::UnitZ()).toRotationMatrix();
  T.translation() = Vector3d(x, y, z);
  return T;
}

// Integer cell of a point, 21 bits per axis.
inline uint64_t voxelKey(int x, int y, int z) {
  const auto k = [](int v) { return static_cast<uint64_t>(v + (1 << 20)) & 0x1FFFFF; };
  return (k(x) << 42) | (k(y) << 21) | k(z);
}
inline int cellOf(double v, double size) { return static_cast<int>(std::floor(v/size)); }

// One centroid per occupied voxel.
Points voxelFilter(const Points& in, double size);

// The inverse of an Isometry3d takes the rotation as orthogonal. In a chain of
// poses that are computed from each other the rounding error then triples with
// every step, and after some 35 steps nothing is right any more. Every pose that
// is kept goes through this.
inline Isometry3d normalized(const Isometry3d& T) {
  Isometry3d n = Isometry3d::Identity();
  n.linear() = Quaterniond(T.linear()).normalized().toRotationMatrix();
  n.translation() = T.translation();
  return n;
}

}  // namespace map_localization
