#pragma once
// Matches gravity aligned scans against a fixed point cloud map. ROS free, so
// that it can be unit tested; lidarLocalization.cpp connects it to topics.
//
// The unknown is T = map <- odom with four degrees of freedom: x, y, z and yaw.
// Roll and pitch come from the IMU and are already part of the scan.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <string>
#include <unordered_map>
#include <vector>

#include <Eigen/Dense>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace lidar_localization {

using Cloud = pcl::PointCloud<pcl::PointXYZ>;

inline double wrapAngle(double a) { return std::atan2(std::sin(a), std::cos(a)); }

// Rigid transform about the vertical axis.
struct Pose4 {
  double x = 0, y = 0, z = 0, yaw = 0;

  Eigen::Vector3d operator*(const Eigen::Vector3d& p) const {
    const double c = std::cos(yaw), s = std::sin(yaw);
    return {x + c*p.x() - s*p.y(), y + s*p.x() + c*p.y(), z + p.z()};
  }
  bool finite() const { return std::isfinite(x) && std::isfinite(y) && std::isfinite(z) && std::isfinite(yaw); }
};

// One centroid per occupied voxel.
inline Cloud::Ptr voxelFilter(const Cloud& in, double size) {
  struct Sum { double x = 0, y = 0, z = 0; int n = 0; };
  const auto key = [size](const pcl::PointXYZ& p) {
    const auto k = [size](float v) { return static_cast<int64_t>(std::floor(v/size)) & 0x1FFFFF; };
    return (k(p.x) << 42) | (k(p.y) << 21) | k(p.z);
  };
  std::unordered_map<int64_t, size_t> index;
  std::vector<Sum> sums;
  index.reserve(in.size()/4 + 16);
  for (const auto& p : in.points) {
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) continue;
    const auto found = index.emplace(key(p), sums.size());
    if (found.second) sums.emplace_back();
    Sum& s = sums[found.first->second];
    s.x += p.x; s.y += p.y; s.z += p.z; ++s.n;
  }
  Cloud::Ptr out(new Cloud);
  out->reserve(sums.size());
  for (const Sum& s : sums) out->push_back(pcl::PointXYZ(s.x/s.n, s.y/s.n, s.z/s.n));
  return out;
}

class Map {
 public:
  // voxel: resolution of the stored map (m).
  bool build(const Cloud& raw, double voxel) {
    cloud_ = voxelFilter(raw, voxel);
    if (cloud_->size() < 100) return false;
    tree_.setInputCloud(cloud_);
    normals_.assign(cloud_->size(), Eigen::Vector3f::Zero());
    const double radius = 3.0*voxel;
#pragma omp parallel
    {
      std::vector<int> ids;
      std::vector<float> d2;
#pragma omp for schedule(dynamic, 1000)
      for (int i = 0; i < static_cast<int>(cloud_->size()); ++i) {
        if (tree_.radiusSearch(cloud_->points[i], radius, ids, d2, 30) < 5) continue;
        Eigen::Vector3d mean = Eigen::Vector3d::Zero();
        for (int id : ids) mean += cloud_->points[id].getVector3fMap().cast<double>();
        mean /= ids.size();
        Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
        for (int id : ids) {
          const Eigen::Vector3d d = cloud_->points[id].getVector3fMap().cast<double>() - mean;
          cov += d*d.transpose();
        }
        const Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigen(cov);
        // Only surfaces: thin in one direction, extended in the two others.
        if (eigen.eigenvalues()(0) < 0.1*eigen.eigenvalues()(1)) normals_[i] = eigen.eigenvectors().col(0).cast<float>();
      }
    }
    buildGround();
    return true;
  }

  size_t size() const { return cloud_ ? cloud_->size() : 0; }
  const Cloud& cloud() const { return *cloud_; }

  // Index of the nearest map point within the distance, -1: none.
  int nearest(const Eigen::Vector3d& p, double max_distance, double* distance = nullptr) const {
    thread_local std::vector<int> id(1);
    thread_local std::vector<float> d2(1);
    if (tree_.nearestKSearch(pcl::PointXYZ(p.x(), p.y(), p.z()), 1, id, d2) != 1) return -1;
    if (d2[0] > max_distance*max_distance) return -1;
    if (distance) *distance = std::sqrt(d2[0]);
    return id[0];
  }
  Eigen::Vector3d point(int i) const { return cloud_->points[i].getVector3fMap().cast<double>(); }
  // Zero vector where the map has no clear surface.
  Eigen::Vector3d normal(int i) const { return normals_[i].cast<double>(); }

  // Height of the ground around a position, false: outside of the map.
  bool ground(double x, double y, double& z) const {
    double best = std::numeric_limits<double>::infinity();
    const int cx = cell(x), cy = cell(y);
    for (int r = 0; r <= 2 && !std::isfinite(best); ++r) {
      double nearest_cell = std::numeric_limits<double>::infinity();
      for (int ix = cx - r; ix <= cx + r; ++ix) {
        for (int iy = cy - r; iy <= cy + r; ++iy) {
          const auto found = ground_.find(cellKey(ix, iy));
          const double d = std::hypot(ix - cx, iy - cy);
          if (found != ground_.end() && d < nearest_cell) { nearest_cell = d; best = found->second; }
        }
      }
    }
    z = best;
    return std::isfinite(best);
  }

 private:
  static int cell(double v) { return static_cast<int>(std::floor(v)); }  // 1 m
  static int64_t cellKey(int x, int y) { return (static_cast<int64_t>(x) << 32) ^ static_cast<uint32_t>(y); }

  void buildGround() {
    std::unordered_map<int64_t, std::vector<float>> columns;
    for (const auto& p : cloud_->points) columns[cellKey(cell(p.x), cell(p.y))].push_back(p.z);
    ground_.clear();
    for (auto& c : columns) {
      if (c.second.size() < 3) continue;
      // Not the minimum: single echoes below the ground are common.
      const auto low = c.second.begin() + c.second.size()/10;
      std::nth_element(c.second.begin(), low, c.second.end());
      ground_[c.first] = *low;
    }
  }

  Cloud::Ptr cloud_;
  pcl::KdTreeFLANN<pcl::PointXYZ> tree_;
  std::vector<Eigen::Vector3f> normals_;
  std::unordered_map<int64_t, float> ground_;
};

struct MatchConfig {
  int max_iterations = 20;
  double max_distance = 1.5;        // m, correspondence limit of the first iteration
  double min_distance = 0.4;        // m, and of the last ones
  double inlier_distance = 0.30;    // m, a point this close to the map confirms it
  double huber = 0.10;              // m, residuals beyond count linearly
  double min_information = 0.015;   // share of the scan that must constrain a direction
  int min_points = 200;
  double structure_height = 0.5;    // m above the ground of the map
  int min_structure = 100;          // fewer: the ratio is taken over all points
  int threads = 4;
};

struct MatchResult {
  bool valid = false;               // enough points to say anything
  bool converged = false;
  Pose4 pose;
  double inlier_ratio = 0;          // of the scan points that stand above the ground
  int structure = 0;                // number of those points
  double rms = 0;                   // m, of the inliers
  int unobservable = 0;             // directions left at the prior, 0..4
  double information = 0;           // of the weakest direction
};

// Point to plane ICP. scan is in the odom frame, centre is the LiDAR position in
// that frame. Directions that the scan does not constrain keep the prior.
inline MatchResult match(const Map& map, const Cloud& scan, const Eigen::Vector3d& centre,
                         const Pose4& prior, const MatchConfig& config) {
  MatchResult result;
  result.pose = prior;
  const int n = static_cast<int>(scan.size());
  if (n < config.min_points || map.size() == 0 || !prior.finite()) return result;
  result.valid = true;

  // Yaw turns about the LiDAR, otherwise it is coupled with x and y through the
  // distance from the odom origin.
  Eigen::Vector3d position = prior*centre;
  double yaw = prior.yaw;
  double limit = std::max(config.max_distance, config.min_distance);

  std::vector<Eigen::Vector3d> local(n);
  double lever = 0;
  for (int i = 0; i < n; ++i) {
    local[i] = scan.points[i].getVector3fMap().cast<double>() - centre;
    lever += local[i].head<2>().squaredNorm();
  }
  lever = std::sqrt(lever/n) + 1e-3;

  using Matrix4 = Eigen::Matrix4d;
  using Vector4 = Eigen::Vector4d;
  for (int iteration = 0; iteration < config.max_iterations; ++iteration) {
    const double c = std::cos(yaw), s = std::sin(yaw);
    Matrix4 H = Matrix4::Zero(), A = Matrix4::Zero();   // with and without weights
    Vector4 b = Vector4::Zero();
    int used = 0;
#pragma omp parallel num_threads(config.threads)
    {
      Matrix4 h = Matrix4::Zero(), a = Matrix4::Zero();
      Vector4 g = Vector4::Zero();
      int count = 0;
#pragma omp for nowait schedule(static)
      for (int i = 0; i < n; ++i) {
        const Eigen::Vector3d r(c*local[i].x() - s*local[i].y(), s*local[i].x() + c*local[i].y(), local[i].z());
        const Eigen::Vector3d p = position + r;
        const int id = map.nearest(p, limit);
        if (id < 0) continue;
        const Eigen::Vector3d normal = map.normal(id);
        if (normal.isZero()) continue;
        const double e = normal.dot(p - map.point(id));
        // Unknowns: x, y, z in m and yaw scaled to m at the mean point distance.
        Vector4 J;
        J << normal, (normal.y()*r.x() - normal.x()*r.y())/lever;
        const double w = std::fabs(e) <= config.huber ? 1.0 : config.huber/std::fabs(e);
        const Matrix4 JJ = J*J.transpose();
        a += JJ;
        h += w*JJ;
        g += w*e*J;
        ++count;
      }
#pragma omp critical
      { H += h; A += a; b += g; used += count; }
    }
    if (used < config.min_points/2) { result.valid = false; return result; }

    // Solve only in the directions that the scan constrains (idea: Zhang and
    // Singh 2016). Judged by the geometry alone: far from the solution the
    // robust weights are small, which says nothing about observability.
    const Eigen::SelfAdjointEigenSolver<Matrix4> eigen(A/n);
    result.information = eigen.eigenvalues()(0);
    result.unobservable = 0;
    while (result.unobservable < 4 && eigen.eigenvalues()(result.unobservable) < config.min_information)
      ++result.unobservable;   // ascending order
    const int known = 4 - result.unobservable;
    if (known == 0) { result.valid = false; return result; }
    const Eigen::MatrixXd V = eigen.eigenvectors().rightCols(known);
    const Eigen::MatrixXd reduced = V.transpose()*H*V;
    const Vector4 step = -V*reduced.ldlt().solve(V.transpose()*b);
    if (!step.allFinite()) { result.valid = false; return result; }
    position += step.head<3>();
    yaw = wrapAngle(yaw + step(3)/lever);
    const double moved = step.norm();
    if (moved < 0.002 && limit <= config.min_distance) { result.converged = true; break; }
    limit = std::max(config.min_distance, 0.7*limit);
    if (iteration + 1 == config.max_iterations) result.converged = moved < 0.02;
  }

  const double c = std::cos(yaw), s = std::sin(yaw);
  result.pose.yaw = yaw;
  result.pose.x = position.x() - (c*centre.x() - s*centre.y());
  result.pose.y = position.y() - (s*centre.x() + c*centre.y());
  result.pose.z = position.z() - centre.z();
  if (!result.pose.finite()) { result.valid = false; return result; }

  // Flat ground fits everywhere, so it must not vouch for a position: the ratio
  // is taken over the points above it.
  int inliers = 0, high = 0, high_inliers = 0;
  double sum = 0;
#pragma omp parallel for reduction(+ : inliers, high, high_inliers, sum) num_threads(config.threads)
  for (int i = 0; i < n; ++i) {
    const Eigen::Vector3d p = result.pose*scan.points[i].getVector3fMap().cast<double>();
    double ground = 0;
    const bool above = !map.ground(p.x(), p.y(), ground) || p.z() > ground + config.structure_height;
    high += above;
    double distance = 0;
    const int id = map.nearest(p, 2.0*config.inlier_distance, &distance);
    if (id < 0) continue;
    const Eigen::Vector3d normal = map.normal(id);
    const double e = normal.isZero() ? distance : std::fabs(normal.dot(p - map.point(id)));
    if (e > config.inlier_distance) continue;
    ++inliers;
    high_inliers += above;
    sum += e*e;
  }
  result.structure = high;
  result.inlier_ratio = high >= config.min_structure ? static_cast<double>(high_inliers)/high
                                                     : static_cast<double>(inliers)/n;
  result.rms = inliers ? std::sqrt(sum/inliers) : 0.0;
  return result;
}

struct SearchConfig {
  double range = 3.0;               // m around the guess
  double range_step = 1.0;
  double yaw_range = 0.35;          // rad around the guess, M_PI: all headings
  double yaw_step = 0.09;
  double base_height = 0.30;        // m, base_link above the ground
  int refine = 8;                   // candidates handed to the ICP
};

struct SearchResult {
  bool found = false;
  MatchResult match;
  double runner_up = 0;             // inlier ratio of the best clearly different pose
};

// Finds the robot around a rough pose of base_link in the map. base is the
// position of base_link in the odom frame, base_yaw its heading there.
inline SearchResult search(const Map& map, const Cloud& scan, const Eigen::Vector3d& centre,
                           const Eigen::Vector3d& base, double base_yaw,
                           double guess_x, double guess_y, double guess_yaw,
                           const SearchConfig& config, const MatchConfig& match_config) {
  SearchResult result;
  if (static_cast<int>(scan.size()) < match_config.min_points || map.size() == 0) return result;

  // Coarse: every n-th point above the ground, walls tell positions apart.
  std::vector<Eigen::Vector3d> high, probe;
  for (const auto& p : scan.points)
    if (p.z > base.z() - config.base_height + 0.5) high.push_back(p.getVector3fMap().cast<double>());
  const size_t stride = std::max<size_t>(1, high.size()/400);
  for (size_t i = 0; i < high.size(); i += stride) probe.push_back(high[i]);
  if (probe.size() < 30) return result;   // nothing but ground around

  std::vector<Pose4> poses;
  const int nr = static_cast<int>(std::ceil(config.range/config.range_step));
  const int ny = static_cast<int>(std::ceil(config.yaw_range/config.yaw_step));
  for (int ix = -nr; ix <= nr; ++ix) {
    for (int iy = -nr; iy <= nr; ++iy) {
      const double x = guess_x + ix*config.range_step, y = guess_y + iy*config.range_step;
      double ground = 0;
      if (std::hypot(x - guess_x, y - guess_y) > config.range + 0.01 || !map.ground(x, y, ground)) continue;
      for (int k = -ny; k <= ny; ++k) {
        Pose4 t;
        t.yaw = wrapAngle(guess_yaw + k*config.yaw_step - base_yaw);
        const double c = std::cos(t.yaw), s = std::sin(t.yaw);
        t.x = x - (c*base.x() - s*base.y());
        t.y = y - (s*base.x() + c*base.y());
        t.z = ground + config.base_height - base.z();
        poses.push_back(t);
      }
    }
  }
  std::vector<std::pair<double, int>> score(poses.size());
  const double reach = 0.75*config.range_step + 0.25;
#pragma omp parallel for schedule(dynamic, 16) num_threads(match_config.threads)
  for (int i = 0; i < static_cast<int>(poses.size()); ++i) {
    double sum = 0;
    for (const auto& p : probe) {
      double d = 0;
      if (map.nearest(poses[i]*p, reach, &d) >= 0) sum += 1.0 - d/reach;
    }
    score[i] = {-sum/probe.size(), i};
  }
  std::sort(score.begin(), score.end());

  // Fine: the best candidates that are not neighbours of each other.
  std::vector<Pose4> chosen;
  std::vector<MatchResult> matches;
  const auto apart = [&](const Pose4& a, const Pose4& b, double distance, double angle) {
    const Eigen::Vector3d d = a*centre - b*centre;
    return d.head<2>().norm() > distance || std::fabs(wrapAngle(a.yaw - b.yaw)) > angle;
  };
  MatchConfig wide = match_config;
  wide.max_distance = std::max(match_config.max_distance, 1.5*config.range_step);
  wide.max_iterations = 2*match_config.max_iterations;
  for (const auto& s : score) {
    if (static_cast<int>(chosen.size()) >= config.refine) break;
    const Pose4& candidate = poses[s.second];
    if (std::any_of(chosen.begin(), chosen.end(), [&](const Pose4& p) {
          return !apart(p, candidate, 1.1*config.range_step, 1.1*config.yaw_step); })) continue;
    chosen.push_back(candidate);
    const MatchResult m = match(map, scan, centre, candidate, wide);
    if (m.valid) matches.push_back(m);
  }
  for (const MatchResult& m : matches)
    if (!result.found || m.inlier_ratio > result.match.inlier_ratio) { result.match = m; result.found = true; }
  for (const MatchResult& m : matches)
    if (apart(m.pose, result.match.pose, 1.0, 0.17)) result.runner_up = std::max(result.runner_up, m.inlier_ratio);
  return result;
}

}  // namespace lidar_localization
