#include <map_localization/scan_match.h>

#include <algorithm>

namespace map_localization {

MatchResult match(const PriorMap& map, const Points& scan, const PosePrior& prior, const MatchConfig& config) {
  MatchResult r;
  r.pose = prior.pose;
  const int n = static_cast<int>(scan.size());
  if (n < config.min_points || map.size() == 0 || !prior.pose.matrix().allFinite()) return r;

  double lever = 0;   // rotations are scaled to m at the mean distance of the points
  for (const Vector3d& p : scan) lever += p.squaredNorm();
  lever = std::sqrt(lever/n) + 1e-3;
  Vector6d scale; scale << Vector3d::Constant(1.0/lever), Vector3d::Ones();
  const bool has_prior = prior.information.diagonal().maxCoeff() > 0;

  Isometry3d T = prior.pose;
  double limit = std::max(config.max_distance, config.min_distance);
  for (int iteration = 0; iteration <= config.iterations; ++iteration) {
    Matrix6d H = Matrix6d::Zero(), A = Matrix6d::Zero();
    Vector6d g = Vector6d::Zero();
    int used = 0;
#pragma omp parallel num_threads(config.threads)
    {
      Matrix6d h = Matrix6d::Zero(), a = Matrix6d::Zero();
      Vector6d b = Vector6d::Zero();
      int count = 0;
#pragma omp for schedule(static) nowait
      for (int i = 0; i < n; ++i) {
        const Vector3d p = T*scan[i];
        const int id = map.nearest(p, limit);
        if (id < 0 || !map.hasNormal(id)) continue;
        const Vector3d normal = map.normal(id).cast<double>();
        const double e = normal.dot(p - map.point(id).cast<double>());
        const Vector3d local = T.linear().transpose()*normal;
        Vector6d J; J << scan[i].cross(local), local;
        const double w = std::fabs(e) <= config.huber ? 1.0 : config.huber/std::fabs(e);
        h.selfadjointView<Eigen::Lower>().rankUpdate(J, w);
        const Vector6d S = scale.cwiseProduct(J);
        a.selfadjointView<Eigen::Lower>().rankUpdate(S);
        b += w*e*J;
        ++count;
      }
#pragma omp critical
      { H += h; A += a; g += b; used += count; }
    }
    if (used < config.min_points/2) return r;
    H = H.selfadjointView<Eigen::Lower>();
    A = A.selfadjointView<Eigen::Lower>();
    r.H = H; r.g = g; r.used = used;

    // Judged by the geometry alone: far from the solution the robust weights
    // are small, which says nothing about observability.
    const Eigen::SelfAdjointEigenSolver<Matrix6d> eigen(A/n);
    r.weakest = eigen.eigenvalues()(0);
    r.unobservable = 0;
    while (r.unobservable < 6 && eigen.eigenvalues()(r.unobservable) < config.min_information) ++r.unobservable;
    if (r.converged || iteration == config.iterations) break;

    Vector6d step;
    if (has_prior) {
      // The prior fills the directions that the scan leaves open.
      Vector6d d;
      const Matrix3d dR = prior.pose.linear().transpose()*T.linear();
      const Eigen::AngleAxisd aa(dR);
      d << aa.angle()*aa.axis(), T.linear().transpose()*(T.translation() - prior.pose.translation());
      step = -(H + prior.information).ldlt().solve(g + prior.information*d);
    } else {
      const int known = 6 - r.unobservable;
      if (known == 0) return r;
      const Eigen::MatrixXd V = scale.asDiagonal()*eigen.eigenvectors().rightCols(known);
      step = -V*(V.transpose()*H*V).ldlt().solve(V.transpose()*g);
    }
    if (!step.allFinite()) return r;
    T = retract(T, step);
    const double moved = std::max(step.tail<3>().norm(), lever*step.head<3>().norm());
    if (moved < 0.002 && limit <= config.min_distance) r.converged = true;   // one more pass for H at the solution
    limit = std::max(config.min_distance, 0.7*limit);
  }
  r.pose = T;
  r.valid = true;
  rate(map, scan, config, r);
  return r;
}

void rate(const PriorMap& map, const Points& scan, const MatchConfig& config, MatchResult& r) {
  const int n = static_cast<int>(scan.size());
  int inliers = 0, high = 0, high_inliers = 0;
  double sum = 0;
#pragma omp parallel for reduction(+ : inliers, high, high_inliers, sum) num_threads(config.threads)
  for (int i = 0; i < n; ++i) {
    const Vector3d p = r.pose*scan[i];
    double ground = 0, distance = 0;
    const bool above = !map.ground(p.x(), p.y(), ground) || p.z() > ground + config.structure_height;
    high += above;
    const int id = map.nearest(p, 2*config.inlier_distance, &distance);
    if (id < 0) continue;
    const double e = map.hasNormal(id) ? std::fabs(map.normal(id).cast<double>().dot(p - map.point(id).cast<double>())) : distance;
    if (e > config.inlier_distance) continue;
    ++inliers; high_inliers += above; sum += e*e;
  }
  r.structure = high;
  r.inlier_ratio = high >= config.min_structure ? static_cast<double>(high_inliers)/high : 0.0;
  r.rms = inliers ? std::sqrt(sum/inliers) : 0.0;
}

double penetration(const PriorMap& map, const Points& scan, const Isometry3d& pose, int max_rays) {
  const size_t stride = std::max<size_t>(1, scan.size()/max_rays);
  int rays = 0, through = 0;
  const DistanceGrid& grid = map.fine();
  for (size_t i = 0; i < scan.size(); i += stride) {
    const double range = scan[i].norm();
    if (range < 3.0) continue;
    const Vector3d d = pose.linear()*scan[i]/range, o = pose.translation();
    ++rays;
    double s = 1.5;
    while (s < range - 1.0) {
      const double free = grid.distance(o + s*d);
      if (free < 0.10) {
        const int id = map.nearest(o + s*d, 0.15);
        // Grazing rays along a surface do not count.
        if (id >= 0 && map.hasNormal(id) && std::fabs(map.normal(id).cast<double>().dot(d)) > 0.35) { ++through; break; }
      }
      s += std::max(0.10, 0.8*free);
    }
  }
  return rays ? static_cast<double>(through)/rays : 0.0;
}

}  // namespace map_localization
