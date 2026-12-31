#include <map_localization/lidar_odometry.h>

#include <small_gicp/ann/kdtree_omp.hpp>
#include <small_gicp/factors/plane_icp_factor.hpp>
#include <small_gicp/factors/robust_kernel.hpp>
#include <small_gicp/points/point_cloud.hpp>
#include <small_gicp/registration/reduction_omp.hpp>
#include <small_gicp/registration/registration.hpp>
#include <small_gicp/util/normal_estimation_omp.hpp>

namespace map_localization {

struct ScanCloud {
  std::shared_ptr<small_gicp::PointCloud> cloud;
  std::shared_ptr<small_gicp::KdTree<small_gicp::PointCloud>> tree;
};

namespace {
constexpr size_t kIterations = 30, kKeys = 8;
constexpr double kSigma = 0.05;   // m, from a point to the plane of the scans before
std::shared_ptr<ScanCloud> makeCloud(const Points& points, double voxel, int threads) {
  auto c = std::make_shared<ScanCloud>();
  c->cloud = std::make_shared<small_gicp::PointCloud>(voxelFilter(points, voxel));
  if (c->cloud->size() < 50) return c;   // align() refuses it
  c->tree = std::make_shared<small_gicp::KdTree<small_gicp::PointCloud>>(c->cloud, small_gicp::KdTreeBuilderOMP(threads));
  small_gicp::estimate_normals_covariances_omp(*c->cloud, *c->tree, 10, threads);
  return c;
}
}  // namespace

bool LocalMap::due(double t, const Isometry3d& pose, double max_age) const {
  if (keys_.empty()) return true;
  const Isometry3d d = keys_.back().pose.inverse()*pose;
  return d.translation().norm() > 0.4 || Eigen::AngleAxisd(d.linear()).angle() > radians(8) || t - keys_.back().t > max_age;
}

void LocalMap::add(int number, double t, const Isometry3d& pose, const Points& points, int threads) {
  keys_.push_back({number, t, pose, points});
  if (keys_.size() > kKeys) keys_.pop_front();
  Points all;
  for (const Key& k : keys_) { const Isometry3d T = pose.inverse()*k.pose; for (const Vector3d& p : k.points) all.push_back(T*p); }
  cloud_ = makeCloud(all, 0.3, threads);
}

Alignment LocalMap::align(const Points& points, const Isometry3d& from, double max_shift, double max_turn, double independent, int threads) const {
  const Isometry3d start = normalized(from);
  Alignment a;
  a.T = start;
  if (!cloud_ || !cloud_->tree) return a;
  // Point to plane. GICP slides on the same recordings: a single scan gives poor
  // surfaces, and it uses those of both sides.
  const small_gicp::PointCloud source(voxelFilter(points, 0.4));
  const size_t size = source.size();
  small_gicp::Registration<small_gicp::RobustFactor<small_gicp::Huber, small_gicp::PointToPlaneICPFactor>, small_gicp::ParallelReductionOMP> reg;
  reg.point_factor.robust_kernel.c = 0.1;
  reg.reduction.num_threads = threads; reg.rejector.max_dist_sq = 1.0; reg.optimizer.max_iterations = kIterations;
  const auto r = reg.align(*cloud_->cloud, source, *cloud_->tree, start);
  const Isometry3d off = start.inverse()*r.T_target_source;
  // The optimizer also stops when no step makes it better, which it does not call converged.
  // Out of iterations it is still good when nearly everything fits, to 0.1 m rms.
  const bool settled = r.converged || r.iterations + 1 < kIterations || (5*r.num_inliers > 4*size && r.error < 0.5*0.1*0.1*r.num_inliers);
  if (size < 50 || !settled || 2*r.num_inliers < size || !(off.translation().norm() < max_shift) ||
      !(Eigen::AngleAxisd(off.linear()).angle() < max_turn)) return a;
  a.ok = true;
  a.T = normalized(r.T_target_source);
  const Matrix6d H = r.H*(independent/r.num_inliers)/(kSigma*kSigma);
  const double lever = 15.0;
  Vector6d s; s << Vector3d::Constant(1/lever), Vector3d::Ones();
  const Eigen::SelfAdjointEigenSolver<Matrix6d> eigen(Matrix6d(s.asDiagonal()*H*s.asDiagonal()));
  const Vector6d cap = eigen.eigenvalues().cwiseMax(0.0).cwiseMin(1/(0.01*0.01));   // never better than 1 cm
  const Vector6d back = s.cwiseInverse();
  a.information = back.asDiagonal()*(eigen.eigenvectors()*cap.asDiagonal()*eigen.eigenvectors().transpose())*back.asDiagonal();
  return a;
}

void LidarOdometry::reset() { map_.clear(); pose_.setIdentity(); twist_ = Twist(); count_ = 0; ++breaks_; }

bool LidarOdometry::add(double t, const Points& points, const Motion& motion, int threads) {
  const double dt = t - last_;
  if (count_ && !(dt > 0 && dt < 2.5)) reset();
  last_ = t;
  if (!count_++) { map_.add(0, t, pose_, points, threads); return true; }
  const Isometry3d before = pose_;
  // Steady motion first. The first step starts from standing still, whatever the robot does.
  Alignment a;
  for (const Twist& guess : {twist_, Twist()}) {
    const Isometry3d start = map_.pose().inverse()*before*motion.relative(t - dt, t, guess).T;
    a = map_.align(points, start, 0.2 + 2.0*dt, radians(3) + 0.3*dt, 100, threads);
    if (a.ok) break;
  }
  if (!a.ok) { reset(); ++count_; map_.add(0, t, pose_, points, threads); return false; }
  pose_ = normalized(map_.pose()*a.T);
  const Isometry3d step = before.inverse()*pose_;
  const Eigen::AngleAxisd turn(step.linear());
  const double w = count_ == 2 ? 1.0 : std::min(1.0, 0.3 + dt);   // the difference of two close poses is mostly noise
  twist_.v += w*(step.linear().transpose()*step.translation()/dt - twist_.v);
  twist_.w += w*(turn.angle()*turn.axis()/dt - twist_.w);
  if (map_.due(t, pose_, 1e9)) map_.add(count_, t, pose_, points, threads);
  return true;
}

}  // namespace map_localization
