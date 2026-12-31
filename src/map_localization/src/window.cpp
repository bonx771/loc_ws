#include <map_localization/window.h>

#include <gtsam/geometry/Pose3.h>
#include <gtsam/inference/Symbol.h>
#include <gtsam/linear/HessianFactor.h>
#include <gtsam/navigation/AttitudeFactor.h>
#include <gtsam/navigation/CombinedImuFactor.h>
#include <gtsam/nonlinear/Marginals.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/PriorFactor.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam_unstable/nonlinear/BatchFixedLagSmoother.h>

namespace map_localization {
namespace {

using gtsam::Key;
using gtsam::symbol_shorthand::B;
using gtsam::symbol_shorthand::V;
using gtsam::symbol_shorthand::X;

gtsam::Pose3 toPose(const Isometry3d& T) { const Isometry3d n = normalized(T); return gtsam::Pose3(gtsam::Rot3(n.linear()), n.translation()); }
Isometry3d fromPose(const gtsam::Pose3& p) {
  Isometry3d T = Isometry3d::Identity();
  T.linear() = p.rotation().matrix(); T.translation() = p.translation();
  return normalized(T);
}

class CostFactor : public gtsam::NonlinearFactor {
 public:
  CostFactor(Key key, const PoseCost& c) : gtsam::NonlinearFactor(gtsam::KeyVector{key}), at_(toPose(c.at)), H_(c.H), g_(c.g) {
    // Constant that keeps the cost positive.
    constant_ = g_.dot((H_ + 1e-6*(1 + H_.trace())*Matrix6d::Identity()).ldlt().solve(g_));
  }
  double error(const gtsam::Values& v) const override {
    const Vector6d d = at_.localCoordinates(v.at<gtsam::Pose3>(keys_[0]));
    return std::max(0.0, 0.5*d.dot(H_*d) + g_.dot(d) + 0.5*constant_);
  }
  size_t dim() const override { return 6; }
  boost::shared_ptr<gtsam::GaussianFactor> linearize(const gtsam::Values& v) const override {
    const Vector6d d = at_.localCoordinates(v.at<gtsam::Pose3>(keys_[0]));
    const Vector6d g = H_*d + g_;
    return boost::make_shared<gtsam::HessianFactor>(keys_[0], gtsam::Matrix(H_), gtsam::Vector(-g), 2*error(v));
  }
  gtsam::NonlinearFactor::shared_ptr clone() const override { return boost::make_shared<CostFactor>(*this); }

 private:
  gtsam::Pose3 at_; Matrix6d H_; Vector6d g_; double constant_;
};

gtsam::SharedNoiseModel robust(const gtsam::SharedNoiseModel& m, double k) {
  return gtsam::noiseModel::Robust::Create(gtsam::noiseModel::mEstimator::Cauchy::Create(k), m);
}

}  // namespace

struct Window::Graph {
  explicit Graph(double lag) {
    gtsam::LevenbergMarquardtParams p;
    p.maxIterations = 8; p.relativeErrorTol = 1e-5; p.absoluteErrorTol = 1e-5;
    smoother.reset(new gtsam::BatchFixedLagSmoother(lag, p));
  }
  std::unique_ptr<gtsam::BatchFixedLagSmoother> smoother;
  gtsam::Values values;
  boost::shared_ptr<gtsam::PreintegrationCombinedParams> params;
};

Window::Window(const WindowConfig& config) : config_(config) {}
Window::~Window() = default;

void Window::reset(double t, const Isometry3d& pose, const Vector3d& velocity, double sigma_position, double sigma_rotation) {
  graph_.reset(new Graph(config_.lag));
  count_ = 0; last_time_ = t; velocity_ = velocity; turn_.setZero(); gyro_bias_.setZero(); speed_ = velocity.norm();
  times_.assign(1, {0, t});
  gtsam::NonlinearFactorGraph g;
  gtsam::Values v;
  gtsam::FixedLagSmoother::KeyTimestampMap times;
  v.insert(X(0), toPose(pose)); times[X(0)] = t;
  Vector6d s; s << Vector3d::Constant(sigma_rotation), Vector3d::Constant(sigma_position);
  g.addPrior(X(0), toPose(pose), gtsam::noiseModel::Diagonal::Sigmas(s));
  if (config_.imu == ImuMode::kPreintegration) {
    v.insert(V(0), gtsam::Vector3(velocity)); times[V(0)] = t;
    v.insert(B(0), gtsam::imuBias::ConstantBias()); times[B(0)] = t;
    g.addPrior(V(0), gtsam::Vector3(velocity), gtsam::noiseModel::Isotropic::Sigma(3, 0.3));
    Vector6d b; b << Vector3d::Constant(0.3), Vector3d::Constant(0.01);
    g.addPrior(B(0), gtsam::imuBias::ConstantBias(), gtsam::noiseModel::Diagonal::Sigmas(b));
    auto p = boost::make_shared<gtsam::PreintegrationCombinedParams>(config_.gravity);
    p->setGyroscopeCovariance(std::pow(config_.gyro_noise, 2)*gtsam::I_3x3);
    p->setAccelerometerCovariance(std::pow(config_.acc_noise, 2)*gtsam::I_3x3);
    p->setIntegrationCovariance(1e-8*gtsam::I_3x3);
    p->setBiasAccCovariance(std::pow(config_.acc_walk, 2)*gtsam::I_3x3);
    p->setBiasOmegaCovariance(std::pow(config_.gyro_walk, 2)*gtsam::I_3x3);
    p->setBodyPSensor(toPose(config_.base_to_imu));
    graph_->params = p;
  }
  graph_->smoother->update(g, v, times);
  graph_->values = graph_->smoother->calculateEstimate();
  count_ = 1;
}

int Window::add(const Frame& f) {
  const int i = count_, j = i - 1;
  const double dt = f.t - last_time_;
  gtsam::NonlinearFactorGraph g;
  gtsam::Values v;
  gtsam::FixedLagSmoother::KeyTimestampMap times;
  v.insert(X(i), toPose(f.guess)); times[X(i)] = f.t;

  // IMU rotation and wheel distance. A measurement that is missing gets a wide
  // sigma instead of none: the window must stay solvable without the map.
  const double turn = Eigen::AngleAxisd(f.motion.T.linear()).angle();
  const double along = f.motion.T.translation().norm();
  const bool rotation = config_.imu == ImuMode::kRotation && f.motion.imu;
  Vector6d s;
  s.head<3>().setConstant(rotation ? config_.rotation_floor + config_.rotation_rate*dt + config_.rotation_timing*turn/std::max(dt, 1e-3)
                                   : radians(0.3) + radians(3)*dt + 0.2*turn);
  if (f.motion.wheels) {
    s(3) = config_.wheel_floor + config_.wheel_scale*along;
    s(4) = s(5) = config_.wheel_floor + config_.wheel_side*along + 0.1*turn;
  } else {
    s.tail<3>().setConstant(0.03 + 1.0*dt*dt);   // steady motion, up to 2 m/s2 off
  }
  g.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(X(j), X(i), toPose(f.motion.T), robust(gtsam::noiseModel::Diagonal::Sigmas(s), 2.0));

  if (config_.imu == ImuMode::kPreintegration) {
    v.insert(V(i), gtsam::Vector3(velocity_)); times[V(i)] = f.t;
    const auto bias = graph_->values.at<gtsam::imuBias::ConstantBias>(B(j));
    v.insert(B(i), bias); times[B(i)] = f.t;
    gtsam::PreintegratedCombinedMeasurements m(graph_->params, bias);
    for (size_t k = 1; k < f.imu.size(); ++k) {
      const double h = f.imu[k].t - f.imu[k - 1].t;
      if (h > 1e-5) m.integrateMeasurement(0.5*(f.imu[k].acc + f.imu[k - 1].acc), 0.5*(f.imu[k].gyro + f.imu[k - 1].gyro), h);
    }
    if (m.deltaTij() > 1e-4) {
      g.emplace_shared<gtsam::CombinedImuFactor>(X(j), V(j), X(i), V(i), B(j), B(i), m);
    } else {
      g.emplace_shared<gtsam::BetweenFactor<gtsam::Vector3>>(V(j), V(i), gtsam::Vector3::Zero(), gtsam::noiseModel::Isotropic::Sigma(3, 0.1 + dt));
      g.emplace_shared<gtsam::BetweenFactor<gtsam::imuBias::ConstantBias>>(B(j), B(i), gtsam::imuBias::ConstantBias(), gtsam::noiseModel::Isotropic::Sigma(6, 1e-3));
    }
  }
  if (f.has_tilt) {
    // Direction of gravity in the body: only roll and pitch, never the heading.
    const gtsam::Unit3 up(-config_.gravity.normalized());
    const gtsam::Unit3 seen(Vector3d(f.tilt.conjugate()*Vector3d::UnitZ()));
    g.emplace_shared<gtsam::Pose3AttitudeFactor>(X(i), up, robust(gtsam::noiseModel::Isotropic::Sigma(2, config_.tilt_sigma), 2.0), seen);
  }
  if (f.has_map) g.push_back(boost::make_shared<CostFactor>(X(i), f.map));
  if (f.against >= 0 && contains(f.against)) {
    const Matrix6d info = f.scan_information + 1e-3*Matrix6d::Identity();
    g.emplace_shared<gtsam::BetweenFactor<gtsam::Pose3>>(X(f.against), X(i), toPose(f.scan_relative),
                                                         robust(gtsam::noiseModel::Gaussian::Information(info), 2.0));
  }

  graph_->smoother->update(g, v, times);
  graph_->values = graph_->smoother->calculateEstimate();
  ++count_;
  if (config_.imu == ImuMode::kPreintegration) {
    velocity_ = graph_->values.at<gtsam::Vector3>(V(i));
    gyro_bias_ = graph_->values.at<gtsam::imuBias::ConstantBias>(B(i)).gyroscope();
  }
  last_time_ = f.t;
  // Differences of poses that are too close in time are mostly noise.
  times_.push_back({i, f.t});
  while (times_.size() > 2 && !contains(times_.front().first)) times_.pop_front();
  const auto since = [&](double span) {
    auto k = times_.rbegin() + 1;
    while (std::next(k) != times_.rend() && f.t - k->second < span) ++k;
    return *k;
  };
  const Isometry3d now = pose(i);
  const auto recent = since(0.15), older = since(1.0);
  if (f.t - recent.second > 1e-3) {
    const Isometry3d then = pose(recent.first);
    const Eigen::AngleAxisd a(Matrix3d(then.linear().transpose()*now.linear()));
    if (config_.imu != ImuMode::kPreintegration) velocity_ = (now.translation() - then.translation())/(f.t - recent.second);
    turn_ = a.angle()*a.axis()/(f.t - recent.second);
    speed_ = (now.translation() - pose(older.first).translation()).norm()/(f.t - older.second);
    if (speed_ < 0.03) speed_ = 0;
  }
  return i;
}

Twist Window::twist() const { Twist t; t.v = pose().linear().transpose()*velocity_; t.w = turn_; return t; }
bool Window::contains(int number) const { return graph_ && number >= 0 && graph_->values.exists(X(number)); }
Isometry3d Window::pose(int number) const { return fromPose(graph_->values.at<gtsam::Pose3>(X(number))); }
Matrix6d Window::covariance() const {
  // The smoother itself does not implement this.
  gtsam::NonlinearFactorGraph g;
  for (const auto& f : graph_->smoother->getFactors()) if (f) g.push_back(f);
  try {
    return gtsam::Marginals(g, graph_->values).marginalCovariance(X(last()));
  } catch (const std::exception&) {   // not positive definite: nothing is known
    return 1e2*Matrix6d::Identity();
  }
}

}  // namespace map_localization
