#include <map_localization/localizer.h>

#include <algorithm>
#include <chrono>
#include <cstdio>

namespace map_localization {
namespace {

std::string text(const char* format, double a, double b = 0) { char t[160]; snprintf(t, sizeof(t), format, a, b); return t; }

MotionConfig motionOf(const LocalizerConfig& c) { MotionConfig m; m.use_wheels = c.use_wheels; return m; }

// Heading taken off: the frame that gravity alone defines.
Matrix3d levelled(const Quaterniond& q) {
  const Matrix3d R = q.toRotationMatrix();
  return Eigen::AngleAxisd(-yawOf(R), Vector3d::UnitZ()).toRotationMatrix()*R;
}

}  // namespace

const char* stateName(State s) {
  static const char* const names[] = {"INITIALIZING", "TRACKING", "DEGRADED", "LOST"};
  return names[static_cast<int>(s)];
}

Localizer::Localizer(const PriorMap& map, const LocalizerConfig& config)
    : map_(map), config_(config), motion_(motionOf(config)), imu_clock_(config.imu_period), window_(config.window) {
  double g = 0;
  config_.search.sensor_height = config.base_height + config.base_to_lidar.translation().z();
  places_ = map.standingPlaces({Vector3d(0, 0, map.ground(0, 0, g) ? g : 0)});
}
Localizer::~Localizer() = default;

void Localizer::imu(ImuSample s) {
  s.t = imu_clock_(s.t) - config_.imu_delay;
  const Matrix3d R = config_.imu_mount;
  s.q = Quaterniond(s.q.toRotationMatrix()*R.transpose());
  s.gyro = R*s.gyro; s.acc = R*s.acc;
  motion_.add(s);
}
void Localizer::wheels(WheelSample s) { if (!config_.use_wheels) return; s.t -= config_.wheel_delay; motion_.add(s); }
bool Localizer::ready(double end) const { return motion_.lastImu() >= end && (!config_.use_wheels || motion_.lastWheel() >= end); }

void Localizer::lose(const std::string& why) {
  state_ = State::LOST; message_ = why; tracking_ = false; confirmed_ = 0;
  recent_.clear(); gathered_.clear(); has_guess_ = false; odometry_.reset();
}

void Localizer::restart(const std::string& why, const Isometry3d* guess) {
  lose(why);
  state_ = State::INITIALIZING;
  if (guess) { has_guess_ = true; guess_ = *guess; }
  if (job_) { job_->result.wait(); job_.reset(); }
}

Isometry3d Localizer::extrapolate(double t) const {
  return window_.pose()*motion_.relative(window_.lastTime(), t, window_.twist()).T;
}

Estimate Localizer::scan(double t, const Scan& raw) {
  const auto begin = std::chrono::steady_clock::now();
  Estimate e;
  e.t = t;
  Points points = voxelFilter(deskew(motion_, t, raw, config_.base_to_lidar, config_.min_range, config_.max_range,
                                     tracking_ ? window_.twist() : odometry_.twist()), config_.scan_voxel);
  if (static_cast<int>(points.size()) > config_.max_points) {
    Points fewer;
    const double stride = static_cast<double>(points.size())/config_.max_points;
    for (int i = 0; i < config_.max_points; ++i) fewer.push_back(points[static_cast<size_t>(i*stride)]);
    points.swap(fewer);
  }
  if (tracking_ && t <= window_.lastTime()) restart("the clock went back");
  if (state_ == State::LOST) { state_ = State::INITIALIZING; }
  if (tracking_) track(t, points, e); else initialize(t, points, e);
  e.state = state_; e.message = message_;
  e.usable = state_ == State::TRACKING || state_ == State::DEGRADED;
  e.blind_distance = blind_distance_;
  if (tracking_) { e.pose = window_.pose(); e.covariance = window_.covariance(); }
  e.compute_ms = 1e3*std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count();
  return e;
}

void Localizer::initialize(double t, const Points& points, Estimate& e) {
  // Where the robot goes meanwhile. After a break the scans gathered do not fit together.
  if (!odometry_.add(t, points, motion_, config_.match.threads)) gathered_.clear();
  search(t, points, e);
}

void Localizer::search(double t, const Points& points, Estimate& e) {
  if (job_) {
    if (config_.background && job_->result.wait_for(std::chrono::seconds(0)) != std::future_status::ready) return;
    const SearchResult r = job_->result.get();
    const Isometry3d from = job_->pose, level_to_base = job_->level_to_base;
    const bool broken = job_->breaks != odometry_.breaks();
    job_.reset();
    e.searched = true; e.search = r;
    if (!r.accepted) { message_ = r.reason; gathered_.clear(); return; }
    if (broken) { message_ = "place found, but the way driven during the search is unknown"; gathered_.clear(); return; }
    // The robot may have moved while the search ran.
    const Isometry3d moved = from.inverse()*odometry_.pose(), now = r.best().pose*level_to_base*moved;
    window_.reset(t, now, now.linear()*odometry_.twist().v, 0.10 + 0.05*moved.translation().norm(), radians(0.5));
    tracking_ = true; confirmed_ = confirm_tries_ = confirm_doubts_ = 0; contradictions_ = 0; blind_distance_ = blind_time_ = 0;
    message_ = text("place found with %.0f%%, confirming", 100*r.best().inlier_ratio);
    track(t + 1e-6, points, e);
    return;
  }

  // Scans of a moving robot are put together by odometry: they see more.
  if (!gathered_.empty() && t < gathered_.back().t) gathered_.clear();
  if (gathered_.empty() || t - gathered_.back().t > config_.gather_time/config_.gather_scans) gathered_.push_back({t, points, odometry_.pose()});
  while (t - gathered_.front().t > 2*config_.gather_time) gathered_.pop_front();
  if (gathered_.back().t - gathered_.front().t < 0.7*config_.gather_time) return;
  Quaterniond q;
  if (!motion_.orientation(t, q)) { message_ = "no IMU: gravity is unknown"; return; }
  const Matrix3d level = levelled(q);
  Points all;
  for (const Gathered& g : gathered_) {
    const Isometry3d T = odometry_.pose().inverse()*g.pose;
    for (const Vector3d& p : g.points) all.push_back(level*(T*p - config_.base_to_lidar.translation()));
  }
  all = voxelFilter(all, config_.scan_voxel);
  SearchConfig c = config_.search;
  if (config_.absolute_heading) { c.heading = yawOf(q.toRotationMatrix()) + config_.heading_offset; c.heading_tolerance = config_.heading_tolerance; }
  Points places = places_;
  if (has_guess_) {
    places.clear();
    for (const Vector3d& p : places_) if ((p - guess_.translation()).head<2>().norm() < 5.0) places.push_back(p);
    c.heading = yawOf(guess_.linear()); c.heading_tolerance = radians(45);
  }
  // level <- base: base_link seen from the LiDAR, gravity aligned.
  Isometry3d level_to_base = Isometry3d::Identity();
  level_to_base.linear() = level;
  level_to_base.translation() = -level*config_.base_to_lidar.translation();
  job_.reset(new Job);
  job_->pose = odometry_.pose(); job_->breaks = odometry_.breaks(); job_->level_to_base = level_to_base;
  const PriorMap* map = &map_;
  job_->result = std::async(config_.background ? std::launch::async : std::launch::deferred,
                            [map, places, all, c] { return map_localization::search(*map, places, all, c); });
  message_ = "searching the map";
  if (!config_.background) search(t, points, e);
}

std::string Localizer::judge(const MatchResult& m, const Isometry3d& predicted, double distance, double dt) const {
  if (!m.valid) return "too few points on the map";
  if (m.inlier_ratio < config_.min_inlier_ratio) return text("only %.0f%% of the structures seen are on the map", 100*m.inlier_ratio);
  if (m.rms > config_.max_rms) return text("the match is %.2f m rms off", m.rms);
  if (!m.converged) return "the match did not converge";
  const Isometry3d d = predicted.inverse()*m.pose;
  const double shift = d.translation().norm(), turn = Eigen::AngleAxisd(d.linear()).angle();
  const double open = blind_distance_ + distance;   // what odometry may have drifted by
  if (shift > config_.max_correction + 0.10*open || turn > config_.max_turn + 0.01*open + 0.05*dt)
    return text("implausible correction of %.2f m, %.1f deg", shift, degrees(turn));
  return "";
}

// How the robot has moved since the newest key, from the scans alone.
void Localizer::alignWithScans(double t, const Points& points, Window::Frame& f) const {
  if (recent_.empty() || !window_.contains(recent_.number())) return;
  const double dt = t - window_.lastTime();
  const Isometry3d key = window_.pose(recent_.number());
  const Alignment a = recent_.align(points, key.inverse()*f.guess, 0.3 + (f.motion.wheels ? 0 : 1.0*dt*dt), radians(3), config_.scan_points, config_.match.threads);
  if (a.ok) { f.against = recent_.number(); f.scan_relative = a.T; f.scan_information = a.information; }
}

void Localizer::track(double t, const Points& points, Estimate& e) {
  const double from = window_.lastTime(), dt = t - from;
  const Isometry3d base = window_.pose();
  const Twist twist = window_.twist();
  Window::Frame f;
  f.t = t;
  f.motion = motion_.relative(from, t, twist);
  f.guess = base*f.motion.T;
  // Without wheels the scans before say how far the robot went.
  const bool scan_first = config_.use_scan_scan && !f.motion.wheels;
  if (scan_first) {
    alignWithScans(t, points, f);
    if (f.against >= 0) f.guess = window_.pose(f.against)*f.scan_relative;
  }
  // Without wheels a pose that shakes by a centimetre is not a way driven.
  const double distance = f.motion.wheels ? f.motion.distance : window_.speed()*dt;
  const double unsteady = f.motion.wheels || f.against >= 0 ? 0 : 1.0*dt*dt;
  if (config_.window.imu == ImuMode::kPreintegration) {
    const auto sample = [&](double at, ImuSample& s) {   // linear in between
      const auto& d = motion_.imu();
      const auto up = std::lower_bound(d.begin(), d.end(), at, [](const ImuSample& a, double b) { return a.t < b; });
      if (d.empty()) return false;
      if (up == d.begin()) s = d.front(); else if (up == d.end()) s = d.back(); else {
        const ImuSample &a = *(up - 1), &b = *up; const double w = (at - a.t)/(b.t - a.t);
        s = a; s.gyro += w*(b.gyro - a.gyro); s.acc += w*(b.acc - a.acc);
      }
      const bool near = std::fabs(s.t - at) < 0.25; s.t = at; return near;
    };
    ImuSample a, b;
    if (sample(from, a) && sample(t, b)) {
      f.imu.push_back(a);
      for (const ImuSample& s : motion_.imu()) if (s.t > from + 1e-4 && s.t < t - 1e-4) f.imu.push_back(s);
      f.imu.push_back(b);
    }
  }
  Quaterniond q;
  if (motion_.orientation(t, q)) { f.has_tilt = true; f.tilt = q; }

  // Scan to map, starting from the predicted pose and held by it where the scan says nothing.
  const double per_point = config_.map_points/std::max<size_t>(points.size(), 1)/(config_.map_sigma*config_.map_sigma);
  PosePrior prior;
  prior.pose = f.guess;
  const double st = 0.03 + 0.05*distance + 0.05*blind_distance_ + unsteady, sr = radians(0.3) + 0.02*Eigen::AngleAxisd(f.motion.T.linear()).angle() + 0.001*blind_distance_;
  prior.information.diagonal() << Vector3d::Constant(1/(sr*sr)/per_point), Vector3d::Constant(1/(st*st)/per_point);
  MatchConfig mc = config_.match;
  mc.max_distance = std::min(1.5, mc.max_distance + 0.05*blind_distance_);
  MatchResult m;
  if (config_.use_map) {
    m = match(map_, points, prior, mc);
    std::string doubt = judge(m, f.guess, distance + 10*unsteady, dt);
    if (!doubt.empty() && f.motion.wheels) {
      // Do the wheels lie? Once more with the speed the robot had.
      const Isometry3d steady = [&] { Isometry3d s = f.motion.T; s.translation() = twist.v*dt; return s; }();
      if ((steady.translation() - f.motion.T.translation()).norm() > 0.15) {
        PosePrior other = prior; other.pose = base*steady;
        const MatchResult again = match(map_, points, other, mc);
        if (judge(again, other.pose, distance, dt).empty()) {
          m = again; doubt.clear();
          f.motion.T = steady; f.motion.wheels = false; f.guess = again.pose;
        }
      }
    }
    e.match = m;
    if (doubt.empty()) {
      // Only what the geometry supports enters the window.
      Vector6d scale; double lever = 0;
      for (const Vector3d& p : points) lever += p.squaredNorm();
      lever = std::sqrt(lever/points.size()) + 1e-3;
      scale << Vector3d::Constant(1/lever), Vector3d::Ones();
      Matrix6d H = scale.asDiagonal()*m.H*scale.asDiagonal();
      Vector6d g = scale.asDiagonal()*m.g;
      const Eigen::SelfAdjointEigenSolver<Matrix6d> eigen(H/points.size());
      Matrix6d P = Matrix6d::Zero();
      for (int k = 0; k < 6; ++k) if (eigen.eigenvalues()(k) >= 0.5*mc.min_information) P += eigen.eigenvectors().col(k)*eigen.eigenvectors().col(k).transpose();
      H = P*H*P; g = P*g;
      const Vector6d back = scale.cwiseInverse();
      f.has_map = true;
      f.map.at = m.pose;
      f.map.H = per_point*(back.asDiagonal()*H*back.asDiagonal());
      f.map.g = per_point*(back.asDiagonal()*g);
      f.guess = m.pose;
      message_.clear();
    } else {
      message_ = doubt;
    }
    const bool complete = doubt.empty() && !m.unobservable;
    if (complete) { blind_distance_ = blind_time_ = 0; } else {
      blind_distance_ += distance; if (distance > 0.05*dt) blind_time_ += dt;
      if (doubt.empty()) message_ = std::to_string(m.unobservable) + " direction(s) without structure, odometry fills in";
    }
    contradictions_ = m.valid && m.structure >= mc.min_structure && m.inlier_ratio < config_.contradiction_ratio ? contradictions_ + 1 : 0;
    if (confirmed_ < config_.confirm) {
      // An open direction proves nothing, a scan that does not fit speaks against the place.
      ++confirm_tries_; confirmed_ += complete; confirm_doubts_ += !doubt.empty();
      if (confirm_doubts_ >= 3 || confirm_tries_ >= 6*config_.confirm) { lose("the place found was not confirmed: " + message_); return; }
      if (confirmed_ == config_.confirm) state_ = State::TRACKING;
    } else {
      state_ = complete ? State::TRACKING : State::DEGRADED;
    }
  } else {
    blind_distance_ += distance; confirmed_ = config_.confirm; state_ = State::DEGRADED;
  }

  if (config_.use_scan_scan && !scan_first) alignWithScans(t, points, f);
  const int number = window_.add(f);
  if (config_.use_scan_scan && recent_.due(t, window_.pose(), 0.5*config_.window.lag)) recent_.add(number, t, window_.pose(), points, config_.match.threads);

  if (contradictions_ >= config_.lost_after) lose("the scans contradict the map: " + message_);
  else if (blind_distance_ > config_.blind_distance) lose(text("no reliable match for %.0f m", blind_distance_));
  else if (blind_time_ > config_.blind_time) lose(text("no reliable match for %.0f s of driving", blind_time_));
}

}  // namespace map_localization
