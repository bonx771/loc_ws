#include <map_localization/motion.h>

#include <algorithm>

namespace map_localization {
namespace {

template <typename S>
void insert(std::deque<S>& d, const S& s, double keep) {
  if (!d.empty() && s.t <= d.back().t) {
    if (d.back().t - s.t < 1.0) return;   // out of order
    d.clear();                             // the clock went back: a bag has started again
  }
  d.push_back(s);
  while (d.size() > 2 && d.front().t < s.t - keep) d.pop_front();
}

// Neighbours of t and the fraction between them, false: none near.
template <typename S>
bool bracket(const std::deque<S>& d, double t, double gap, const S*& a, const S*& b, double& f) {
  if (d.empty()) return false;
  const auto up = std::lower_bound(d.begin(), d.end(), t, [](const S& s, double v) { return s.t < v; });
  if (up == d.begin()) { a = b = &d.front(); f = 0; return d.front().t - t <= gap; }
  if (up == d.end()) { a = b = &d.back(); f = 0; return t - d.back().t <= gap; }
  a = &*(up - 1); b = &*up;
  f = (t - a->t)/(b->t - a->t);
  return b->t - a->t <= 2*gap || t - a->t <= gap || b->t - t <= gap;
}

}  // namespace

void Motion::add(const ImuSample& s) {
  if (std::isfinite(s.t) && s.q.coeffs().allFinite() && std::fabs(s.q.norm() - 1) < 0.1 && s.gyro.allFinite() && s.acc.allFinite()) {
    ImuSample n = s; n.q.normalize(); insert(imu_, n, config_.keep);
  }
}
void Motion::add(const WheelSample& s) {
  if (std::isfinite(s.t + s.vx + s.vy + s.wz) && std::hypot(s.vx, s.vy) < config_.max_speed) insert(wheels_, s, config_.keep);
}

bool Motion::orientation(double t, Quaterniond& q) const {
  const ImuSample *a = nullptr, *b = nullptr; double f = 0;
  const bool near = bracket(imu_, t, config_.max_gap, a, b, f);
  if (!a) return false;
  q = a->q.slerp(f, b->q);
  // Past the last sample the turn goes on. Taken from the orientations: the gyro
  // field of the driver of this robot is not decoded correctly.
  if (a == b && t > a->t && near && imu_.size() > 1) {
    const ImuSample& o = imu_[imu_.size() - 2];
    const Eigen::AngleAxisd turn(o.q.conjugate()*a->q);
    if (a->t - o.t < config_.max_gap) q = q*Quaterniond(Eigen::AngleAxisd(turn.angle()*(t - a->t)/(a->t - o.t), turn.axis()));
  }
  return near;
}

bool Motion::velocity(double t, WheelSample& v) const {
  const WheelSample *a = nullptr, *b = nullptr; double f = 0;
  const bool near = bracket(wheels_, t, config_.max_gap, a, b, f);
  if (!a) return false;
  v.t = t; v.vx = a->vx + f*(b->vx - a->vx); v.vy = a->vy + f*(b->vy - a->vy); v.wz = a->wz + f*(b->wz - a->wz);
  return near;
}

Motion::Relative Motion::relative(double t0, double t1, const Twist& guess) const {
  Relative r;
  const double sign = t1 >= t0 ? 1 : -1, span = std::fabs(t1 - t0);
  const int n = std::max(1, static_cast<int>(std::ceil(span/0.02)));
  Quaterniond q0 = Quaterniond::Identity(), q = q0;
  r.imu = config_.use_imu && orientation(t0, q0);
  r.wheels = config_.use_wheels;
  Matrix3d R = Matrix3d::Identity();
  Vector3d p = Vector3d::Zero();
  const double h = span/n;
  for (int i = 0; i < n; ++i) {
    const double middle = t0 + sign*(i + 0.5)*h, end = t0 + sign*(i + 1)*h;
    WheelSample w;
    Vector3d v = guess.v;
    const bool rolling = config_.use_wheels && velocity(middle, w);
    if (rolling) v = Vector3d(w.vx, w.vy, 0); else r.wheels = false;
    Matrix3d half = R, next = R;
    if (r.imu) {
      if (orientation(middle, q)) half = (q0.conjugate()*q).toRotationMatrix(); else r.imu = false;
      if (orientation(end, q)) next = (q0.conjugate()*q).toRotationMatrix(); else r.imu = false;
    }
    if (!r.imu) {   // the wheels of a skid steered robot give a poor heading, still better than none
      const Vector3d turn = rolling ? Vector3d(0, 0, w.wz) : guess.w;
      half = R*expSO3(turn*sign*h/2); next = R*expSO3(turn*sign*h);
    }
    p += half*v*sign*h;
    r.distance += v.norm()*h;
    R = next;
  }
  r.T.linear() = R; r.T.translation() = p;
  return r;
}

Points deskew(const Motion& motion, double t, const Scan& scan, const Isometry3d& base_to_lidar, double min_range, double max_range, const Twist& guess) {
  const double step = 0.002;
  float last = 0;
  for (const ScanPoint& p : scan) last = std::max(last, p.t);
  const int bins = std::min(200, static_cast<int>(last/step) + 1);
  std::vector<Isometry3d> at(bins);
  for (int i = 0; i < bins; ++i) at[i] = motion.relative(t, t + (i + 0.5)*step, guess).T*base_to_lidar;
  Points out;
  out.reserve(scan.size());
  for (const ScanPoint& p : scan) {
    const double range = p.p.norm();
    if (!(range > min_range) || range > max_range || !(p.t >= 0)) continue;
    out.push_back(at[std::min(bins - 1, static_cast<int>(p.t/step))]*p.p.cast<double>());
  }
  return out;
}

}  // namespace map_localization
