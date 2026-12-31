// eval_drive <config.yaml> <map.ply> <cache> <n> <seconds> <seed> <out.csv>
// Synthetic drives over the real map, from an unknown start. LiDAR and IMU as on
// the robot: late IMU stamps, heading of the IMU unrelated to the map, people and
// cars that the map does not know. The scans come from the map itself, so the
// errors are a lower bound of those in the real world.
#include <algorithm>
#include <cstdio>
#include <map>
#include <queue>

#include <map_localization/config_yaml.h>
#include <map_localization/localizer.h>
#include <map_localization/simulator.h>
using namespace map_localization;

namespace {
using Cell = std::pair<int, int>;

// A smooth way between two random places, at least a metre off everything.
Points way(const Points& places, double length, std::mt19937& rng) {
  std::map<Cell, double> free;
  const auto cell = [](const Vector3d& p) { return Cell(static_cast<int>(std::floor(p.x()/0.5)), static_cast<int>(std::floor(p.y()/0.5))); };
  for (const Vector3d& p : places) free[cell(p)] = p.z();
  std::vector<Cell> open;
  const auto wide = [&](const Cell& c) { for (int i = -2; i <= 2; ++i) for (int j = -2; j <= 2; ++j) if (!free.count({c.first + i, c.second + j})) return false; return true; };
  std::map<Cell, bool> ok;
  for (const auto& f : free) if (wide(f.first)) { ok[f.first] = true; open.push_back(f.first); }
  std::vector<Cell> line;
  Cell at = open[rng()%open.size()];
  while (0.5*line.size() < length + 3) {
    const Cell to = open[rng()%open.size()];
    std::map<Cell, Cell> from; std::queue<Cell> q; q.push(to); from[to] = to;
    while (!q.empty() && !from.count(at)) {
      const Cell c = q.front(); q.pop();
      for (int i = -1; i <= 1; ++i) for (int j = -1; j <= 1; ++j) { const Cell n(c.first + i, c.second + j); if (ok.count(n) && !from.count(n)) { from[n] = c; q.push(n); } }
    }
    if (!from.count(at)) { if (line.empty()) at = open[rng()%open.size()]; continue; }
    for (; at != to; at = from[at]) line.push_back(at);
  }
  Points p;
  for (const Cell& c : line) p.emplace_back(0.5*c.first + 0.25, 0.5*c.second + 0.25, free[c]);
  for (int k = 0; k < 12; ++k) { const Points o = p; for (size_t i = 1; i + 1 < p.size(); ++i) p[i] = 0.25*o[i - 1] + 0.5*o[i] + 0.25*o[i + 1]; }
  return p;
}
double quantile(std::vector<double> v, double q) { if (v.empty()) return NAN; std::sort(v.begin(), v.end()); return v[std::min(v.size() - 1, static_cast<size_t>(q*v.size()))]; }
}  // namespace

int main(int argc, char** argv) {
  if (argc < 8) { fprintf(stderr, "usage: eval_drive <config.yaml> <map.ply> <cache> <n> <seconds> <seed> <out.csv>\n"); return 2; }
  MapConfig mc; LocalizerConfig lc; std::string error;
  if (!loadConfig(argv[1], mc, lc, error)) { fprintf(stderr, "%s\n", error.c_str()); return 1; }
  PriorMap map;
  if (!map.load(argv[2], mc, argv[3], error)) { fprintf(stderr, "%s\n", error.c_str()); return 1; }
  lc.match.threads = std::min(lc.match.threads, 3); lc.search.threads = std::min(lc.search.threads, 3);
  double g = 0; map.ground(0, 0, g);
  const Points places = map.standingPlaces({Vector3d(0, 0, g)});
  const double seconds = atof(argv[5]);
  std::mt19937 rng(atoi(argv[6]));
  std::normal_distribution<double> gauss(0, 1); std::uniform_real_distribution<double> u(0, 1);
  FILE* out = fopen(argv[7], "w");
  if (!out) { fprintf(stderr, "cannot write %s\n", argv[7]); return 1; }
  fprintf(out, "drive,t,state,usable,x,y,yaw_deg,error_xy,error_z,error_yaw_deg,sigma_xy,inlier,unobservable,ms,message\n");
  std::vector<double> all_xy, all_yaw, all_ms; int wrong = 0, scans = 0, tracking = 0, first_found = 0, lost = 0;
  for (int k = 0; k < atoi(argv[4]); ++k) {
    const double top = 0.5 + 0.8*u(rng);                      // m/s
    const Points line = way(places, top*seconds, rng);
    std::vector<double> s(1, 0.0);
    for (size_t i = 1; i < line.size(); ++i) s.push_back(s.back() + (line[i] - line[i - 1]).head<2>().norm());
    const auto at = [&](double d) {
      const size_t i = std::min(line.size() - 2, static_cast<size_t>(std::max<long>(0, std::upper_bound(s.begin(), s.end(), d) - s.begin() - 1)));
      return Vector3d(line[i] + (d - s[i])/std::max(1e-6, s[i + 1] - s[i])*(line[i + 1] - line[i]));
    };
    const double period = 14 + 8*u(rng), phase = 2*M_PI*u(rng);  // stands still once per period
    const auto driven = [&](double t) { return 1.0 + 0.5*top*(t - period/(2*M_PI)*(std::sin(2*M_PI*t/period + phase) - std::sin(phase))); };
    const auto base = [&](double t) {
      const double d = driven(t);
      const Vector3d p = at(d), e = at(d + 0.6) - at(d - 0.6);
      Isometry3d T = yawPose(p.x(), p.y(), p.z() + lc.base_height, std::atan2(e.y(), e.x()));
      T.linear() = T.linear()*expSO3(Vector3d(radians(0.8)*std::sin(1.7*t), radians(0.8)*std::sin(2.3*t + 1), 0));   // sways
      return T;
    };
    std::vector<Box> still; struct Person { Vector3d from, step; }; std::vector<Person> people;
    for (int i = 0; i < 10; ++i) {
      const Vector3d c = at(driven(seconds*u(rng))) + Vector3d(8*(u(rng) - 0.5), 8*(u(rng) - 0.5), 0);
      if (i < 5) still.push_back({c + Vector3d(0, 0, 0.8), Vector3d(2.2, 0.9, 0.8), 2*M_PI*u(rng)});
      else people.push_back({c + Vector3d(0, 0, 0.9), Vector3d(gauss(rng), gauss(rng), 0)});
    }
    // Nobody stands inside of the robot.
    const Matrix3d device = expSO3(Vector3d(radians(0.3)*gauss(rng), radians(0.3)*gauss(rng), 0));   // tilt of the IMU on the robot
    const double heading = 2*M_PI*u(rng), drift = radians(0.01)*gauss(rng);
    Localizer loc(map, lc);
    double ti = 0, found = -1; std::vector<double> xy, yaw;
    for (double t = 0.3; t < seconds; t += 0.1) {
      for (; ti < t + 0.13; ti += 0.0398) {
        ImuSample m; m.t = ti + 0.07*u(rng);
        m.q = Quaterniond(Eigen::AngleAxisd(heading + drift*ti, Vector3d::UnitZ()).toRotationMatrix()*base(ti).linear()*device*expSO3(radians(0.05)*Vector3d(gauss(rng), gauss(rng), gauss(rng))));
        loc.imu(m);
      }
      const Vector3d here = base(t).translation();
      std::vector<Box> boxes;
      for (const Box& b : still) if ((b.centre - here).head<2>().norm() > 3.0) boxes.push_back(b);
      for (const Person& p : people) { const Vector3d c = p.from + std::sin(0.3*t)*3*p.step; if ((c - here).head<2>().norm() > 1.5) boxes.push_back({c, Vector3d(0.25, 0.25, 0.9), 0}); }
      const Scan scan = simulateScan(map, [&](double dt) { return base(t + dt)*lc.base_to_lidar; }, boxes, SimConfig(), rng);
      const Estimate e = loc.scan(t, scan);
      const Isometry3d truth = base(t);
      const double exy = (e.pose.translation() - truth.translation()).head<2>().norm(), eyaw = degrees(std::fabs(wrapAngle(yawOf(e.pose.linear()) - yawOf(truth.linear()))));
      ++scans; tracking += e.state == State::TRACKING; lost += e.state == State::LOST; all_ms.push_back(e.compute_ms);
      if (e.usable) { if (found < 0) found = t; xy.push_back(exy); yaw.push_back(eyaw); if (exy > 0.5 || eyaw > 5) ++wrong; }
      fprintf(out, "%d,%.2f,%s,%d,%.3f,%.3f,%.2f,%.4f,%.4f,%.3f,%.4f,%.3f,%d,%.1f,%s\n", k, t, stateName(e.state), e.usable, truth.translation().x(), truth.translation().y(), degrees(yawOf(truth.linear())),
              e.usable ? exy : NAN, e.usable ? std::fabs(e.pose.translation().z() - truth.translation().z()) : NAN, e.usable ? eyaw : NAN, std::sqrt(e.covariance(3, 3) + e.covariance(4, 4)),
              e.match.inlier_ratio, e.match.unobservable, e.compute_ms, e.message.c_str());
    }
    fflush(out);
    printf("drive %d: %.0f m, found after %.1f s, xy median %.3f p95 %.3f max %.3f m, yaw p95 %.2f deg\n", k, driven(seconds) - driven(0), found, quantile(xy, 0.5), quantile(xy, 0.95), quantile(xy, 1), quantile(yaw, 0.95));
    fflush(stdout);
    first_found += found >= 0;
    all_xy.insert(all_xy.end(), xy.begin(), xy.end()); all_yaw.insert(all_yaw.end(), yaw.begin(), yaw.end());
  }
  fclose(out);
  printf("ALL %s: found %d of %s, %d scans, TRACKING %d, lost %d times, usable but wrong %d; xy median %.3f p95 %.3f max %.3f m; yaw p95 %.2f max %.2f deg; %.0f ms median %.0f ms p95\n",
         lc.use_wheels ? "with wheels" : "LiDAR+IMU", first_found, argv[4], scans, tracking, lost, wrong, quantile(all_xy, 0.5), quantile(all_xy, 0.95), quantile(all_xy, 1), quantile(all_yaw, 0.95), quantile(all_yaw, 1),
         quantile(all_ms, 0.5), quantile(all_ms, 0.95));
  return 0;
}
