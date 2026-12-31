#include <map_localization/global_search.h>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdio>

namespace map_localization {
namespace {

struct Pose { float x, y, z, yaw, score; };

// 1 on the map, falling to 0 at the distance fade.
std::array<uint8_t, 256> worth(const DistanceGrid& g, double fade) {
  std::array<uint8_t, 256> w;
  for (int i = 0; i < 256; ++i) w[i] = static_cast<uint8_t>(255*std::max(0.0, 1 - i*g.reach/255.0/fade));
  return w;
}

double score(const DistanceGrid& g, const std::array<uint8_t, 256>& worth, const std::vector<Vector3f>& probes, float x, float y, float z, float c, float s) {
  const float inverse = static_cast<float>(1.0/g.cell);
  const float ox = (x - static_cast<float>(g.origin.x()))*inverse, oy = (y - static_cast<float>(g.origin.y()))*inverse,
              oz = (z - static_cast<float>(g.origin.z()))*inverse;
  c *= inverse; s *= inverse;
  uint32_t sum = 0;
  for (const Vector3f& p : probes) {
    const int ix = static_cast<int>(ox + c*p.x() - s*p.y()), iy = static_cast<int>(oy + s*p.x() + c*p.y()),
              iz = static_cast<int>(oz + inverse*p.z());
    sum += g.inside(ix, iy, iz) ? worth[g.value[g.index(ix, iy, iz)]] : 0u;
  }
  return sum/(255.0*probes.size());
}

std::string text(const char* format, double a, double b = 0) { char t[160]; snprintf(t, sizeof(t), format, a, b); return t; }

}  // namespace

SearchResult search(const PriorMap& map, const Points& places, const Points& scan, const SearchConfig& config) {
  SearchResult r;
  const auto begin = std::chrono::steady_clock::now();
  const auto finish = [&](const std::string& why) {
    r.reason = why; r.accepted = why.empty();
    r.seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count();
    return r;
  };
  if (places.empty()) return finish("the map has no place to stand on");

  // Walls and poles tell places apart, the ground does not.
  Points high;
  for (const Vector3d& p : scan)
    if (p.z() > -config.sensor_height + 0.6 && p.norm() > 1.5 && p.norm() < config.probe_range) high.push_back(p);
  const Points even = voxelFilter(high, 0.6);   // near surfaces must not outweigh the rest
  if (static_cast<int>(even.size()) < 40) return finish("too little structure around the robot");
  std::vector<Vector3f> probes;
  const double stride = std::max(1.0, static_cast<double>(even.size())/config.probes);
  for (double i = 0; i < even.size(); i += stride) probes.push_back(even[static_cast<size_t>(i)].cast<float>());

  const std::array<uint8_t, 256> far = worth(map.coarse(), 1.25), near = worth(map.fine(), 0.75);

  // 1. All places, all headings.
  const int yaws = static_cast<int>(std::lround(2*M_PI/config.yaw_step));
  std::vector<Pose> poses;
#pragma omp parallel num_threads(config.threads)
  {
    std::vector<Pose> mine;
#pragma omp for schedule(dynamic, 1) nowait
    for (int k = 0; k < yaws; ++k) {
      const float yaw = static_cast<float>(2*M_PI*k/yaws);
      if (config.heading_tolerance >= 0 && std::fabs(wrapAngle(yaw - config.heading)) > config.heading_tolerance + config.yaw_step) continue;
      const float c = std::cos(yaw), s = std::sin(yaw);
      for (const Vector3d& p : places) {
        Pose q{static_cast<float>(p.x()), static_cast<float>(p.y()), static_cast<float>(p.z() + config.sensor_height), yaw, 0};
        q.score = static_cast<float>(score(map.coarse(), far, probes, q.x, q.y, q.z, c, s));
        mine.push_back(q);
      }
    }
#pragma omp critical
    poses.insert(poses.end(), mine.begin(), mine.end());
  }
  const auto better = [](const Pose& a, const Pose& b) {
    return a.score != b.score ? a.score > b.score : a.x != b.x ? a.x < b.x : a.y != b.y ? a.y < b.y : a.yaw < b.yaw;
  };
  const size_t keep = std::min<size_t>(config.keep, poses.size());
  std::partial_sort(poses.begin(), poses.begin() + keep, poses.end(), better);
  poses.resize(keep);

  // 2. Hill climbing on the finer grid.
#pragma omp parallel for schedule(dynamic, 16) num_threads(config.threads)
  for (int i = 0; i < static_cast<int>(poses.size()); ++i) {
    Pose& p = poses[i];
    const auto rated = [&](Pose q) { q.score = static_cast<float>(score(map.fine(), near, probes, q.x, q.y, q.z, std::cos(q.yaw), std::sin(q.yaw))); return q; };
    p = rated(p);
    float d = 0.25f, a = static_cast<float>(config.yaw_step/2), h = 0.15f;
    for (int round = 0; round < 4; ++round) {
      for (int move = 0; move < 6; ++move) {
        Pose best = p;
        for (int axis = 0; axis < 4; ++axis) for (int sign = -1; sign <= 1; sign += 2) {
          Pose q = p;
          (axis == 0 ? q.x : axis == 1 ? q.y : axis == 2 ? q.z : q.yaw) += sign*(axis < 2 ? d : axis == 2 ? h : a);
          q = rated(q);
          if (q.score > best.score) best = q;
        }
        if (!(best.score > p.score)) break;
        p = best;
      }
      d *= 0.5f; a *= 0.5f; h *= 0.5f;
    }
  }
  std::sort(poses.begin(), poses.end(), better);
  const auto different = [&](double x1, double y1, double w1, double x2, double y2, double w2) {
    return std::hypot(x1 - x2, y1 - y2) > config.apart || std::fabs(wrapAngle(w1 - w2)) > config.apart_yaw;
  };
  std::vector<Pose> chosen;
  for (const Pose& p : poses) {
    if (static_cast<int>(chosen.size()) >= config.refine) break;
    if (std::all_of(chosen.begin(), chosen.end(), [&](const Pose& q) { return different(p.x, p.y, p.yaw, q.x, q.y, q.yaw); })) chosen.push_back(p);
  }

  // 3. Alignment with the surfaces of the map.
  const Points thin = voxelFilter(scan, 0.5);
  MatchConfig wide;
  wide.threads = 1; wide.iterations = 40; wide.max_distance = 1.5; wide.min_information = config.min_information;
  std::vector<Candidate> found(chosen.size());
#pragma omp parallel for schedule(dynamic, 1) num_threads(config.threads)
  for (int i = 0; i < static_cast<int>(chosen.size()); ++i) {
    PosePrior start;
    start.pose = yawPose(chosen[i].x, chosen[i].y, chosen[i].z, chosen[i].yaw);
    // Gravity is known to about a degree, the rest is free.
    start.information.diagonal() << 3e4, 3e4, 1e-3, 1e-3, 1e-3, 1e-3;
    Candidate& c = found[i];
    c.coarse = chosen[i].score;
    c.match = match(map, thin, start, wide);
    if (!c.match.valid) continue;
    c.penetration = penetration(map, thin, c.match.pose);
    c.score = c.match.inlier_ratio - c.penetration;
  }
  std::sort(found.begin(), found.end(), [](const Candidate& a, const Candidate& b) { return a.score > b.score; });
  for (const Candidate& c : found) {
    if (!c.match.valid) continue;
    const Vector3d t = c.match.pose.translation();
    const double w = yawOf(c.match.pose.linear());
    if (std::all_of(r.candidates.begin(), r.candidates.end(), [&](const Candidate& o) {
          const Vector3d s = o.match.pose.translation();
          return different(t.x(), t.y(), w, s.x(), s.y(), yawOf(o.match.pose.linear())); })) r.candidates.push_back(c);
  }
  if (r.candidates.empty()) return finish("no pose fits the map, is the robot inside of it?");

  // 4. Refuse rather than guess.
  const Candidate& best = r.candidates.front();
  r.margin = r.candidates.size() > 1 ? best.score - r.candidates[1].score : best.score;
  const MatchResult& m = best.match;
  if (m.structure < config.min_structure) return finish(text("only %.0f points above the ground", m.structure));
  if (m.inlier_ratio < config.min_inlier_ratio) return finish(text("the best place matches only %.0f%%", 100*m.inlier_ratio));
  if (m.rms > config.max_rms) return finish(text("the best place is %.2f m rms off the map", m.rms));
  // Leaves, people in the map and noise let real rays pass at the right place too,
  // up to a quarter of them. What fits better than it must may have more of it.
  const double allowed = config.max_penetration + 0.5*std::max(0.0, best.match.inlier_ratio - config.min_inlier_ratio);
  if (best.penetration > allowed) return finish(text("%.0f%% of the rays pass through walls of the map", 100*best.penetration));
  if (m.unobservable) return finish("the surroundings leave a direction open");
  if (r.margin < config.min_margin) return finish(text("ambiguous: another place fits %.0f%%, the best %.0f%%", 100*r.candidates[1].score, 100*best.score));
  if (config.heading_tolerance >= 0 && std::fabs(wrapAngle(yawOf(m.pose.linear()) - config.heading)) > config.heading_tolerance)
    return finish("the best place contradicts the measured heading");
  return finish("");
}

}  // namespace map_localization
