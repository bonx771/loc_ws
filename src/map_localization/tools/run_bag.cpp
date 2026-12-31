// Runs the localizer over rosbags without a ROS master, as fast as possible.
//
//  run_bag <config.yaml> <map.ply> <cache> <out prefix> <LiDAR topic> <bag>... [--every n [--phase k]] [--from s] [--to s]
//          [--searches n]   only search, at n moments spread over the bags, always from nothing
//
// <out>.tum  t x y z qx qy qz qw  of base_link in the map, usable poses only
// <out>.csv  one line per scan
#include <rosbag/bag.h>
#include <rosbag/view.h>

#include <algorithm>
#include <cstdio>
#include <deque>

#include <map_localization/config_yaml.h>
#include <map_localization/ros_input.h>
using namespace map_localization;

int main(int argc, char** argv) {
  std::vector<std::string> a; int every = 1, phase = 0, searches = 0; double from = 0, to = 1e18;
  for (int i = 1; i < argc; ++i) {
    const std::string s = argv[i];
    if (s == "--every" && i + 1 < argc) every = atoi(argv[++i]); else if (s == "--phase" && i + 1 < argc) phase = atoi(argv[++i]); else if (s == "--from" && i + 1 < argc) from = atof(argv[++i]);
    else if (s == "--to" && i + 1 < argc) to = atof(argv[++i]); else if (s == "--searches" && i + 1 < argc) searches = atoi(argv[++i]); else a.push_back(s);
  }
  if (a.size() < 6) { fprintf(stderr, "usage: run_bag <config.yaml> <map.ply> <cache> <out prefix> <LiDAR topic> <bag>... [--every n [--phase k]] [--from s] [--to s] [--searches n]\n"); return 2; }
  MapConfig mc; LocalizerConfig lc; std::string error;
  if (!loadConfig(a[0], mc, lc, error)) { fprintf(stderr, "%s\n", error.c_str()); return 1; }
  PriorMap map;
  if (!map.load(a[1], mc, a[2], error)) { fprintf(stderr, "%s\n", error.c_str()); return 1; }

  std::vector<std::unique_ptr<rosbag::Bag>> bags;
  rosbag::View view;
  std::vector<std::string> topics = {a[4], "/imu/data_new"};
  if (lc.use_wheels) topics.push_back("/warthog_velocity_controller/odom");
  for (size_t i = 5; i < a.size(); ++i) {
    bags.emplace_back(new rosbag::Bag);
    bags.back()->open(a[i], rosbag::bagmode::Read);
    view.addQuery(*bags.back(), rosbag::TopicQuery(topics));
  }
  const double start = view.getBeginTime().toSec();
  FILE* tum = fopen((a[3] + ".tum").c_str(), "w"); FILE* csv = fopen((a[3] + ".csv").c_str(), "w");
  if (!tum || !csv) { fprintf(stderr, "cannot write %s\n", a[3].c_str()); return 1; }

  std::unique_ptr<Localizer> loc(new Localizer(map, lc));
  int next_search = 0, scans = 0;
  const double span = std::min(to, view.getEndTime().toSec() - start) - from;

  if (searches) fprintf(csv, "t,accepted,x,y,z,yaw_deg,inlier,margin,penetration,rms,structure,weakest,unobservable,seconds,reason\n");
  else fprintf(csv, "t,state,usable,x,y,z,yaw_deg,sigma_xy,sigma_yaw_deg,inlier,rms,structure,unobservable,weakest,blind,ms,message\n");
  std::deque<std::pair<double, std::pair<Scan, double>>> queue;
  int count[4] = {0, 0, 0, 0}; std::vector<double> ms;
  const auto process = [&](double t, const Scan& scan) {
    if (searches) {   // a fresh localizer for every try
      if (t - start < from + (next_search + 0.5)*span/searches) return;
    }
    const Estimate e = loc->scan(t, scan);
    if (searches) {
      if (!e.searched) return;
      const SearchResult& r = e.search;
      const Isometry3d q = r.candidates.empty() ? Isometry3d::Identity() : r.best().pose;
      const MatchResult m = r.candidates.empty() ? MatchResult() : r.best();
      fprintf(csv, "%.3f,%d,%.3f,%.3f,%.3f,%.2f,%.3f,%.3f,%.3f,%.3f,%d,%.4f,%d,%.2f,%s\n", t, r.accepted, q.translation().x(), q.translation().y(),
              q.translation().z(), degrees(yawOf(q.linear())), m.inlier_ratio, r.margin, r.candidates.empty() ? 0.0 : r.candidates[0].penetration, m.rms, m.structure, m.weakest, m.unobservable, r.seconds, r.reason.c_str());
      fflush(csv);
      ++next_search;
      loc.reset(new Localizer(map, lc));
      return;
    }
    ++count[static_cast<int>(e.state)]; ms.push_back(e.compute_ms);
    const Vector3d p = e.pose.translation(); const Quaterniond q(e.pose.linear());
    if (e.usable) fprintf(tum, "%.6f %.4f %.4f %.4f %.6f %.6f %.6f %.6f\n", t, p.x(), p.y(), p.z(), q.x(), q.y(), q.z(), q.w());
    const double sxy = std::sqrt(e.covariance(3, 3) + e.covariance(4, 4));
    fprintf(csv, "%.3f,%s,%d,%.3f,%.3f,%.3f,%.2f,%.3f,%.3f,%.3f,%.3f,%d,%d,%.4f,%.2f,%.1f,%s\n", t, stateName(e.state), e.usable, p.x(), p.y(), p.z(), degrees(yawOf(e.pose.linear())), sxy,
            degrees(std::sqrt(e.covariance(2, 2))), e.match.inlier_ratio, e.match.rms, e.match.structure, e.match.unobservable, e.match.weakest, e.blind_distance, e.compute_ms, e.message.c_str());
  };
  for (const rosbag::MessageInstance& m : view) {
    const double at = m.getTime().toSec() - start;
    if (at < from - 5) continue;
    if (at > to) break;
    if (searches && next_search >= searches) break;
    if (const auto i = m.instantiate<sensor_msgs::Imu>()) loc->imu(toSample(*i));
    else if (const auto o = m.instantiate<nav_msgs::Odometry>()) loc->wheels(toSample(*o));
    else if (const auto c = m.instantiate<sensor_msgs::PointCloud2>()) {
      if (at < from || scans++ % every != phase) continue;
      Scan s; double d = 0;
      if (!toScan(*c, s, d, error)) { fprintf(stderr, "scan skipped: %s\n", error.c_str()); continue; }
      queue.push_back({c->header.stamp.toSec(), {std::move(s), d}});
    }
    while (!queue.empty() && loc->ready(queue.front().first + queue.front().second.second)) { process(queue.front().first, queue.front().second.first); queue.pop_front(); }
    if (queue.size() > 5) queue.pop_front();
  }
  fclose(tum); fclose(csv);
  if (searches) { printf("%d searches, see %s.csv\n", next_search, a[3].c_str()); return 0; }
  std::sort(ms.begin(), ms.end());
  const int n = static_cast<int>(ms.size());
  printf("%d scans: TRACKING %d, DEGRADED %d, INITIALIZING %d, LOST %d; per scan %.0f ms median, %.0f ms p95, %.0f ms max\n", n, count[1], count[2], count[0], count[3],
         n ? ms[n/2] : 0.0, n ? ms[n*95/100] : 0.0, n ? ms.back() : 0.0);
  return 0;
}
