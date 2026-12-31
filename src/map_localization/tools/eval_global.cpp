// eval_global <map.ply> <cache> <n> <seed> <out.csv> [heading_tolerance_deg]
// Synthetic scans at random standing places and headings, no guess is given.
#include <cstdio>
#include <cstdlib>

#include <map_localization/global_search.h>
#include <map_localization/simulator.h>
using namespace map_localization;

int main(int argc, char** argv) {
  if (argc < 6) { fprintf(stderr, "usage: eval_global <map.ply> <cache> <n> <seed> <out.csv> [heading tolerance, deg]\n"); return 2; }
  PriorMap map; std::string message;
  if (!map.load(argv[1], MapConfig(), argv[2], message)) { fprintf(stderr, "%s\n", message.c_str()); return 1; }
  double g = 0; map.ground(0, 0, g);
  const Points places = map.standingPlaces({Vector3d(0, 0, g)});
  std::mt19937 rng(atoi(argv[4]));
  std::uniform_real_distribution<double> u(0, 1);
  std::normal_distribution<double> gauss(0, 1);
  SearchConfig config;
  if (getenv("THREADS")) config.threads = atoi(getenv("THREADS"));
  FILE* out = fopen(argv[5], "w");
  fprintf(out, "x,y,yaw_deg,clutter,accepted,error_m,yaw_error_deg,inlier,margin,penetration,rms,structure,weakest,unobservable,seconds,reason\n");
  int right = 0, wrong = 0, refused = 0; double time = 0;
  const int n = atoi(argv[3]);
  for (int i = 0; i < n; ++i) {
    const Vector3d place = places[static_cast<size_t>(u(rng)*places.size())];
    const double yaw = 2*M_PI*u(rng), x = place.x() + 0.5*(u(rng) - 0.5), y = place.y() + 0.5*(u(rng) - 0.5);
    Isometry3d level = yawPose(x, y, place.z() + config.sensor_height + 0.05*gauss(rng), yaw);
    // The robot stands tilted, the IMU knows the tilt to about 0.3 deg.
    const Matrix3d tilt = expSO3(Vector3d(radians(2)*gauss(rng), radians(2)*gauss(rng), 0));
    const Matrix3d measured = tilt*expSO3(Vector3d(radians(0.3)*gauss(rng), radians(0.3)*gauss(rng), 0));
    Isometry3d lidar = level; lidar.linear() = level.linear()*tilt;
    std::vector<Box> objects;   // people and cars that the map does not know
    const int boxes = static_cast<int>(u(rng)*5);
    for (int b = 0; b < boxes; ++b) {
      const double a = 2*M_PI*u(rng), d = 3 + 9*u(rng);
      const bool car = u(rng) < 0.4;
      objects.push_back({Vector3d(x + d*std::cos(a), y + d*std::sin(a), place.z() + (car ? 0.8 : 0.9)), car ? Vector3d(2.2, 0.9, 0.8) : Vector3d(0.3, 0.3, 0.9), 2*M_PI*u(rng)});
    }
    const Scan scan = simulateScan(map, [&](double) { return lidar; }, objects, SimConfig(), rng);
    Points points;
    for (const ScanPoint& p : scan) points.push_back(measured*p.p.cast<double>());
    points = voxelFilter(points, 0.2);
    if (argc > 6) { config.heading_tolerance = radians(atof(argv[6])); config.heading = yaw + radians(2)*gauss(rng); }
    const SearchResult r = search(map, places, points, config);
    double e = NAN, w = NAN; MatchResult m; double pen = 0;
    if (!r.candidates.empty()) {
      m = r.best(); pen = r.candidates.front().penetration;
      e = (m.pose.translation() - level.translation()).norm();
      w = degrees(std::fabs(wrapAngle(yawOf(m.pose.linear()) - yaw)));
    }
    const bool good = e < 0.5 && w < 5;
    (r.accepted ? (good ? right : wrong) : refused)++;
    time += r.seconds;
    fprintf(out, "%.2f,%.2f,%.1f,%d,%d,%.3f,%.2f,%.3f,%.3f,%.3f,%.3f,%d,%.4f,%d,%.2f,%s\n", x, y, degrees(yaw), boxes, r.accepted, e, w,
            m.inlier_ratio, r.margin, pen, m.rms, m.structure, m.weakest, m.unobservable, r.seconds, r.reason.c_str());
    fflush(out);
  }
  fclose(out);
  printf("%d tries: %d right, %d WRONG, %d refused, %.2f s per search\n", n, right, wrong, refused, time/n);
  return 0;
}
