// build_map <map.ply> <cache> [voxel]: prepares the map and reports what is in it.
#include <chrono>
#include <cstdio>

#include <map_localization/prior_map.h>
using namespace map_localization;

int main(int argc, char** argv) {
  if (argc < 3) { fprintf(stderr, "usage: build_map <map.ply> <cache> [voxel]\n"); return 2; }
  MapConfig c;
  if (argc > 3) c.voxel = atof(argv[3]);
  const auto begin = std::chrono::steady_clock::now();
  PriorMap map; std::string message;
  const bool ok = map.load(argv[1], c, argv[2], message);
  printf("%s: %s, %.1f s\n", ok ? "map" : "FAILED", message.c_str(), std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count());
  if (!ok) return 1;
  size_t planar = 0;
  for (size_t i = 0; i < map.size(); ++i) planar += map.hasNormal(i);
  double g = 0; const bool known = map.ground(0, 0, g);
  const Points places = map.standingPlaces({Vector3d(0, 0, known ? g : -1.23)});
  Vector3d lo(1e9, 1e9, 1e9), hi = -lo;
  for (const Vector3d& p : places) { lo = lo.cwiseMin(p); hi = hi.cwiseMax(p); }
  printf("surfels %zu, with normal %.0f%%; ground at the origin %.2f m\n", map.size(), 100.0*planar/map.size(), known ? g : NAN);
  printf("places to stand %zu = %.0f m2, x %.1f..%.1f y %.1f..%.1f z %.2f..%.2f\n", places.size(),
         places.size()*c.ground_cell*c.ground_cell, lo.x(), hi.x(), lo.y(), hi.y(), lo.z(), hi.z());
  return 0;
}
