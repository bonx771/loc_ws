#pragma once
// The saved SLAM map, prepared for matching. Coordinates are never changed: the
// frame is that of the PLY, which waypoints and map_2D share.
#include <memory>
#include <string>
#include <unordered_map>

#include <map_localization/common.h>

namespace map_localization {

struct MapConfig {
  double voxel = 0.10;           // m, resolution of the surfels
  double normal_radius = 0.30;   // m, neighbourhood of the plane fit
  int min_points = 3;            // raw points per voxel, fewer are dropped as noise; 1 for a map that was thinned when saved
  double ground_cell = 0.50;     // m
};

// Distance to the nearest map point on a regular grid, capped at reach.
struct DistanceGrid {
  double cell = 0.5, reach = 1.0;
  Vector3d origin = Vector3d::Zero();
  int nx = 0, ny = 0, nz = 0;
  std::vector<uint8_t> value;    // 0: on the map, 255: reach or farther

  size_t index(int x, int y, int z) const { return (static_cast<size_t>(z)*ny + y)*nx + x; }
  bool inside(int x, int y, int z) const { return x >= 0 && y >= 0 && z >= 0 && x < nx && y < ny && z < nz; }
  double distance(const Vector3d& p) const {
    const int x = cellOf(p.x() - origin.x(), cell), y = cellOf(p.y() - origin.y(), cell), z = cellOf(p.z() - origin.z(), cell);
    return inside(x, y, z) ? value[index(x, y, z)]*reach/255.0 : reach;   // outside: at least reach
  }
};

class PriorMap {
 public:
  PriorMap();
  ~PriorMap();
  PriorMap(PriorMap&&) noexcept;

  // Reads a binary PLY, or its cache when that is newer and has the same config.
  bool load(const std::string& ply, const MapConfig& config, const std::string& cache, std::string& message);
  void build(const std::vector<Vector3f>& raw, const MapConfig& config);   // tests
  bool save(const std::string& cache, uint64_t source_size) const;

  size_t size() const { return points_.size(); }
  const Vector3f& point(size_t i) const { return points_[i]; }
  const Vector3f& normal(size_t i) const { return normals_[i]; }   // zero: no clear surface
  bool hasNormal(size_t i) const { return normals_[i].squaredNorm() > 0.5f; }
  // Index of the nearest point within the distance (at most 1.5 m), -1: none.
  int nearest(const Vector3d& p, double max_distance, double* distance = nullptr) const;
  // Surfel in the voxel of p, -1: empty.
  int at(const Vector3d& p) const;

  // Height of the ground, false: unknown there.
  bool ground(double x, double y, double& z) const;
  // Cells that the robot could stand on: connected ground without obstacles in
  // the height of the body. Seeds: positions known to be ground.
  Points standingPlaces(const std::vector<Vector3d>& seeds, double max_step = 0.35, double clear_from = 0.45,
                        double clear_to = 1.6) const;

  const DistanceGrid& coarse() const { return coarse_; }
  const DistanceGrid& fine() const { return fine_; }
  const MapConfig& config() const { return config_; }

 private:
  struct Tree;
  void index();
  void buildGrid(DistanceGrid& grid, double cell, double reach) const;

  MapConfig config_;
  std::vector<Vector3f> points_, normals_;
  std::unordered_map<uint64_t, int> voxels_;
  std::unordered_map<uint64_t, float> ground_;
  DistanceGrid coarse_, fine_;
  std::unique_ptr<Tree> tree_;
};

}  // namespace map_localization
