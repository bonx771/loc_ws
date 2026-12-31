#include <map_localization/prior_map.h>

#include <sys/stat.h>

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <deque>
#include <fstream>
#include <limits>
#include <sstream>
#include <unordered_set>

#include <small_gicp/ann/kdtree_omp.hpp>

namespace map_localization {
namespace {

struct Cloud4 { std::vector<Eigen::Vector4d> points; };

// Sums relative to the voxel corner, so that float input keeps its precision.
struct Stats {
  double n = 0;
  Vector3d s = Vector3d::Zero();
  double xx = 0, xy = 0, xz = 0, yy = 0, yz = 0, zz = 0;
  void add(const Vector3d& d) {
    ++n; s += d;
    xx += d.x()*d.x(); xy += d.x()*d.y(); xz += d.x()*d.z(); yy += d.y()*d.y(); yz += d.y()*d.z(); zz += d.z()*d.z();
  }
  Matrix3d outer() const { Matrix3d m; m << xx, xy, xz, xy, yy, yz, xz, yz, zz; return m; }
};

struct Accumulator {
  explicit Accumulator(double v) : voxel(v) { index.reserve(2000000); }
  double voxel;
  std::unordered_map<uint64_t, int> index;
  std::vector<Stats> stats;
  std::vector<Eigen::Vector3i> cells;
  uint64_t last_key = ~0ull; int last = -1;
  void add(const Vector3f& p) {
    if (!p.allFinite()) return;
    const Eigen::Vector3i c(cellOf(p.x(), voxel), cellOf(p.y(), voxel), cellOf(p.z(), voxel));
    const uint64_t key = voxelKey(c.x(), c.y(), c.z());
    if (key != last_key) {
      const auto found = index.emplace(key, static_cast<int>(stats.size()));
      if (found.second) { stats.emplace_back(); cells.push_back(c); }
      last_key = key; last = found.first->second;
    }
    stats[last].add(p.cast<double>() - c.cast<double>()*voxel);
  }
};

uint64_t fileSize(const std::string& f) { struct stat s; return stat(f.c_str(), &s) ? 0 : static_cast<uint64_t>(s.st_size); }

const uint32_t kMagic = 0x4C4D4150, kVersion = 3;
struct Header { uint32_t magic, version; uint64_t source, points, ground; double voxel, normal_radius, ground_cell; int32_t min_points, pad; };

// x, y, z of a binary little endian PLY, calls add for every vertex.
template <typename F>
bool readPly(const std::string& file, F&& add, std::string& message) {
  std::ifstream in(file, std::ios::binary);
  std::string line;
  if (!in || !std::getline(in, line) || line.substr(0, 3) != "ply") { message = "not a PLY file: " + file; return false; }
  size_t count = 0, stride = 0, offset[3] = {0, 0, 0};
  bool wide[3] = {false, false, false}, vertex = false, binary = false;
  int seen = 0;
  while (std::getline(in, line)) {
    if (!line.empty() && line.back() == '\r') line.pop_back();
    std::istringstream words(line);
    std::string a, b, c;
    words >> a >> b >> c;
    if (a == "format") binary = b == "binary_little_endian";
    if (a == "element") { vertex = b == "vertex"; if (vertex) count = std::stoull(c); }
    if (a == "property" && vertex) {
      const size_t size = (b == "double" || b == "float64") ? 8 : (b == "float" || b == "float32" || b == "int" || b == "uint" || b == "int32" || b == "uint32") ? 4
                          : (b == "short" || b == "ushort" || b == "int16" || b == "uint16") ? 2 : 1;
      if (b == "list") { message = "PLY with list properties on the vertices"; return false; }
      for (int i = 0; i < 3; ++i) if (c == std::string(1, "xyz"[i])) { offset[i] = stride; wide[i] = size == 8; ++seen; if (size < 4) return false; }
      stride += size;
    }
    if (a == "end_header") break;
  }
  if (!binary || seen != 3 || count == 0) { message = "only binary little endian PLY with x, y, z is supported"; return false; }
  std::vector<char> buffer(stride*(1 << 18));
  for (size_t done = 0; done < count;) {
    const size_t n = std::min<size_t>(1 << 18, count - done);
    if (!in.read(buffer.data(), static_cast<std::streamsize>(n*stride))) { message = "PLY is shorter than its header says"; return false; }
    for (size_t k = 0; k < n; ++k) {
      Vector3f p;
      for (int i = 0; i < 3; ++i) {
        const char* at = buffer.data() + k*stride + offset[i];
        if (wide[i]) { double v; std::memcpy(&v, at, 8); p[i] = static_cast<float>(v); } else std::memcpy(&p[i], at, 4);
      }
      add(p);
    }
    done += n;
  }
  return true;
}

}  // namespace
}  // namespace map_localization

namespace small_gicp { namespace traits {
template <>
struct Traits<map_localization::Cloud4> {
  static size_t size(const map_localization::Cloud4& c) { return c.points.size(); }
  static const Eigen::Vector4d& point(const map_localization::Cloud4& c, size_t i) { return c.points[i]; }
};
} }

namespace map_localization {

Points voxelFilter(const Points& in, double size) {
  std::unordered_map<uint64_t, int> index;
  index.reserve(in.size());
  Points sum;
  std::vector<int> n;
  for (const Vector3d& p : in) {
    const auto f = index.emplace(voxelKey(cellOf(p.x(), size), cellOf(p.y(), size), cellOf(p.z(), size)), static_cast<int>(sum.size()));
    if (f.second) { sum.push_back(p); n.push_back(1); } else { sum[f.first->second] += p; ++n[f.first->second]; }
  }
  for (size_t i = 0; i < sum.size(); ++i) sum[i] /= n[i];
  return sum;
}

struct PriorMap::Tree {
  Cloud4 cloud;
  std::unique_ptr<small_gicp::UnsafeKdTree<Cloud4>> tree;
};

PriorMap::PriorMap() = default;
PriorMap::~PriorMap() = default;
PriorMap::PriorMap(PriorMap&&) noexcept = default;

namespace {

void surfels(const Accumulator& a, const MapConfig& config, std::vector<Vector3f>& points, std::vector<Vector3f>& normals) {
  const double v = a.voxel;
  const int reach = std::max(1, static_cast<int>(std::ceil(config.normal_radius/v - 0.5)));
  // A map with hardly more points than voxels was thinned and cleaned when it was saved
  // (helios_slam: one point per 10 cm). Single points are not noise there.
  double total = 0;
  for (const Stats& s : a.stats) total += s.n;
  const int min_points = total < 1.5*a.stats.size() ? 1 : config.min_points;
  std::vector<int> keep;
  for (size_t i = 0; i < a.stats.size(); ++i) if (a.stats[i].n >= min_points) keep.push_back(static_cast<int>(i));
  points.resize(keep.size());
  normals.assign(keep.size(), Vector3f::Zero());
#pragma omp parallel for schedule(dynamic, 2000)
  for (int k = 0; k < static_cast<int>(keep.size()); ++k) {
    const Eigen::Vector3i c = a.cells[keep[k]];
    const Stats& own = a.stats[keep[k]];
    const Vector3d corner = c.cast<double>()*v, mean = own.s/own.n;
    // Every voxel counts once: the dense strips near the path of the robot
    // must not outweigh the rest of the surface.
    double n = 0; Vector3d s = Vector3d::Zero(); Matrix3d m = Matrix3d::Zero();
    int cells = 0;
    for (int x = -reach; x <= reach; ++x) for (int y = -reach; y <= reach; ++y) for (int z = -reach; z <= reach; ++z) {
      if ((x*x + y*y + z*z)*v*v > (config.normal_radius + 0.5*v)*(config.normal_radius + 0.5*v)) continue;
      const auto f = a.index.find(voxelKey(c.x() + x, c.y() + y, c.z() + z));
      if (f == a.index.end()) continue;
      const Stats& o = a.stats[f->second];
      if (o.n < min_points) continue;
      const Vector3d shift(x*v, y*v, z*v), mo = o.s/o.n;
      const Vector3d q = mo + shift - mean;
      const Matrix3d cov = o.outer()/o.n - mo*mo.transpose();
      n += 1; s += q; m += cov + q*q.transpose(); ++cells;
    }
    Vector3d p = mean;
    if (cells >= 5) {
      const Vector3d centre = s/n;
      const Eigen::SelfAdjointEigenSolver<Matrix3d> eigen(m/n - centre*centre.transpose());
      const Vector3d e = eigen.eigenvalues();
      if (e(0) < 0.1*e(1) && e(0) < 0.05*0.05*1.5) {   // thin in one direction, extended in two
        const Vector3d normal = eigen.eigenvectors().col(0);
        const double off = normal.dot(centre);
        if (std::fabs(off) < 0.06) { p += off*normal; normals[k] = normal.cast<float>(); }   // onto the fitted plane
      }
    }
    points[k] = (corner + p).cast<float>();
  }
}

}  // namespace

void PriorMap::build(const std::vector<Vector3f>& raw, const MapConfig& config) {
  config_ = config;
  Accumulator a(config.voxel);
  for (const Vector3f& p : raw) a.add(p);
  surfels(a, config, points_, normals_);
  index();
}

bool PriorMap::load(const std::string& ply, const MapConfig& config, const std::string& cache, std::string& message) {
  const uint64_t source = fileSize(ply);
  std::ifstream in(cache, std::ios::binary);
  Header h;
  if (in && in.read(reinterpret_cast<char*>(&h), sizeof(h)) && h.magic == kMagic && h.version == kVersion &&
      (h.source == source || source == 0) && h.voxel == config.voxel && h.normal_radius == config.normal_radius &&
      h.min_points == config.min_points && h.ground_cell == config.ground_cell) {
    points_.resize(h.points); normals_.resize(h.points);
    in.read(reinterpret_cast<char*>(points_.data()), static_cast<std::streamsize>(h.points*sizeof(Vector3f)));
    in.read(reinterpret_cast<char*>(normals_.data()), static_cast<std::streamsize>(h.points*sizeof(Vector3f)));
    if (in) { config_ = config; index(); message = "from the cache " + cache; return true; }
  }
  config_ = config;
  Accumulator a(config.voxel);
  if (!readPly(ply, [&](const Vector3f& p) { a.add(p); }, message)) return false;
  surfels(a, config, points_, normals_);
  if (points_.size() < 100) { message = "the map has too few points"; return false; }
  index();
  message = "from " + ply;
  if (!cache.empty() && !save(cache, source)) message += ", the cache could not be written";
  return true;
}

bool PriorMap::save(const std::string& cache, uint64_t source) const {
  std::ofstream out(cache + ".tmp", std::ios::binary);
  Header h{kMagic, kVersion, source, points_.size(), 0, config_.voxel, config_.normal_radius, config_.ground_cell, config_.min_points, 0};
  out.write(reinterpret_cast<const char*>(&h), sizeof(h));
  out.write(reinterpret_cast<const char*>(points_.data()), static_cast<std::streamsize>(points_.size()*sizeof(Vector3f)));
  out.write(reinterpret_cast<const char*>(normals_.data()), static_cast<std::streamsize>(normals_.size()*sizeof(Vector3f)));
  out.close();
  return out && std::rename((cache + ".tmp").c_str(), cache.c_str()) == 0;
}

void PriorMap::index() {
  voxels_.clear(); voxels_.reserve(points_.size());
  tree_.reset(new Tree);
  tree_->cloud.points.resize(points_.size());
  std::unordered_map<uint64_t, std::vector<float>> columns;
  for (size_t i = 0; i < points_.size(); ++i) {
    const Vector3f& p = points_[i];
    voxels_.emplace(voxelKey(cellOf(p.x(), config_.voxel), cellOf(p.y(), config_.voxel), cellOf(p.z(), config_.voxel)), static_cast<int>(i));
    tree_->cloud.points[i] << p.cast<double>(), 1.0;
    columns[voxelKey(cellOf(p.x(), config_.ground_cell), cellOf(p.y(), config_.ground_cell), 0)].push_back(p.z());
  }
  tree_->tree.reset(new small_gicp::UnsafeKdTree<Cloud4>(tree_->cloud, small_gicp::KdTreeBuilderOMP(8)));
  ground_.clear();
  for (auto& c : columns) {
    if (c.second.size() < 4) continue;
    // Not the minimum: single echoes below the ground are common.
    const auto low = c.second.begin() + c.second.size()/10;
    std::nth_element(c.second.begin(), low, c.second.end());
    ground_[c.first] = *low;
  }
  buildGrid(coarse_, 0.50, 2.00);
  buildGrid(fine_, 0.25, 0.75);
}

void PriorMap::buildGrid(DistanceGrid& g, double cell, double reach) const {
  Vector3f lo = Vector3f::Constant(1e9f), hi = -lo;
  for (const Vector3f& p : points_) { lo = lo.cwiseMin(p); hi = hi.cwiseMax(p); }
  g.cell = cell; g.reach = reach;
  g.origin = lo.cast<double>() - Vector3d::Constant(reach + cell);
  const Vector3d span = hi.cast<double>() - g.origin + Vector3d::Constant(reach + cell);
  g.nx = static_cast<int>(span.x()/cell) + 1; g.ny = static_cast<int>(span.y()/cell) + 1; g.nz = static_cast<int>(span.z()/cell) + 1;
  g.value.assign(static_cast<size_t>(g.nx)*g.ny*g.nz, 255);
  const int r = static_cast<int>(std::ceil(reach/cell));
  // One mean per cell is enough, slices of z are independent.
  Points all(points_.size());
  for (size_t i = 0; i < all.size(); ++i) all[i] = points_[i].cast<double>();
  const Points seeds = voxelFilter(all, 0.5*cell);
#pragma omp parallel
  {
#pragma omp for schedule(dynamic, 1)
    for (int slab = 0; slab < g.nz; ++slab) {
      for (const Vector3d& p : seeds) {
        const int cz = cellOf(p.z() - g.origin.z(), cell);
        if (std::abs(cz - slab) > r) continue;
        const int cx = cellOf(p.x() - g.origin.x(), cell), cy = cellOf(p.y() - g.origin.y(), cell);
        const double dz = g.origin.z() + (slab + 0.5)*cell - p.z();
        for (int y = std::max(0, cy - r); y <= std::min(g.ny - 1, cy + r); ++y) {
          const double dy = g.origin.y() + (y + 0.5)*cell - p.y();
          for (int x = std::max(0, cx - r); x <= std::min(g.nx - 1, cx + r); ++x) {
            const double dx = g.origin.x() + (x + 0.5)*cell - p.x();
            const double d = std::sqrt(dx*dx + dy*dy + dz*dz);
            if (d >= reach) continue;
            uint8_t& v = g.value[g.index(x, y, slab)];
            v = std::min<uint8_t>(v, static_cast<uint8_t>(255.0*d/reach));
          }
        }
      }
    }
  }
}

int PriorMap::nearest(const Vector3d& p, double max_distance, double* distance) const {
  // Far from the map the tree has to look at a large part of its points before it
  // knows the nearest one. The grid tells at once that none is within reach.
  if (coarse_.distance(p) > max_distance + 0.44) return -1;   // half the diagonal of a cell
  size_t id = 0;
  double d2 = 0;
  if (!tree_->tree->nearest_neighbor_search(Eigen::Vector4d(p.x(), p.y(), p.z(), 1.0), &id, &d2)) return -1;
  if (d2 > max_distance*max_distance) return -1;
  if (distance) *distance = std::sqrt(d2);
  return static_cast<int>(id);
}

int PriorMap::at(const Vector3d& p) const {
  const auto f = voxels_.find(voxelKey(cellOf(p.x(), config_.voxel), cellOf(p.y(), config_.voxel), cellOf(p.z(), config_.voxel)));
  return f == voxels_.end() ? -1 : f->second;
}

bool PriorMap::ground(double x, double y, double& z) const {
  const double c = config_.ground_cell;
  const int cx = cellOf(x, c), cy = cellOf(y, c);
  for (int r = 0; r <= 3; ++r) {
    double best = std::numeric_limits<double>::infinity();
    for (int ix = cx - r; ix <= cx + r; ++ix) for (int iy = cy - r; iy <= cy + r; ++iy) {
      if (std::max(std::abs(ix - cx), std::abs(iy - cy)) != r) continue;
      const auto f = ground_.find(voxelKey(ix, iy, 0));
      const double d = std::hypot((ix + 0.5)*c - x, (iy + 0.5)*c - y);
      if (f != ground_.end() && d < best) { best = d; z = f->second; }
    }
    if (std::isfinite(best)) return true;
  }
  return false;
}

Points PriorMap::standingPlaces(const std::vector<Vector3d>& seeds, double max_step, double clear_from, double clear_to) const {
  const double c = config_.ground_cell;
  std::unordered_map<uint64_t, int> blocked;
  for (const Vector3f& p : points_) {
    const uint64_t k = voxelKey(cellOf(p.x(), c), cellOf(p.y(), c), 0);
    const auto g = ground_.find(k);
    if (g != ground_.end() && p.z() > g->second + clear_from && p.z() < g->second + clear_to) ++blocked[k];
  }
  std::unordered_set<uint64_t> seen;
  std::deque<std::pair<Eigen::Vector2i, float>> open;
  const auto visit = [&](int x, int y, float from, double step) {
    const uint64_t k = voxelKey(x, y, 0);
    const auto g = ground_.find(k);
    if (g == ground_.end() || std::fabs(g->second - from) > step || !seen.insert(k).second) return;
    open.push_back({{x, y}, g->second});
  };
  for (const Vector3d& s : seeds) for (int dx = -2; dx <= 2; ++dx) for (int dy = -2; dy <= 2; ++dy)
    visit(cellOf(s.x(), c) + dx, cellOf(s.y(), c) + dy, static_cast<float>(s.z()), 0.6);
  Points out;
  while (!open.empty()) {
    const auto at = open.front(); open.pop_front();
    const auto b = blocked.find(voxelKey(at.first.x(), at.first.y(), 0));
    if (b == blocked.end() || b->second < 4) out.emplace_back((at.first.x() + 0.5)*c, (at.first.y() + 0.5)*c, at.second);
    // Up to 1.5 m of missing ground is bridged, the slope limit stays the same.
    for (int dx = -3; dx <= 3; ++dx) for (int dy = -3; dy <= 3; ++dy)
      visit(at.first.x() + dx, at.first.y() + dy, at.second, std::min(0.6, max_step*std::max(1.0, 0.6*std::hypot(dx, dy))));
  }
  return out;
}

}  // namespace map_localization
