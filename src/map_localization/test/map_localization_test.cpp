// A synthetic campus with known poses, no ROS master and no real map needed.
#include <gtest/gtest.h>

#include <map_localization/localizer.h>
#include <map_localization/simulator.h>

using namespace map_localization;

namespace {

struct Wall { double x1, y1, x2, y2, height; };
const std::vector<Wall> kCampus = {{-20, 12, 8, 12, 6}, {8, 12, 8, 20, 6}, {14, 11, 30, 14, 5}, {30, 14, 33, -4, 5}, {-18, -9, -2, -9, 4},
                                   {-2, -9, -2, -16, 4}, {6, -12, 24, -10, 7}, {-24, -6, -24, 9, 5}, {3, 6, 4, 6, 2}, {4, 6, 4, 7, 2}};
// Turned by 180 deg it is the same place again.
const std::vector<Wall> kSymmetric = {{-20, 10, 20, 10, 5}, {-20, -10, 20, -10, 5}, {-20, -10, -20, 10, 5}, {20, -10, 20, 10, 5}};
const std::vector<Wall> kCorridor = {{-60, 4, 60, 4, 4}, {-60, -4, 60, -4, 4}};

std::vector<Vector3f> world(const std::vector<Wall>& walls, double half) {
  std::mt19937 rng(3); std::normal_distribution<double> n(0, 0.01); std::uniform_real_distribution<double> u(0, 0.04);
  std::vector<Vector3f> c;
  for (double x = -half; x < half; x += 0.04) for (double y = -half; y < half; y += 0.04) c.emplace_back(x + u(rng), y + u(rng), n(rng));
  for (const Wall& w : walls) {
    const double l = std::hypot(w.x2 - w.x1, w.y2 - w.y1);
    for (double a = 0; a < l; a += 0.04) for (double z = 0.05; z < w.height; z += 0.04)
      c.emplace_back(w.x1 + a/l*(w.x2 - w.x1) + n(rng), w.y1 + a/l*(w.y2 - w.y1) + n(rng), z + n(rng));
  }
  return c;
}
const PriorMap& campus() { static const PriorMap m = [] { PriorMap p; p.build(world(kCampus, 38), MapConfig()); return p; }(); return m; }

const double kHeight = 1.23;
Points scanAt(const PriorMap& map, const Isometry3d& lidar, std::mt19937& rng, const std::vector<Box>& boxes = {}) {
  Points p;
  for (const ScanPoint& s : simulateScan(map, [&](double) { return lidar; }, boxes, SimConfig(), rng)) p.push_back(s.p.cast<double>());
  return p;
}
SearchResult searchAt(const PriorMap& map, double x, double y, double yaw, std::mt19937& rng, const std::vector<Box>& boxes = {}) {
  double g = 0; map.ground(0, 0, g);
  return search(map, map.standingPlaces({Vector3d(0, 0, g)}), voxelFilter(scanAt(map, yawPose(x, y, kHeight, yaw), rng, boxes), 0.2), SearchConfig());
}
double error(const SearchResult& r, double x, double y) { return (r.best().pose.translation() - Vector3d(x, y, kHeight)).norm(); }

// A robot that drives through the campus, with its sensors.
struct Drive {
  bool stop_and_go = false;
  Isometry3d base(double t) const {   // on a curve at 0.8 m/s, or between standing and 1.5 m/s
    const double r = 6.5, a = stop_and_go ? 0.75*(t - 8/(2*M_PI)*std::sin(2*M_PI*t/8))/r : 0.12*t;
    return yawPose(r*std::sin(a), r*(1 - std::cos(a)) - 5, 0.30, a);
  }
  LocalizerConfig config;
  explicit Drive(bool wheels = false) {
    config.base_to_lidar.translation() = Vector3d(0, 0, 0.93); config.base_height = 0.30; config.match.threads = 3; config.search.threads = 3;
    config.use_wheels = wheels; config.imu_period = 0.0397;
  }
};
struct Fault { double jump_at = -1, jump = 0, imu_from = 1e9, imu_to = 1e9, blind_from = 1e9, blind_to = 1e9; };

struct Outcome { double worst = 0, final = 0; int usable = 0, scans = 0, lost = 0; State last = State::INITIALIZING; double recovered = -1; };
Outcome run(Drive& d, double seconds, const Fault& f, double slip = 1.03) {
  std::mt19937 rng(11); std::normal_distribution<double> n(0, 1); std::uniform_real_distribution<double> late(0, 0.05);
  Localizer loc(campus(), d.config);
  Outcome o;
  double ti = 0, tw = 0;
  for (double t = 0.2; t < seconds; t += 0.1) {
    // The driver stamps the samples late by a varying time, as on the robot.
    for (; ti < t + 0.10; ti += 0.0398) if (ti < f.imu_from || ti > f.imu_to) {
      ImuSample s; s.t = ti + late(rng); s.q = Quaterniond(d.base(ti).linear()*expSO3(radians(0.05)*Vector3d(n(rng), n(rng), n(rng)))); loc.imu(s);
    }
    for (; d.config.use_wheels && tw < t + 0.06; tw += 0.05) {
      WheelSample s; s.t = tw; s.vx = slip*0.78 + 0.01*n(rng); s.wz = 0.10;
      if (f.jump_at > 0 && std::fabs(tw - f.jump_at) < 0.051) s.vx += f.jump/0.1;
      loc.wheels(s);
    }
    Scan scan = simulateScan(campus(), [&](double dt) { return d.base(t + dt)*d.config.base_to_lidar; }, {}, SimConfig(), rng);
    if (t > f.blind_from && t < f.blind_to) for (auto& p : scan) p.p *= 1.4f;   // nothing fits any more
    const Estimate e = loc.scan(t, scan);
    ++o.scans; o.usable += e.usable; o.last = e.state; o.lost += e.state == State::LOST;
    if (e.usable) {
      o.final = (e.pose.translation() - d.base(t).translation()).norm();
      if (!(t > f.blind_from && t < f.blind_to)) o.worst = std::max(o.worst, o.final);
      if (o.lost && o.recovered < 0) o.recovered = t;
    }
  }
  return o;
}

}  // namespace

TEST(Map, GroundNormalsAndPlaces) {
  double z = 1;
  ASSERT_TRUE(campus().ground(0, 0, z));
  EXPECT_NEAR(0, z, 0.05);
  const int id = campus().nearest(Vector3d(-10, 12.05, 2), 0.3);
  ASSERT_GE(id, 0);
  EXPECT_GT(std::fabs(campus().normal(id).y()), 0.99);
  const Points places = campus().standingPlaces({Vector3d(0, 0, 0)});
  EXPECT_GT(places.size(), 15000u);
  for (const Vector3d& p : places) ASSERT_FALSE(p.x() > -19 && p.x() < 7 && std::fabs(p.y() - 12.0) < 0.2) << "inside of a wall";
}

// helios_slam saves one point per 10 cm.
TEST(Map, KeepsAMapThatWasThinnedWhenItWasSaved) {
  Points all;
  for (const Vector3f& p : world(kCampus, 38)) all.push_back(p.cast<double>());
  std::vector<Vector3f> thin;
  for (const Vector3d& p : voxelFilter(all, 0.10)) thin.push_back(p.cast<float>());
  PriorMap map; map.build(thin, MapConfig());
  EXPECT_GT(map.size(), 0.95*campus().size());
  size_t planar = 0;
  for (size_t i = 0; i < map.size(); ++i) planar += map.hasNormal(i);
  EXPECT_GT(planar, 0.9*map.size());
  std::mt19937 rng(5);
  const SearchResult r = searchAt(map, -10, 3, 0.7, rng);
  ASSERT_TRUE(r.accepted) << r.reason;
  EXPECT_LT(error(r, -10, 3), 0.10);
}

TEST(Search, FindsAnyPlaceAndHeadingWithoutAGuess) {
  std::mt19937 rng(1);
  for (const Vector3d& p : {Vector3d(2, 1, 0.3), Vector3d(-14, 3, 2.9), Vector3d(20, 0, -1.7), Vector3d(-8, -4, -2.6), Vector3d(25, 8, 1.2)}) {
    const SearchResult r = searchAt(campus(), p.x(), p.y(), p.z(), rng);
    ASSERT_TRUE(r.accepted) << p.transpose() << ": " << r.reason;
    EXPECT_LT(error(r, p.x(), p.y()), 0.08) << p.transpose();
    EXPECT_LT(std::fabs(wrapAngle(yawOf(r.best().pose.linear()) - p.z())), radians(0.5));
  }
}

TEST(Search, ObjectsThatAreNotOnTheMap) {
  std::mt19937 rng(2);
  // A bus hides about a quarter of the view.
  const SearchResult r = searchAt(campus(), 2, 1, 0.5, rng, {{Vector3d(5, -3, 1.5), Vector3d(5, 1.2, 1.5), 0.3}});
  ASSERT_TRUE(r.accepted) << r.reason;
  EXPECT_LT(error(r, 2, 1), 0.10);
}

TEST(Search, RefusesSymmetricSurroundings) {
  PriorMap m; m.build(world(kSymmetric, 24), MapConfig());
  std::mt19937 rng(3);
  const SearchResult r = searchAt(m, 6, 3, 0.4, rng);
  EXPECT_FALSE(r.accepted);
  EXPECT_NE(std::string::npos, r.reason.find("ambiguous")) << r.reason;
}

TEST(Search, RefusesCorridorAndOpenField) {
  std::mt19937 rng(4);
  PriorMap corridor; corridor.build(world(kCorridor, 40), MapConfig());
  EXPECT_FALSE(searchAt(corridor, 1, 0, 0.1, rng).accepted);
  PriorMap field; field.build(world({}, 30), MapConfig());
  EXPECT_FALSE(searchAt(field, 1, 0, 0.1, rng).accepted);
}

TEST(Search, RefusesAPlaceOutsideOfTheMap) {
  const std::vector<Wall> elsewhere = {{-9, 7, 13, 9, 5}, {13, 9, 15, -6, 4}, {-12, -5, 2, -11, 6}, {-16, 0, -12, 8, 5}, {4, -9, 9, -13, 3}};
  PriorMap other; other.build(world(elsewhere, 38), MapConfig());
  std::mt19937 rng(5);
  double g = 0; campus().ground(0, 0, g);
  const Points places = campus().standingPlaces({Vector3d(0, 0, g)});
  for (const Vector3d& p : {Vector3d(0, 0, 0), Vector3d(5, 2, 1), Vector3d(-6, 3, -2)}) {
    const Points scan = voxelFilter(scanAt(other, yawPose(p.x(), p.y(), kHeight, p.z()), rng), 0.2);
    const SearchResult r = search(campus(), places, scan, SearchConfig());
    EXPECT_FALSE(r.accepted) << "a place of another map was accepted with " << r.best().inlier_ratio;
  }
}

// Everything holds with LiDAR and IMU alone, and with the wheels as an option.
class DriveWith : public testing::TestWithParam<bool> {};
INSTANTIATE_TEST_SUITE_P(Inputs, DriveWith, testing::Bool(), [](const testing::TestParamInfo<bool>& i) { return i.param ? std::string("LidarImuWheels") : std::string("LidarImu"); });

// Poses that are computed from each other: without normalizing, the rounding
// error blew up after some 35 steps.
TEST(Odometry, StaysRightOverManySteps) {
  Drive d; std::mt19937 rng(21);
  Motion motion{MotionConfig()}; LidarOdometry odometry;
  double ti = 0; const Isometry3d first = d.base(0.2);
  for (int k = 0; k < 150; ++k) {
    const double t = 0.2 + 0.1*k;
    for (; ti < t + 0.1; ti += 0.04) { ImuSample s; s.t = ti; s.q = Quaterniond(d.base(ti).linear()); motion.add(s); }
    const Scan scan = simulateScan(campus(), [&](double dt) { return d.base(t + dt)*d.config.base_to_lidar; }, {}, SimConfig(), rng);
    ASSERT_TRUE(odometry.add(t, voxelFilter(deskew(motion, t, scan, d.config.base_to_lidar, 1.5, 80, odometry.twist()), 0.3), motion, 3)) << "step " << k;
    const Matrix3d R = odometry.pose().linear();
    ASSERT_LT((R.transpose()*R - Matrix3d::Identity()).norm(), 1e-12) << "step " << k;
    ASSERT_LT(((first*odometry.pose()).translation() - d.base(t).translation()).norm(), 0.15) << "step " << k;
  }
}

TEST(Drive, WheelsAreOffByDefault) {
  EXPECT_FALSE(LocalizerConfig().use_wheels);
  Localizer loc(campus(), LocalizerConfig());
  ImuSample s; s.t = 1; loc.imu(s);
  EXPECT_TRUE(loc.ready(0.9)) << "waits for wheels that are not used";
}

TEST_P(DriveWith, TracksWithinCentimetres) {
  Drive d(GetParam());
  const Outcome o = run(d, 20, Fault());
  EXPECT_EQ(State::TRACKING, o.last);
  EXPECT_EQ(0, o.lost);
  EXPECT_GT(o.usable, 150);
  EXPECT_LT(o.worst, 0.06);
}

TEST_P(DriveWith, StopsAndGoes) {
  Drive d(GetParam()); d.stop_and_go = true;
  if (GetParam()) GTEST_SKIP() << "the simulated wheels only know a steady speed";
  const Outcome o = run(d, 20, Fault());
  EXPECT_EQ(State::TRACKING, o.last);
  EXPECT_EQ(0, o.lost);
  EXPECT_LT(o.worst, 0.08);
}

TEST_P(DriveWith, DrivesOnWhileTheSearchRuns) {
  Drive d(GetParam()); d.config.background = true;
  const Outcome o = run(d, 26, Fault());
  EXPECT_EQ(State::TRACKING, o.last);
  EXPECT_EQ(0, o.lost) << "the place found was not carried to where the robot is now";
  EXPECT_LT(o.worst, 0.08);
}

TEST_P(DriveWith, SurvivesASilentImu) {
  Drive d(GetParam()); Fault f; f.imu_from = 10; f.imu_to = 12;
  const Outcome o = run(d, 18, f);
  EXPECT_EQ(State::TRACKING, o.last);
  EXPECT_LT(o.final, 0.06);
}

TEST_P(DriveWith, LosesAndFindsItselfAgain) {
  Drive d(GetParam()); Fault f; f.blind_from = 10; f.blind_to = 14;
  const Outcome o = run(d, 26, f);
  EXPECT_GT(o.lost, 0) << "scans that fit nowhere were believed";
  EXPECT_GT(o.recovered, 14);
  EXPECT_EQ(State::TRACKING, o.last);
  EXPECT_LT(o.final, 0.06);
}

TEST(DriveWheels, SurviveAJumpOfTheirOdometry) {
  for (const double jump : {0.28, 4.0}) {   // below and above the speed limit
    Drive d(true); Fault f; f.jump_at = 9; f.jump = jump;
    const Outcome o = run(d, 13, f);
    EXPECT_EQ(0, o.lost) << jump;
    EXPECT_LT(o.worst, 0.12) << jump;
  }
}

TEST(Clock, EvensOutTheTimesOfTheImu) {
  std::mt19937 rng(9); std::uniform_real_distribution<double> late(0.0, 0.05);
  SteadyClock clock(0.0397); double worst = 0, sum = 0; int n = 0; std::vector<double> off;
  for (int i = 0; i < 2000; ++i) {
    const double truth = 100 + 0.0398*i, e = clock(truth + late(rng)) - truth;
    if (i > 500) { off.push_back(e); sum += e; ++n; }
  }
  for (double e : off) worst = std::max(worst, std::fabs(e - sum/n));
  EXPECT_LT(worst, 0.012);   // 0.025 before
}

int main(int argc, char** argv) { testing::InitGoogleTest(&argc, argv); return RUN_ALL_TESTS(); }
