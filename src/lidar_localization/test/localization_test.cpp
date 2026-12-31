// Matching and decision logic on synthetic maps, no ROS master needed.
#include <random>

#include <gtest/gtest.h>

#include <lidar_localization/localization_core.h>

using namespace lidar_localization;
using Eigen::Vector3d;

namespace {

std::mt19937 rng(7);
double noise(double sigma) { return std::normal_distribution<double>(0, sigma)(rng); }

struct Wall { double x1, y1, x2, y2, height; };

const std::vector<Wall> kCampus = {
    {-20, 12, 8, 12, 6}, {8, 12, 8, 20, 6}, {14, 11, 30, 14, 5}, {30, 14, 33, -4, 5},
    {-18, -9, -2, -9, 4}, {-2, -9, -2, -16, 4}, {6, -12, 24, -10, 7}, {-24, -6, -24, 9, 5},
    {3, 6, 4, 6, 2}, {4, 6, 4, 7, 2}};
const std::vector<Wall> kCorridor = {{-60, 4, 60, 4, 4}, {-60, -4, 60, -4, 4}};

void add(Cloud& c, double x, double y, double z, double s) {
  c.push_back(pcl::PointXYZ(x + noise(s), y + noise(s), z + noise(s)));
}

// Ground at z = 0 and walls, points within range of the viewer.
Cloud world(const std::vector<Wall>& walls, double step, double vx, double vy, double range, double sigma) {
  Cloud c;
  std::uniform_real_distribution<double> u(0, step);
  for (double x = vx - range; x < vx + range; x += 1.5*step)
    for (double y = vy - range; y < vy + range; y += 1.5*step)
      if (std::hypot(x - vx, y - vy) < range) add(c, x + u(rng), y + u(rng), 0, sigma);
  for (const Wall& w : walls) {
    const double length = std::hypot(w.x2 - w.x1, w.y2 - w.y1);
    for (double a = 0; a < length; a += step)
      for (double z = 0.1; z < w.height; z += step) {
        const double t = std::min(1.0, (a + u(rng))/length);
        const double x = w.x1 + t*(w.x2 - w.x1), y = w.y1 + t*(w.y2 - w.y1);
        if (std::hypot(x - vx, y - vy) < range) add(c, x, y, z + u(rng), sigma);
      }
  }
  return c;
}

// The same points as the robot sees them in odom, for a true T = map <- odom.
Cloud toOdom(const Cloud& map_points, const Pose4& t) {
  Cloud c;
  const double co = std::cos(t.yaw), s = std::sin(t.yaw);
  for (const auto& p : map_points.points) {
    const double dx = p.x - t.x, dy = p.y - t.y;
    c.push_back(pcl::PointXYZ(co*dx + s*dy, -s*dx + co*dy, p.z - t.z));
  }
  return c;
}
Vector3d toOdom(const Vector3d& p, const Pose4& t) {
  Cloud one;
  one.push_back(pcl::PointXYZ(p.x(), p.y(), p.z()));
  return toOdom(one, t).points[0].getVector3fMap().cast<double>();
}
Pose4 pose(double x, double y, double z, double yaw) { Pose4 p; p.x = x; p.y = y; p.z = z; p.yaw = yaw; return p; }

// Prior that is off by dx, dy, dyaw as seen at the robot.
Pose4 disturbed(const Pose4& truth, const Vector3d& centre, double dx, double dy, double dyaw) {
  Pose4 p = pose(0, 0, 0, truth.yaw + dyaw);
  const Vector3d want = truth*centre + Vector3d(dx, dy, 0), turned = p*centre;
  p.x = want.x() - turned.x(); p.y = want.y() - turned.y(); p.z = want.z() - turned.z();
  return p;
}

struct Scene {
  Map map;
  Cloud scan;
  Pose4 truth = pose(0.5, -0.4, -0.93, 2.33);   // like the real map -> odom
  Vector3d centre, base;
  double base_yaw = 0.4;
  Scene(const std::vector<Wall>& walls, double x, double y) {
    EXPECT_TRUE(map.build(world(walls, 0.12, 0, 0, 70, 0.01), 0.2));
    centre = toOdom(Vector3d(x, y, 1.23), truth);
    base = toOdom(Vector3d(x, y, 0.30), truth);
    scan = *voxelFilter(toOdom(world(walls, 0.2, x, y, 35, 0.02), truth), 0.4);
  }
  double error(const Pose4& p) const { return (p*centre - truth*centre).norm(); }
};

MatchResult good(const Pose4& p) {
  MatchResult m;
  m.valid = m.converged = true;
  m.pose = p; m.inlier_ratio = 0.9; m.rms = 0.03;
  return m;
}
LocalizationCore tracking(const CoreConfig& config = CoreConfig()) {
  LocalizationCore core(config, Pose4());
  SearchResult s;
  s.found = true;
  s.match = good(Pose4());
  EXPECT_TRUE(core.initialize(s));
  return core;
}

}  // namespace

TEST(Match, RecoversOffset) {
  Scene s(kCampus, 2, 1);
  const MatchResult m = match(s.map, s.scan, s.centre, disturbed(s.truth, s.centre, 0.7, -0.5, 0.06), MatchConfig());
  ASSERT_TRUE(m.valid);
  EXPECT_TRUE(m.converged);
  EXPECT_EQ(0, m.unobservable);
  EXPECT_LT(s.error(m.pose), 0.05);
  EXPECT_LT(std::fabs(wrapAngle(m.pose.yaw - s.truth.yaw)), 0.005);
  EXPECT_GT(m.inlier_ratio, 0.9);
}

TEST(Match, FarFromOdomOrigin) {
  // A yaw error must not turn into metres because odom started 300 m away.
  Scene s(kCampus, 2, 1);
  s.truth = pose(300, -120, 2, -1.0);
  s.centre = toOdom(Vector3d(2, 1, 1.23), s.truth);
  s.scan = *voxelFilter(toOdom(world(kCampus, 0.2, 2, 1, 35, 0.02), s.truth), 0.4);
  const MatchResult m = match(s.map, s.scan, s.centre, disturbed(s.truth, s.centre, 0.4, 0.4, 0.05), MatchConfig());
  ASSERT_TRUE(m.valid);
  EXPECT_LT(s.error(m.pose), 0.05);
}

TEST(Match, ToleratesUnmappedObjects) {
  Scene s(kCampus, 2, 1);
  const size_t n = s.scan.size();
  // A third of the scan: a parked bus next to the robot that is not on the map.
  while (s.scan.size() < n*4/3) {
    const Vector3d p = toOdom(Vector3d(-1 + 6*std::generate_canonical<double, 20>(rng), 4 + noise(0.02),
                                       0.3 + 2.5*std::generate_canonical<double, 20>(rng)), s.truth);
    s.scan.push_back(pcl::PointXYZ(p.x(), p.y(), p.z()));
  }
  const MatchResult m = match(s.map, s.scan, s.centre, disturbed(s.truth, s.centre, 0.3, 0.2, 0.03), MatchConfig());
  ASSERT_TRUE(m.valid);
  EXPECT_LT(s.error(m.pose), 0.08);
  EXPECT_LT(m.inlier_ratio, 0.9);
}

TEST(Match, CorridorKeepsOdometryAlongIt) {
  Scene s(kCorridor, 0, 0);
  const MatchResult m = match(s.map, s.scan, s.centre, disturbed(s.truth, s.centre, 0.5, 0.4, 0.03), MatchConfig());
  ASSERT_TRUE(m.valid);
  EXPECT_EQ(1, m.unobservable);
  const Vector3d e = m.pose*s.centre - s.truth*s.centre;
  EXPECT_NEAR(0.5, e.x(), 0.1);     // along: nothing to correct with, prior stays
  EXPECT_NEAR(0.0, e.y(), 0.05);    // across: corrected
}

TEST(Match, OpenFieldOnlyFixesHeight) {
  Scene s({}, 0, 0);
  const MatchResult m = match(s.map, s.scan, s.centre, disturbed(s.truth, s.centre, 0.5, 0.4, 0.03), MatchConfig());
  ASSERT_TRUE(m.valid);
  EXPECT_EQ(3, m.unobservable);
  const Vector3d e = m.pose*s.centre - s.truth*s.centre;
  EXPECT_NEAR(0.5, e.x(), 0.05);
  EXPECT_NEAR(0.4, e.y(), 0.05);
}

TEST(Match, GroundDoesNotVouchForAWrongPlace) {
  Scene s(kCampus, 2, 1);
  MatchConfig stay;
  stay.max_iterations = 0;   // rate the prior as it is
  EXPECT_GT(match(s.map, s.scan, s.centre, s.truth, stay).inlier_ratio, 0.9);
  EXPECT_LT(match(s.map, s.scan, s.centre, disturbed(s.truth, s.centre, 5, 3, 0.3), stay).inlier_ratio, 0.35);
}

TEST(Match, RejectsTooFewPoints) {
  Scene s(kCampus, 2, 1);
  s.scan.resize(50);
  EXPECT_FALSE(match(s.map, s.scan, s.centre, s.truth, MatchConfig()).valid);
}

TEST(Search, FindsRobotNearTheGuess) {
  Scene s(kCampus, 2, 1);
  const SearchResult r = search(s.map, s.scan, s.centre, s.base, s.base_yaw, 2 - 2.3, 1 + 1.6,
                                s.truth.yaw + s.base_yaw + 0.3, SearchConfig(), MatchConfig());
  ASSERT_TRUE(r.found);
  EXPECT_LT(s.error(r.match.pose), 0.06);
  LocalizationCore core{CoreConfig(), Pose4()};
  EXPECT_TRUE(core.initialize(r)) << core.message();
}

TEST(Search, WrongPlaceIsNotAccepted) {
  Scene s(kCampus, 2, 1);
  const SearchResult r = search(s.map, s.scan, s.centre, s.base, s.base_yaw, -15, 4,
                                s.truth.yaw + s.base_yaw, SearchConfig(), MatchConfig());
  LocalizationCore core{CoreConfig(), Pose4()};
  EXPECT_FALSE(core.initialize(r));
  EXPECT_FALSE(core.usable());
}

TEST(Search, CorridorIsNotAccepted) {
  Scene s(kCorridor, 0, 0);
  const SearchResult r = search(s.map, s.scan, s.centre, s.base, s.base_yaw, 1, 0,
                                s.truth.yaw + s.base_yaw, SearchConfig(), MatchConfig());
  LocalizationCore core{CoreConfig(), Pose4()};
  EXPECT_FALSE(core.initialize(r));
}

TEST(Core, NotUsableBeforeInitialization) {
  LocalizationCore core{CoreConfig(), Pose4()};
  EXPECT_FALSE(core.usable());
  core.update(good(pose(1, 0, 0, 0)), Vector3d::Zero(), 0, 0.2);
  EXPECT_FALSE(core.usable());
  EXPECT_EQ(0, core.estimate().x);
}

TEST(Core, AmbiguousStartIsRefused) {
  LocalizationCore core{CoreConfig(), Pose4()};
  SearchResult s;
  s.found = true;
  s.match = good(Pose4());
  s.runner_up = 0.88;
  EXPECT_FALSE(core.initialize(s));
}

TEST(Core, CorrectionIsRateLimitedAtTheRobot) {
  LocalizationCore core = tracking();
  const Vector3d robot(200, 50, 1);   // far from the odom origin
  Pose4 target = disturbed(Pose4(), robot, 0.5, 0, 0.05);
  core.update(good(target), robot, 0, 0.2);
  Vector3d last = core.output()*robot;
  for (int i = 0; i < 200; ++i) {
    core.advance(robot, 0.02);
    const Vector3d now = core.output()*robot;
    EXPECT_LE((now - last).norm(), 0.30*0.02 + 1e-9);
    last = now;
  }
  EXPECT_LT((last - target*robot).norm(), 1e-6);
  EXPECT_NEAR(target.yaw, core.output().yaw, 1e-9);
}

TEST(Core, ImplausibleJumpIsIgnored) {
  LocalizationCore core = tracking();
  core.update(good(pose(2, 0, 0, 0)), Vector3d::Zero(), 0.1, 0.2);
  EXPECT_EQ(State::DEGRADED, core.state());
  EXPECT_EQ(0, core.estimate().x);
  core.update(good(pose(0.1, 0, 0, 0)), Vector3d::Zero(), 0.1, 0.2);
  EXPECT_EQ(State::TRACKING, core.state());
  EXPECT_NEAR(0.1, core.estimate().x, 1e-12);
}

TEST(Core, LostAfterBlindDistanceAndStaysLost) {
  LocalizationCore core = tracking();
  MatchResult poor = good(Pose4());
  poor.inlier_ratio = 0.40;
  for (int i = 0; i < 74; ++i) core.update(poor, Vector3d::Zero(), 0.2, 0.2);
  EXPECT_TRUE(core.usable());
  for (int i = 0; i < 3; ++i) core.update(poor, Vector3d::Zero(), 0.2, 0.2);
  EXPECT_EQ(State::LOST, core.state());
  core.update(good(Pose4()), Vector3d::Zero(), 0, 0.2);   // only the operator may continue
  EXPECT_EQ(State::LOST, core.state());
  core.reset(Pose4(), "new guess");
  EXPECT_EQ(State::INITIALIZING, core.state());
}

TEST(Core, StandingStillDoesNotLoseThePose) {
  LocalizationCore core = tracking();
  MatchResult poor = good(Pose4());
  poor.inlier_ratio = 0.45;
  for (int i = 0; i < 3000; ++i) core.update(poor, Vector3d::Zero(), 0, 0.2);
  EXPECT_TRUE(core.usable());
}

TEST(Core, ContradictingScansLoseThePoseQuickly) {
  LocalizationCore core = tracking();
  MatchResult wrong = good(Pose4());
  wrong.inlier_ratio = 0.2;
  for (int i = 0; i < 9; ++i) core.update(wrong, Vector3d::Zero(), 0.1, 0.2);
  EXPECT_TRUE(core.usable());
  core.update(wrong, Vector3d::Zero(), 0.1, 0.2);
  EXPECT_EQ(State::LOST, core.state());
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
