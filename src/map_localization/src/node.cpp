// Owns map -> odom. Measures with the LiDAR and the IMU, wheels only when the
// configuration asks for them. Reads the raw sensors, never /registered_scan or the EKF pose
// as a measurement; the EKF only turns the pose into map -> odom.
#include <condition_variable>
#include <cstdlib>
#include <deque>
#include <mutex>
#include <thread>

#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <geometry_msgs/TransformStamped.h>
#include <ros/callback_queue.h>
#include <ros/ros.h>
#include <std_msgs/Float32.h>
#include <std_srvs/Trigger.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include <lidar_localization/LocalizationStatus.h>
#include <map_localization/config_yaml.h>
#include <map_localization/ros_input.h>

using namespace map_localization;

namespace {
// x, y, z and yaw only: outdoorSensorInterface adds roll and pitch of the IMU.
struct Flat { double x = 0, y = 0, z = 0, yaw = 0; };
Vector3d apply(const Flat& f, const Vector3d& p) { return yawPose(f.x, f.y, f.z, f.yaw)*p; }
}  // namespace

class Node {
 public:
  Node() : private_nh_("~"), listener_(buffer_) {}

  bool start() {
    std::string config, ply, cache, error, lidar, imu, wheels;
    private_nh_.param<std::string>("config_file", config, "");
    private_nh_.param<std::string>("map_file", ply, "");
    private_nh_.param<std::string>("map_cache", cache, "");
    private_nh_.param<std::string>("cloud_topic", lidar, "/rslidar_points");
    private_nh_.param<std::string>("imu_topic", imu, "/imu/data_new");
    private_nh_.param<std::string>("wheel_topic", wheels, "/warthog_velocity_controller/odom");
    private_nh_.param("match_rate", match_rate_, match_rate_);
    private_nh_.param("tf_lead", tf_lead_, tf_lead_);
    private_nh_.param("max_linear_rate", max_rate_, max_rate_);
    private_nh_.param("max_vertical_rate", max_vertical_, max_vertical_);
    double degrees_per_s = 5; private_nh_.param("max_yaw_rate", degrees_per_s, degrees_per_s); max_yaw_ = radians(degrees_per_s);
    if (!(match_rate_ > 0) || !(tf_lead_ > 0) || tf_lead_ > 0.4 || !(max_rate_ > 0)) { ROS_FATAL("mapLocalization: a parameter is out of range."); return false; }
    MapConfig map_config;
    if (!loadConfig(config, map_config, config_, error)) { ROS_FATAL("mapLocalization: %s", error.c_str()); return false; }
    config_.background = true;
    if (!map_.load(ply, map_config, cache, error)) { ROS_FATAL("mapLocalization: %s", error.c_str()); return false; }
    localizer_.reset(new Localizer(map_, config_));
    // maps/latest is a link: say which scan it stands for.
    char* real = realpath(ply.c_str(), nullptr);
    ROS_INFO("mapLocalization: map %s", real ? real : ply.c_str());
    std::free(real);
    ROS_INFO("mapLocalization: %zu surfaces %s, %.0f m2 to stand on. Inputs: LiDAR, IMU%s.", map_.size(), error.c_str(),
             localizer_->places().size()*map_config.ground_cell*map_config.ground_cell, config_.use_wheels ? ", wheels" : "");

    status_ = private_nh_.advertise<lidar_localization::LocalizationStatus>("status", 5, true);
    pose_ = private_nh_.advertise<geometry_msgs::PoseWithCovarianceStamped>("pose", 5);
    clearing_ = nh_.advertise<std_msgs::Float32>("/map_clearing", 2);
    fast_.setCallbackQueue(&fast_queue_);
    timer_ = fast_.createTimer(ros::Duration(0.02), &Node::broadcast, this);
    imu_ = nh_.subscribe(imu, 200, &Node::onImu, this, ros::TransportHints().tcpNoDelay());
    if (config_.use_wheels) wheels_ = nh_.subscribe(wheels, 200, &Node::onWheels, this, ros::TransportHints().tcpNoDelay());
    cloud_ = nh_.subscribe(lidar, 2, &Node::onCloud, this, ros::TransportHints().tcpNoDelay());
    guess_ = nh_.subscribe("/initialpose", 1, &Node::onGuess, this);
    service_ = private_nh_.advertiseService("relocalize", &Node::onRelocalize, this);
    return true;
  }

  void spin() {
    ros::AsyncSpinner fast(1, &fast_queue_);
    fast.start();
    std::thread worker(&Node::work, this);
    ros::spin();
    { std::lock_guard<std::mutex> l(input_mutex_); stop_ = true; }
    wake_.notify_all();
    worker.join();
    fast.stop();
  }

 private:
  struct Input { sensor_msgs::PointCloud2ConstPtr cloud; ros::WallTime since; };

  // Sensor callbacks only store, the worker thread owns the localizer.
  void onImu(const sensor_msgs::ImuConstPtr& m) { std::lock_guard<std::mutex> l(input_mutex_); imus_.push_back(toSample(*m)); wake_.notify_one(); }
  void onWheels(const nav_msgs::OdometryConstPtr& m) { std::lock_guard<std::mutex> l(input_mutex_); turns_.push_back(toSample(*m)); wake_.notify_one(); }
  void onCloud(const sensor_msgs::PointCloud2ConstPtr& m) {
    std::lock_guard<std::mutex> l(input_mutex_);
    const double t = m->header.stamp.toSec();
    if (t - last_cloud_ < 0.8/match_rate_ && t >= last_cloud_) return;
    last_cloud_ = t;
    clouds_.push_back({m, ros::WallTime::now()});
    if (clouds_.size() > 2) clouds_.pop_front();   // the newest scan matters
    wake_.notify_one();
  }
  void onGuess(const geometry_msgs::PoseWithCovarianceStampedConstPtr& m) {
    const auto& p = m->pose.pose;
    const Quaterniond q(p.orientation.w, p.orientation.x, p.orientation.y, p.orientation.z);
    if (m->header.frame_id != map_frame_ || !std::isfinite(p.position.x + p.position.y) || std::fabs(q.norm() - 1) > 0.1) { ROS_ERROR("Initial pose ignored: it must be finite and in frame map."); return; }
    std::lock_guard<std::mutex> l(input_mutex_);
    has_request_ = has_request_guess_ = true;
    request_ = yawPose(p.position.x, p.position.y, 0, yawOf(q.normalized().toRotationMatrix()));
    wake_.notify_one();
  }
  bool onRelocalize(std_srvs::Trigger::Request&, std_srvs::Trigger::Response& r) {
    std::lock_guard<std::mutex> l(input_mutex_);
    has_request_ = true; has_request_guess_ = false;
    wake_.notify_one();
    r.success = true; r.message = "searching the whole map";
    return true;
  }

  void work() {
    while (true) {
      std::deque<ImuSample> imus; std::deque<WheelSample> turns;
      sensor_msgs::PointCloud2ConstPtr cloud; bool asked = false, with_guess = false; Isometry3d guess;
      {
        std::unique_lock<std::mutex> l(input_mutex_);
        wake_.wait_for(l, std::chrono::milliseconds(20));
        if (stop_) return;
        imus.swap(imus_); turns.swap(turns_);
        if (has_request_) { asked = true; with_guess = has_request_guess_; guess = request_; has_request_ = false; }
      }
      for (const auto& s : imus) localizer_->imu(s);
      for (const auto& s : turns) localizer_->wheels(s);
      if (asked) {
        localizer_->restart("asked by the operator", with_guess ? &guess : nullptr);
        publish(ros::Time::now(), Estimate());   // not usable from now on
      }
      {
        std::lock_guard<std::mutex> l(input_mutex_);
        if (clouds_.empty()) continue;
        // Up to 0.12 s for the IMU to cover the scan, then without it.
        const double end = clouds_.front().cloud->header.stamp.toSec() + 0.05;
        if (!localizer_->ready(end) && (ros::WallTime::now() - clouds_.front().since).toSec() < 0.12) continue;
        cloud = clouds_.front().cloud; clouds_.pop_front();
      }
      handle(*cloud);
    }
  }

  void handle(const sensor_msgs::PointCloud2& cloud) {
    Scan scan; double duration = 0; std::string error;
    if (!toScan(cloud, scan, duration, error)) { ROS_ERROR_THROTTLE(5.0, "mapLocalization: %s", error.c_str()); return; }
    const State before = localizer_->state();
    Estimate e = localizer_->scan(cloud.header.stamp.toSec(), scan);
    if (e.searched) {
      if (e.search.accepted) ROS_WARN("Place found in %.1f s: %.0f%% on the map, %.0f%% better than any other place.", e.search.seconds, 100*e.match.inlier_ratio, 100*e.search.margin);
      else ROS_WARN_THROTTLE(5.0, "Not localized: %s.", e.search.reason.c_str());
    }
    if (e.usable) {
      // map -> odom that puts base_link where it was found at the time of the scan.
      try {
        const auto t = buffer_.lookupTransform(odom_frame_, base_frame_, cloud.header.stamp, ros::Duration(0.1)).transform;
        const Quaterniond q(t.rotation.w, t.rotation.x, t.rotation.y, t.rotation.z);
        const Vector3d base(t.translation.x, t.translation.y, t.translation.z);
        Flat target;
        target.yaw = wrapAngle(yawOf(e.pose.linear()) - yawOf(q.toRotationMatrix()));
        const Vector3d r = apply(target, base), p = e.pose.translation();
        target.x = p.x() - r.x(); target.y = p.y() - r.y(); target.z = p.z() - r.z();
        std::lock_guard<std::mutex> l(tf_mutex_);
        const Vector3d gap = apply(output_, base) - p;
        base_ = base; target_ = target;
        if (!have_output_ || before == State::INITIALIZING || !was_usable_) {
          output_ = target; have_output_ = true;
          std_msgs::Float32 radius; radius.data = 1000.0;
          clearing_.publish(radius);       // obstacles remembered under the old transform are in the wrong place
        } else if (gap.head<2>().norm() > 0.6) {
          // The odometry has jumped: the pose is known, what is broadcast is not yet right.
          e.usable = false; e.message = "map -> odom is catching up with a jump of the odometry";
          output_ = target;
        }
      } catch (const tf2::TransformException& x) { ROS_WARN_THROTTLE(2.0, "mapLocalization has no odometry: %s", x.what()); e.usable = false; e.message = "no odometry"; }
    }
    was_usable_ = e.usable;
    if (e.state != before) ROS_WARN("Localization %s -> %s. %s", stateName(before), stateName(e.state), e.message.c_str());
    publish(cloud.header.stamp, e);
  }

  void publish(const ros::Time& stamp, const Estimate& e) {
    lidar_localization::LocalizationStatus s;
    s.header.stamp = stamp; s.header.frame_id = map_frame_;
    s.state = static_cast<uint8_t>(e.state); s.state_name = stateName(e.state); s.message = e.message; s.usable = e.usable;
    s.inlier_ratio = e.match.inlier_ratio; s.rms = e.match.rms; s.degenerate = e.match.unobservable > 0;
    s.blind_distance = e.blind_distance; s.compute_ms = e.compute_ms;
    { std::lock_guard<std::mutex> l(tf_mutex_); s.map_to_odom.x = output_.x; s.map_to_odom.y = output_.y; s.map_to_odom.theta = output_.yaw; s.map_to_odom_z = output_.z; }
    status_.publish(s);
    if (e.state == State::INITIALIZING || e.state == State::LOST) return;
    geometry_msgs::PoseWithCovarianceStamped p;
    p.header = s.header;
    const Quaterniond q(e.pose.linear());
    p.pose.pose.position.x = e.pose.translation().x(); p.pose.pose.position.y = e.pose.translation().y(); p.pose.pose.position.z = e.pose.translation().z();
    p.pose.pose.orientation.x = q.x(); p.pose.pose.orientation.y = q.y(); p.pose.pose.orientation.z = q.z(); p.pose.pose.orientation.w = q.w();
    // Position first in ROS, in the axes of the map.
    Matrix6d A = Matrix6d::Zero(); A.block<3, 3>(0, 3) = e.pose.linear(); A.block<3, 3>(3, 0) = e.pose.linear();
    const Matrix6d c = A*e.covariance*A.transpose();
    for (int i = 0; i < 36; ++i) p.pose.covariance[i] = c(i/6, i%6);
    pose_.publish(p);
  }

  // Ahead of time, so that lookups at the current time never wait. When this node
  // hangs the transform runs out, /state_estimation stops and so does the robot.
  void broadcast(const ros::TimerEvent&) {
    const ros::Time now = ros::Time::now();
    std::lock_guard<std::mutex> l(tf_mutex_);
    if (now.isZero() || !have_output_ || (now <= last_broadcast_ && last_broadcast_ - now < ros::Duration(1.0))) return;
    const double dt = last_broadcast_.isZero() ? 0 : std::max(0.0, std::min(0.1, (now - last_broadcast_).toSec()));
    last_broadcast_ = now;
    // Towards the target, slowly enough for the path follower, measured at the robot.
    const Vector3d from = apply(output_, base_), to = apply(target_, base_);
    Vector3d step = to - from;
    const double flat = step.head<2>().norm();
    if (flat > max_rate_*dt) step.head<2>() *= max_rate_*dt/flat;
    step.z() = std::max(-max_vertical_*dt, std::min(max_vertical_*dt, step.z()));
    Flat next;
    next.yaw = wrapAngle(output_.yaw + std::max(-max_yaw_*dt, std::min(max_yaw_*dt, wrapAngle(target_.yaw - output_.yaw))));
    const Vector3d p = from + step, r = apply(next, base_);
    next.x = p.x() - r.x(); next.y = p.y() - r.y(); next.z = p.z() - r.z();
    output_ = next;
    geometry_msgs::TransformStamped t;
    t.header.stamp = now + ros::Duration(tf_lead_); t.header.frame_id = map_frame_; t.child_frame_id = odom_frame_;
    t.transform.translation.x = next.x; t.transform.translation.y = next.y; t.transform.translation.z = next.z;
    t.transform.rotation.z = std::sin(0.5*next.yaw); t.transform.rotation.w = std::cos(0.5*next.yaw);
    broadcaster_.sendTransform(t);
  }

  ros::NodeHandle nh_, private_nh_, fast_;
  ros::CallbackQueue fast_queue_;
  tf2_ros::Buffer buffer_;
  tf2_ros::TransformListener listener_;
  tf2_ros::TransformBroadcaster broadcaster_;
  std::string map_frame_ = "map", odom_frame_ = "odom", base_frame_ = "base_link";
  double match_rate_ = 10, tf_lead_ = 0.2, max_rate_ = 0.30, max_vertical_ = 0.50, max_yaw_ = radians(5);
  LocalizerConfig config_;
  PriorMap map_;
  std::unique_ptr<Localizer> localizer_;   // worker thread only
  bool was_usable_ = false;

  std::mutex input_mutex_;
  std::condition_variable wake_;
  std::deque<ImuSample> imus_; std::deque<WheelSample> turns_; std::deque<Input> clouds_;
  double last_cloud_ = 0;
  bool has_request_ = false, has_request_guess_ = false, stop_ = false;
  Isometry3d request_ = Isometry3d::Identity();

  std::mutex tf_mutex_;
  Flat output_, target_;
  Vector3d base_ = Vector3d::Zero();
  bool have_output_ = false;
  ros::Time last_broadcast_;

  ros::Publisher status_, pose_, clearing_;
  ros::Subscriber imu_, wheels_, cloud_, guess_;
  ros::ServiceServer service_;
  ros::Timer timer_;
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "mapLocalization");
  Node node;
  if (!node.start()) return 1;
  node.spin();
  return 0;
}
