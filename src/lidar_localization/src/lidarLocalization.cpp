#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <string>

#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <geometry_msgs/TransformStamped.h>
#include <pcl/io/pcd_io.h>
#include <pcl/io/ply_io.h>
#include <pcl_conversions/pcl_conversions.h>
#include <ros/callback_queue.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <std_msgs/Float32.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

#include <lidar_localization/LocalizationStatus.h>
#include <lidar_localization/localization_core.h>

using namespace lidar_localization;

// Input is /registered_scan: outdoorSensorInterface has already removed the
// robot body, undone the motion distortion and applied roll and pitch. It has
// also applied map -> odom as broadcast by this node, which is taken off again.
//
// Two callback queues: the transform keeps its rate while a scan is matched.
class LidarLocalization {
 public:
  LidarLocalization() : private_nh_("~"), tf_listener_(tf_buffer_) {}

  bool start() {
    CoreConfig core;
    double degrees = 0;
    private_nh_.param<std::string>("map_frame", map_frame_, "map");
    private_nh_.param<std::string>("odom_frame", odom_frame_, "odom");
    private_nh_.param<std::string>("base_frame", base_frame_, "base_link");
    private_nh_.param<std::string>("lidar_frame", lidar_frame_, "rslidar");
    private_nh_.param("scan_voxel", scan_voxel_, scan_voxel_);
    private_nh_.param("scan_min_range", min_range_, min_range_);
    private_nh_.param("scan_max_range", max_range_, max_range_);
    private_nh_.param("max_scan_points", max_points_, max_points_);
    private_nh_.param("match_rate", match_rate_, match_rate_);
    private_nh_.param("threads", match_.threads, match_.threads);
    private_nh_.param("max_iterations", match_.max_iterations, match_.max_iterations);
    private_nh_.param("max_distance", match_.max_distance, match_.max_distance);
    private_nh_.param("min_distance", match_.min_distance, match_.min_distance);
    private_nh_.param("inlier_distance", match_.inlier_distance, match_.inlier_distance);
    private_nh_.param("min_information", match_.min_information, match_.min_information);
    private_nh_.param("search_range", search_.range, search_.range);
    private_nh_.param("search_yaw_range", degrees, 20.0);
    search_.yaw_range = radians(degrees);
    private_nh_.param("base_height_above_ground", search_.base_height, search_.base_height);
    private_nh_.param("init_inlier_ratio", core.init_inlier_ratio, core.init_inlier_ratio);
    private_nh_.param("init_margin", core.init_margin, core.init_margin);
    private_nh_.param("min_inlier_ratio", core.min_inlier_ratio, core.min_inlier_ratio);
    private_nh_.param("contradiction_ratio", core.contradiction_ratio, core.contradiction_ratio);
    private_nh_.param("lost_after", core.lost_after, core.lost_after);
    private_nh_.param("max_rms", core.max_rms, core.max_rms);
    private_nh_.param("max_step", core.max_step, core.max_step);
    private_nh_.param("max_yaw_step", degrees, 6.0);
    core.max_yaw_step = radians(degrees);
    private_nh_.param("blind_distance", core.blind_distance, core.blind_distance);
    private_nh_.param("blind_time", core.blind_time, core.blind_time);
    private_nh_.param("max_linear_rate", core.max_linear_rate, core.max_linear_rate);
    private_nh_.param("max_vertical_rate", core.max_vertical_rate, core.max_vertical_rate);
    private_nh_.param("max_yaw_rate", degrees, 5.0);
    core.max_yaw_rate = radians(degrees);
    private_nh_.param("tf_lead", tf_lead_, tf_lead_);
    double tf_rate = 50.0, map_voxel = 0.20;
    private_nh_.param("tf_rate", tf_rate, tf_rate);
    private_nh_.param("map_voxel", map_voxel, map_voxel);
    if (!(map_voxel > 0.02) || !(scan_voxel_ > 0.02) || !(match_rate_ > 0) || !(tf_rate >= 10) || !(tf_lead_ > 0) ||
        tf_lead_ > 0.4 || max_points_ < match_.min_points || match_.threads < 1 || !(search_.range > 0) ||
        !(max_range_ > min_range_)) {
      ROS_FATAL("lidarLocalization: a parameter is out of range.");
      return false;
    }

    // Initial map -> odom, the same numbers as the static transform it replaces.
    Pose4 guess;
    private_nh_.param("initial_x", guess.x, 0.0);
    private_nh_.param("initial_y", guess.y, 0.0);
    private_nh_.param("initial_z", guess.z, 0.0);
    double qz = 0, qw = 1;
    private_nh_.param("initial_qz", qz, 0.0);
    private_nh_.param("initial_qw", qw, 1.0);
    guess.yaw = 2*std::atan2(qz, qw);
    core_.reset(new LocalizationCore(core, guess));

    std::string file;
    private_nh_.param<std::string>("map_file", file, "");
    if (!loadMap(file, map_voxel)) return false;

    status_publisher_ = private_nh_.advertise<LocalizationStatus>("status", 5, true);
    aligned_publisher_ = private_nh_.advertise<sensor_msgs::PointCloud2>("aligned_scan", 1);
    clearing_publisher_ = nh_.advertise<std_msgs::Float32>("/map_clearing", 2);

    ros::NodeHandle fast(nh_);
    fast.setCallbackQueue(&tf_queue_);
    tf_timer_ = fast.createTimer(ros::Duration(1.0/tf_rate), &LidarLocalization::broadcast, this);
    last_broadcast_ = ros::Time(0);

    std::string scan_topic;
    private_nh_.param<std::string>("scan_topic", scan_topic, "/registered_scan");
    scan_subscriber_ = nh_.subscribe(scan_topic, 1, &LidarLocalization::scanCallback, this,
                                     ros::TransportHints().tcpNoDelay());
    guess_subscriber_ = nh_.subscribe("/initialpose", 1, &LidarLocalization::guessCallback, this);
    ROS_INFO("lidarLocalization ready, looking for the robot around the initial pose.");
    return true;
  }

  void spin() {
    ros::AsyncSpinner spinner(1, &tf_queue_);
    spinner.start();
    ros::spin();
    spinner.stop();
  }

 private:
  static double radians(double degrees) { return degrees*M_PI/180.0; }

  bool loadMap(const std::string& file, double voxel) {
    Cloud raw;
    const bool pcd = file.size() > 4 && file.substr(file.size() - 4) == ".pcd";
    const auto begin = std::chrono::steady_clock::now();
    if (file.empty() || (pcd ? pcl::io::loadPCDFile(file, raw) : pcl::io::loadPLYFile(file, raw)) < 0 || raw.empty()) {
      ROS_FATAL("lidarLocalization cannot read the map '%s'.", file.c_str());
      return false;
    }
    if (!map_.build(raw, voxel)) {
      ROS_FATAL("The map '%s' has too few points.", file.c_str());
      return false;
    }
    ROS_INFO("Map '%s': %zu points, %zu after the %.2f m filter, ready in %.1f s.", file.c_str(), raw.size(),
             map_.size(), voxel, std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count());
    return true;
  }

  // Stamped ahead of time, so that lookups at the current time never wait.
  void broadcast(const ros::TimerEvent&) {
    const ros::Time now = ros::Time::now();
    if (now.isZero()) return;
    geometry_msgs::TransformStamped t;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (now <= last_broadcast_ && last_broadcast_ - now < ros::Duration(1.0)) return;
      if (!last_broadcast_.isZero() && have_centre_)
        core_->advance(centre_, std::min(0.1, (now - last_broadcast_).toSec()));
      last_broadcast_ = now;
      const Pose4 p = core_->output();
      t.transform.translation.x = p.x;
      t.transform.translation.y = p.y;
      t.transform.translation.z = p.z;
      t.transform.rotation.z = std::sin(0.5*p.yaw);
      t.transform.rotation.w = std::cos(0.5*p.yaw);
    }
    t.header.stamp = now + ros::Duration(tf_lead_);
    t.header.frame_id = map_frame_;
    t.child_frame_id = odom_frame_;
    tf_broadcaster_.sendTransform(t);
  }

  // RViz "2D Pose Estimate": base_link in the map.
  void guessCallback(const geometry_msgs::PoseWithCovarianceStampedConstPtr& message) {
    const auto& p = message->pose.pose;
    const double yaw = 2*std::atan2(p.orientation.z, p.orientation.w);
    if (message->header.frame_id != map_frame_ || !std::isfinite(p.position.x + p.position.y + yaw)) {
      ROS_ERROR("Initial pose ignored: it must be finite and in frame '%s'.", map_frame_.c_str());
      return;
    }
    Eigen::Vector3d base;
    double base_yaw = 0;
    if (!lookupBase(ros::Time(0), base, base_yaw)) return;
    double ground = 0;
    if (!map_.ground(p.position.x, p.position.y, ground)) {
      ROS_ERROR("Initial pose ignored: there is no map at %.1f, %.1f.", p.position.x, p.position.y);
      return;
    }
    Pose4 guess;
    guess.yaw = wrapAngle(yaw - base_yaw);
    const Eigen::Vector3d turned = guess*base;
    guess.x = p.position.x - turned.x();
    guess.y = p.position.y - turned.y();
    guess.z = ground + search_.base_height - base.z();
    {
      std::lock_guard<std::mutex> lock(mutex_);
      core_->reset(guess, "searching around the pose given by the operator");
    }
    last_match_ = ros::Time(0);
    publishStatus(ros::Time::now(), MatchResult(), 0);   // the search takes a while, stop driving now
    ROS_WARN("New initial pose %.2f, %.2f, %.0f deg.", p.position.x, p.position.y, yaw*180/M_PI);
  }

  bool lookupBase(const ros::Time& stamp, Eigen::Vector3d& base, double& yaw) {
    try {
      const auto t = tf_buffer_.lookupTransform(odom_frame_, base_frame_, stamp, ros::Duration(0.1)).transform;
      base = {t.translation.x, t.translation.y, t.translation.z};
      const auto& q = t.rotation;
      yaw = std::atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z));
      return base.allFinite() && std::isfinite(yaw);
    } catch (const tf2::TransformException& error) {
      ROS_WARN_THROTTLE(2.0, "lidarLocalization has no odometry: %s", error.what());
      return false;
    }
  }

  void scanCallback(const sensor_msgs::PointCloud2ConstPtr& message) {
    const ros::Time stamp = message->header.stamp;
    if (!last_match_.isZero() && stamp > last_match_ && (stamp - last_match_).toSec() < 0.9/match_rate_) return;
    if (message->header.frame_id != map_frame_) {
      ROS_ERROR_THROTTLE(5.0, "Scan is in frame '%s', expected '%s'.", message->header.frame_id.c_str(), map_frame_.c_str());
      return;
    }

    // The transform that outdoorSensorInterface has applied to this scan.
    Pose4 applied;
    Eigen::Vector3d base, centre;
    double base_yaw = 0;
    try {
      const auto t = tf_buffer_.lookupTransform(map_frame_, odom_frame_, stamp, ros::Duration(0.1)).transform;
      applied.x = t.translation.x; applied.y = t.translation.y; applied.z = t.translation.z;
      applied.yaw = 2*std::atan2(t.rotation.z, t.rotation.w);
      const auto l = tf_buffer_.lookupTransform(odom_frame_, lidar_frame_, stamp, ros::Duration(0.1)).transform;
      centre = {l.translation.x, l.translation.y, l.translation.z};
    } catch (const tf2::TransformException& error) {
      ROS_WARN_THROTTLE(2.0, "Scan skipped: %s", error.what());
      return;
    }
    if (!lookupBase(stamp, base, base_yaw)) return;

    const auto begin = std::chrono::steady_clock::now();
    const Cloud::Ptr scan = prepare(*message, applied, centre);

    State state;
    Pose4 estimate;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      centre_ = centre;
      have_centre_ = true;
      state = core_->state();
      estimate = core_->estimate();
    }

    MatchResult result;
    if (state == State::INITIALIZING) {
      const Eigen::Vector3d guess = estimate*base;
      const SearchResult found = search(map_, *scan, centre, base, base_yaw, guess.x(), guess.y(),
                                        wrapAngle(estimate.yaw + base_yaw), search_, match_);
      result = found.match;
      std::lock_guard<std::mutex> lock(mutex_);
      if (core_->initialize(found)) {
        ROS_WARN("Localized: %s, rms %.3f m, map -> odom %.2f %.2f %.2f m %.1f deg.", core_->message().c_str(),
                 result.rms, result.pose.x, result.pose.y, result.pose.z, result.pose.yaw*180/M_PI);
        // Obstacles remembered under the old transform are in the wrong place.
        std_msgs::Float32 radius;
        radius.data = 1000.0;
        clearing_publisher_.publish(radius);
      } else {
        ROS_WARN_THROTTLE(5.0, "Not localized: %s.", core_->message().c_str());
      }
    } else if (state != State::LOST) {
      result = match(map_, *scan, centre, estimate, match_);
      const double driven = last_match_.isZero() ? 0 : (centre - last_centre_).head<2>().norm();
      const double elapsed = last_match_.isZero() ? 0 : std::max(0.0, (stamp - last_match_).toSec());
      std::lock_guard<std::mutex> lock(mutex_);
      if (driven > 1.0 + 2.0*elapsed) {
        core_->lose("odometry jumped");
      } else {
        core_->update(result, centre, driven, elapsed);
      }
      if (core_->state() != state) {
        if (core_->state() == State::LOST) ROS_ERROR("Localization LOST: %s. Give a new pose in RViz.", core_->message().c_str());
        else ROS_WARN("Localization %s. %s", stateName(core_->state()), core_->message().c_str());
      }
    }
    last_match_ = stamp;
    last_centre_ = centre;
    const double ms = 1e3*std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count();
    publishStatus(stamp, result, ms);
    publishAligned(*scan, stamp);
  }

  // Back to the odom frame, near and far points removed, thinned out.
  Cloud::Ptr prepare(const sensor_msgs::PointCloud2& message, const Pose4& applied, const Eigen::Vector3d& centre) const {
    Cloud all, kept;
    pcl::fromROSMsg(message, all);
    kept.reserve(all.size());
    const double c = std::cos(applied.yaw), s = std::sin(applied.yaw);
    for (const auto& p : all.points) {
      const double dx = p.x - applied.x, dy = p.y - applied.y;
      const Eigen::Vector3d q(c*dx + s*dy, -s*dx + c*dy, p.z - applied.z);
      const double range = (q - centre).norm();
      if (range >= min_range_ && range <= max_range_) kept.push_back(pcl::PointXYZ(q.x(), q.y(), q.z()));
    }
    Cloud::Ptr thin = voxelFilter(kept, scan_voxel_);
    if (static_cast<int>(thin->size()) <= max_points_) return thin;
    Cloud::Ptr fewer(new Cloud);
    const double stride = static_cast<double>(thin->size())/max_points_;
    for (int i = 0; i < max_points_; ++i) fewer->push_back(thin->points[static_cast<size_t>(i*stride)]);
    return fewer;
  }

  void publishStatus(const ros::Time& stamp, const MatchResult& result, double ms) {
    LocalizationStatus status;
    status.header.stamp = stamp;
    status.header.frame_id = map_frame_;
    status.inlier_ratio = result.inlier_ratio;
    status.rms = result.rms;
    status.degenerate = result.unobservable > 0;
    status.compute_ms = ms;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      status.state = static_cast<uint8_t>(core_->state());
      status.state_name = stateName(core_->state());
      status.message = core_->message();
      status.usable = core_->usable();
      status.blind_distance = core_->blindDistance();
      const Pose4 p = core_->output();
      status.map_to_odom.x = p.x;
      status.map_to_odom.y = p.y;
      status.map_to_odom.theta = p.yaw;
      status.map_to_odom_z = p.z;
    }
    status_publisher_.publish(status);
    if (ms > 1e3/match_rate_)
      ROS_WARN_THROTTLE(10.0, "Matching takes %.0f ms, more than match_rate allows.", ms);
  }

  void publishAligned(const Cloud& scan, const ros::Time& stamp) {
    if (aligned_publisher_.getNumSubscribers() == 0) return;
    Pose4 pose;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      pose = core_->estimate();
    }
    Cloud moved;
    moved.reserve(scan.size());
    for (const auto& p : scan.points) {
      const Eigen::Vector3d q = pose*p.getVector3fMap().cast<double>();
      moved.push_back(pcl::PointXYZ(q.x(), q.y(), q.z()));
    }
    sensor_msgs::PointCloud2 message;
    pcl::toROSMsg(moved, message);
    message.header.stamp = stamp;
    message.header.frame_id = map_frame_;
    aligned_publisher_.publish(message);
  }

  ros::NodeHandle nh_, private_nh_;
  ros::CallbackQueue tf_queue_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  tf2_ros::TransformBroadcaster tf_broadcaster_;

  std::string map_frame_, odom_frame_, base_frame_, lidar_frame_;
  double scan_voxel_ = 0.4, min_range_ = 2.0, max_range_ = 60.0, match_rate_ = 5.0, tf_lead_ = 0.2;
  int max_points_ = 6000;
  MatchConfig match_;
  SearchConfig search_;
  Map map_;

  std::mutex mutex_;   // guards everything up to last_broadcast_
  std::unique_ptr<LocalizationCore> core_;
  Eigen::Vector3d centre_ = Eigen::Vector3d::Zero();
  bool have_centre_ = false;
  ros::Time last_broadcast_;

  ros::Time last_match_;   // scan thread only
  Eigen::Vector3d last_centre_ = Eigen::Vector3d::Zero();

  ros::Publisher status_publisher_, aligned_publisher_, clearing_publisher_;
  ros::Subscriber scan_subscriber_, guess_subscriber_;
  ros::Timer tf_timer_;
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "lidarLocalization");
  LidarLocalization node;
  if (!node.start()) return 1;
  node.spin();
  return 0;
}
