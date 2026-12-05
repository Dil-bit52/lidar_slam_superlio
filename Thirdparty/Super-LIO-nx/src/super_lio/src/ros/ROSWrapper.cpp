
#include "ros/ROSWrapper.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <stdexcept>


using namespace BASIC;

namespace LI2Sup{

void LoadParamFromRos(rclcpp::Node& node)
{
  node.declare_parameter<bool>("lio.map.save_map", false);
  node.get_parameter("lio.map.save_map", g_save_map);

  LOG(INFO) << GREEN << " ---> [Param] map/save_map: "
            << (g_save_map ? "true" : "false") << RESET;

  node.declare_parameter<bool>("lio.map.merge_fragments", true);
  node.get_parameter("lio.map.merge_fragments", g_merge_map_fragments);

  node.declare_parameter<bool>("lio.eva.timer", false);
  node.get_parameter("lio.eva.timer", g_time_eva);

  node.declare_parameter<bool>("lio.map.if_filter", false);
  node.get_parameter("lio.map.if_filter", g_if_filter);

  node.declare_parameter<std::string>("lio.map.save_map_dir", "");
  node.get_parameter("lio.map.save_map_dir", g_save_map_dir);
  if (!std::filesystem::path(g_save_map_dir).is_absolute()) {
    g_save_map_dir = (std::filesystem::path(g_root_dir) / g_save_map_dir).string();
  }

  node.declare_parameter<std::string>("lio.map.map_name", "default");
  node.get_parameter("lio.map.map_name", g_map_name);

  node.declare_parameter<std::string>("lio.map.map_path", "");
  node.get_parameter("lio.map.map_path", g_map_path);

  node.declare_parameter<double>("lio.map.ds_size", 0.5);
  node.get_parameter("lio.map.ds_size", g_map_ds_size);

  node.declare_parameter<int>("lio.map.save_interval", 1);
  node.get_parameter("lio.map.save_interval", g_pcd_save_interval);

  node.declare_parameter<std::string>("lio.ros.lidar_topic", "/lidar");
  node.get_parameter("lio.ros.lidar_topic", g_lidar_topic);

  node.declare_parameter<std::string>("lio.ros.imu_topic", "/imu");
  node.get_parameter("lio.ros.imu_topic", g_imu_topic);

  node.declare_parameter<std::string>("lio.ros.map_frame", "map");
  node.get_parameter("lio.ros.map_frame", g_map_frame);

  node.declare_parameter<std::string>("lio.ros.odom_frame", "odom");
  node.get_parameter("lio.ros.odom_frame", g_odom_frame);

  node.declare_parameter<std::string>("lio.ros.body_frame", g_body_frame);
  node.get_parameter("lio.ros.body_frame", g_body_frame);

  node.declare_parameter<std::string>("lio.ros.lidar_frame", "");
  node.get_parameter("lio.ros.lidar_frame", g_lidar_frame);

  node.declare_parameter<bool>("lio.ros.publish_tf", true);
  node.get_parameter("lio.ros.publish_tf", g_publish_tf);

  node.declare_parameter<int>("lio.ros.output_queue_depth", 128);
  node.get_parameter("lio.ros.output_queue_depth", g_output_queue_depth);

  node.declare_parameter<bool>("lio.ros.imu_reliable", false);
  node.get_parameter("lio.ros.imu_reliable", g_imu_reliable);

  node.declare_parameter<int>("lio.ros.imu_queue_depth", 2000);
  node.get_parameter("lio.ros.imu_queue_depth", g_imu_queue_depth);

  node.declare_parameter<int>("lio.ros.lidar_queue_depth", 64);
  node.get_parameter("lio.ros.lidar_queue_depth", g_lidar_queue_depth);

  node.declare_parameter<int>("lio.sensor.lidar_type", 0);
  node.get_parameter("lio.sensor.lidar_type", g_lidar_type);

  double temp_range_dis;
  node.declare_parameter<double>("lio.sensor.blind", 0.0);
  node.get_parameter("lio.sensor.blind", temp_range_dis);
  g_blind2 = temp_range_dis * temp_range_dis;

  node.declare_parameter<double>("lio.sensor.base_blind", 0.0);
  node.get_parameter("lio.sensor.base_blind", temp_range_dis);
  g_base_blind2 = temp_range_dis > 0.0 ? static_cast<float>(temp_range_dis * temp_range_dis) : 0.0f;

  node.declare_parameter<double>("lio.sensor.maxrange", 100.0);
  node.get_parameter("lio.sensor.maxrange", temp_range_dis);
  g_maxrange2 = temp_range_dis * temp_range_dis;

  node.declare_parameter<int>("lio.sensor.filter_rate", 1);
  node.get_parameter("lio.sensor.filter_rate", g_filter_rate);

  node.declare_parameter<bool>("lio.sensor.enable_downsample", false);
  node.get_parameter("lio.sensor.enable_downsample", g_enable_downsample);

  node.declare_parameter<double>("lio.sensor.voxel_fliter_size", 0.2);
  node.get_parameter("lio.sensor.voxel_fliter_size", g_voxel_fliter_size);

  node.declare_parameter<double>("lio.output.blind", std::sqrt(g_blind2));
  node.get_parameter("lio.output.blind", temp_range_dis);
  g_output_blind2 = temp_range_dis * temp_range_dis;

  node.declare_parameter<int>("lio.init.min_imu_count", 50);
  node.get_parameter("lio.init.min_imu_count", g_init_min_imu_count);

  node.declare_parameter<int>("lio.init.map_init_frames", 4);
  node.get_parameter("lio.init.map_init_frames", g_init_map_init_frames);

  node.declare_parameter<bool>("lio.init.moving_start_enable", false);
  node.get_parameter("lio.init.moving_start_enable", g_init_moving_start_enable);

  node.declare_parameter<double>("lio.init.moving_start_max_gyro_rad_s", 0.02);
  node.get_parameter("lio.init.moving_start_max_gyro_rad_s", g_init_moving_max_gyro_rad_s);

  node.declare_parameter<double>("lio.init.moving_start_max_gyro_std_rad_s", 0.02);
  node.get_parameter("lio.init.moving_start_max_gyro_std_rad_s", g_init_moving_max_gyro_std_rad_s);

  node.declare_parameter<double>("lio.init.moving_start_max_acc_std", 0.15);
  node.get_parameter("lio.init.moving_start_max_acc_std", g_init_moving_max_acc_std);

  node.declare_parameter<double>("lio.init.moving_start_vel_std", 2.0);
  node.get_parameter("lio.init.moving_start_vel_std", g_init_moving_vel_std);

  node.declare_parameter<double>("lio.sensor.gravity_norm", 9.81);
  node.get_parameter("lio.sensor.gravity_norm", g_gravity_norm);

  node.declare_parameter<int>("lio.sensor.imu_type", 0);
  node.get_parameter("lio.sensor.imu_type", g_imu_type);

  node.declare_parameter<double>("lio.sensor.imu_na", 0.0);
  node.get_parameter("lio.sensor.imu_na", g_imu_na);

  node.declare_parameter<double>("lio.sensor.imu_ng", 0.0);
  node.get_parameter("lio.sensor.imu_ng", g_imu_ng);

  node.declare_parameter<double>("lio.sensor.imu_nba", 0.0);
  node.get_parameter("lio.sensor.imu_nba", g_imu_nba);

  node.declare_parameter<double>("lio.sensor.imu_nbg", 0.0);
  node.get_parameter("lio.sensor.imu_nbg", g_imu_nbg);

  // ================= extrinsic =================
  std::vector<double> extrinsic_lidar_imu;
  node.declare_parameter<std::vector<double>>(
      "lio.extrinsic.lidar_imu", std::vector<double>(12, 0.0));
  node.get_parameter("lio.extrinsic.lidar_imu", extrinsic_lidar_imu);

  V3 __t(extrinsic_lidar_imu[0],
         extrinsic_lidar_imu[1],
         extrinsic_lidar_imu[2]);
  std::vector<scalar> r_data(9);
  for (int i = 0; i < 9; ++i) {
    r_data[i] = static_cast<scalar>(extrinsic_lidar_imu[3 + i]);
  }
  M3 __R(r_data.data());
  g_lidar_imu = SE3(__R, __t);
  g_lidar_imu_t_d = Eigen::Vector3d(
      extrinsic_lidar_imu[0], extrinsic_lidar_imu[1], extrinsic_lidar_imu[2]);
  g_lidar_imu_R_d = Eigen::Map<const Eigen::Matrix<double, 3, 3, Eigen::ColMajor>>(
      extrinsic_lidar_imu.data() + 3);

  std::vector<double> extrinsic_odom_robo;
  node.declare_parameter<std::vector<double>>(
      "lio.extrinsic.odom_robo", std::vector<double>(6, 0.0));
  node.get_parameter("lio.extrinsic.odom_robo", extrinsic_odom_robo);

  __t = V3(extrinsic_odom_robo[0],
           extrinsic_odom_robo[1],
           extrinsic_odom_robo[2]);

  auto temp_R =
      Eigen::AngleAxisd(extrinsic_odom_robo[5] * M_PI / 180.0,
                          Eigen::Vector3d::UnitZ()) *
      Eigen::AngleAxisd(extrinsic_odom_robo[4] * M_PI / 180.0,
                          Eigen::Vector3d::UnitY()) *
      Eigen::AngleAxisd(extrinsic_odom_robo[3] * M_PI / 180.0,
                          Eigen::Vector3d::UnitX());

  g_odom_robo_R_d = temp_R.toRotationMatrix().transpose();
  g_odom_robo_t_d = Eigen::Vector3d(
      extrinsic_odom_robo[0], extrinsic_odom_robo[1], extrinsic_odom_robo[2]);
  g_odom_robo.R_ = g_odom_robo_R_d.cast<scalar>();
  g_odom_robo = SE3(g_odom_robo.R_, __t);

  auto temp_R_yaw =
      Eigen::AngleAxisd(extrinsic_odom_robo[5] * M_PI / 180.0,
                        Eigen::Vector3d::UnitZ())
          .toRotationMatrix();
  g_lidar_robo_yaw = temp_R_yaw.cast<scalar>();

  // ================= hash map =================
  node.declare_parameter<int>("lio.hash_map.hash_capacity", 1000000);
  node.get_parameter("lio.hash_map.hash_capacity", g_ivox_capacity);

  node.declare_parameter<double>("lio.hash_map.vox_resolution", 0.5);
  node.get_parameter("lio.hash_map.vox_resolution", g_ivox_resolution);

  // kf
  node.declare_parameter<int>("lio.kf.kf_type", 0);
  node.get_parameter("lio.kf.kf_type", g_kf_type);

  node.declare_parameter<int>("lio.kf.kf_max_iterations", 0);
  node.get_parameter("lio.kf.kf_max_iterations", g_kf_max_iterations);

  node.declare_parameter<bool>("lio.kf.kf_align_gravity", false);
  node.get_parameter("lio.kf.kf_align_gravity", g_kf_align_gravity);

  node.declare_parameter<double>("lio.kf.kf_quit_eps", 0.0);
  node.get_parameter("lio.kf.kf_quit_eps", g_kf_quit_eps);

  // submaps
  node.declare_parameter<double>("lio.submap.submap_resolution", 0.0);
  node.get_parameter("lio.submap.submap_resolution", g_submap_resolution);

  node.declare_parameter<int>("lio.submap.submap_capacity", 0);
  node.get_parameter("lio.submap.submap_capacity", g_submap_capacity);

  // visual
  node.declare_parameter<bool>("lio.output.robot", false);
  node.get_parameter("lio.output.robot", g_2_robot);

  node.declare_parameter<bool>("lio.output.planner", false);
  node.get_parameter("lio.output.planner", g_planner_enable);

  node.declare_parameter<bool>("lio.output.plan_env_world", false);
  node.get_parameter("lio.output.plan_env_world", g_2_plan_env_world);

  node.declare_parameter<bool>("lio.output.plan_env_body", false);
  node.get_parameter("lio.output.plan_env_body", g_2_plan_env_body);

  node.declare_parameter<bool>("lio.output.ml_map", false);
  node.get_parameter("lio.output.ml_map", g_2_ml_map);

  node.declare_parameter<bool>("lio.output.map", false);
  node.get_parameter("lio.output.map", g_visual_map);

  node.declare_parameter<bool>("lio.output.dense", false);
  node.get_parameter("lio.output.dense", g_visual_dense);

  node.declare_parameter<int>("lio.output.pub_step", 0);
  node.get_parameter("lio.output.pub_step", g_pub_step);

  node.declare_parameter<std::string>(
      "lio.output.deskewed_scan_topic", "/super_lio/deskewed_scan");
  node.get_parameter("lio.output.deskewed_scan_topic", g_deskewed_scan_topic);

  node.declare_parameter<std::string>(
      "lio.output.deskewed_scan_source", "localization");
  node.get_parameter("lio.output.deskewed_scan_source", g_output_deskewed_source);

  node.declare_parameter<bool>("lio.output.publish_high_rate_odom", true);
  node.get_parameter("lio.output.publish_high_rate_odom", g_publish_high_rate_odom);

  node.declare_parameter<int>("lio.runtime.tbb_threads", 0);
  node.get_parameter("lio.runtime.tbb_threads", g_tbb_threads);

  // ================= relocation =================
  node.declare_parameter<bool>("lio.relocation.update_map", false);
  node.get_parameter("lio.relocation.update_map", g_update_map);

  node.declare_parameter<bool>("lio.relocation.wait_for_coarse_guess", false);
  node.get_parameter("lio.relocation.wait_for_coarse_guess", g_wait_for_coarse_guess);

  node.declare_parameter<std::string>(
      "lio.relocation.coarse_guess_topic", "/lio/relocation/coarse_guess");
  node.get_parameter("lio.relocation.coarse_guess_topic", g_coarse_guess_topic);

  node.declare_parameter<double>("lio.relocation.coarse_guess_max_age_sec", 2.0);
  node.get_parameter("lio.relocation.coarse_guess_max_age_sec", g_coarse_guess_max_age_sec);

  if (g_coarse_guess_topic.empty()) {
    throw std::invalid_argument("lio.relocation.coarse_guess_topic must not be empty");
  }
  if (!std::isfinite(g_coarse_guess_max_age_sec) ||
      g_coarse_guess_max_age_sec <= 0.0) {
    throw std::invalid_argument(
      "lio.relocation.coarse_guess_max_age_sec must be finite and positive");
  }

  std::vector<double> init_pose;
  node.declare_parameter<std::vector<double>>(
      "lio.relocation.init_pose", std::vector<double>(6, 0.0));
  node.get_parameter("lio.relocation.init_pose", init_pose);

  g_init_px    = init_pose[0];
  g_init_py    = init_pose[1];
  g_init_pz    = init_pose[2];
  g_init_roll  = init_pose[3];
  g_init_pitch = init_pose[4];
  g_init_yaw   = init_pose[5];

  LOG(INFO) << GREEN << " ---> [Params]: Load from ROS2 parameter server."
            << RESET;
}





std::string lidarTypeToString(int type) {
  if (type <= 0 || type >= static_cast<int>(LID_TYPE_NAMES.size())) return "UNKNOWN";
  return LID_TYPE_NAMES[type];
}


inline bool validPoint(double x, double y, double z)
{
  if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z))
    return false;

  double d2 = x * x + y * y + z * z;
  return (d2 > g_output_blind2 && d2 < g_maxrange2);
}


inline double stampToSec(const builtin_interfaces::msg::Time& t)
{
  return static_cast<double>(t.sec) +
         static_cast<double>(t.nanosec) * 1e-9;
}


int64_t ROSWrapper::stampToNs(const builtin_interfaces::msg::Time& stamp)
{
  return static_cast<int64_t>(stamp.sec) * 1000000000LL +
         static_cast<int64_t>(stamp.nanosec);
}


builtin_interfaces::msg::Time ROSWrapper::nsToRosTime(int64_t stamp_ns)
{
  builtin_interfaces::msg::Time t;
  int64_t sec = stamp_ns / 1000000000LL;
  int64_t rem = stamp_ns % 1000000000LL;
  if (rem < 0) {
    rem += 1000000000LL;
    sec -= 1;
  }
  t.sec = static_cast<int32_t>(sec);
  t.nanosec = static_cast<uint32_t>(rem);
  return t;
}


inline builtin_interfaces::msg::Time toRosTime(double t_sec)
{
  const int64_t ns = static_cast<int64_t>(std::llround(t_sec * 1e9));
  return ROSWrapper::nsToRosTime(ns);
}


ROSWrapper::ROSWrapper(const rclcpp::NodeOptions& options, bool enable_io)
: rclcpp::Node("super_lio", options)
{
  LoadParamFromRos(*this);
  LOG(INFO) << GREEN << " ---> Using Lidar type: "
            << lidarTypeToString(g_lidar_type) << RESET;

  msg2uav_.header.frame_id = g_odom_frame;
  path_.header.frame_id = g_odom_frame;

  if (enable_io) {
    setupIO();
  }
}


void ROSWrapper::setupIO(){
  //// input ======================================
  cb_sensor_ = this->create_callback_group(
      rclcpp::CallbackGroupType::MutuallyExclusive);
  cb_lidar_ = this->create_callback_group(
      rclcpp::CallbackGroupType::MutuallyExclusive);
  cb_process_ = this->create_callback_group(
      rclcpp::CallbackGroupType::MutuallyExclusive);
  cb_relocation_ = this->create_callback_group(
      rclcpp::CallbackGroupType::MutuallyExclusive);

  rclcpp::SubscriptionOptions sensor_sub_opt;
  sensor_sub_opt.callback_group = cb_sensor_;
  rclcpp::SubscriptionOptions lidar_sub_opt;
  lidar_sub_opt.callback_group = cb_lidar_;

  auto imu_qos = rclcpp::QoS(rclcpp::KeepLast(std::max(100, g_imu_queue_depth)))
                 .durability_volatile();
  if (g_imu_reliable) {
    imu_qos.reliable();
  } else {
    imu_qos.best_effort();
  }

  auto lidar_qos = rclcpp::QoS(rclcpp::KeepLast(std::max(20, g_lidar_queue_depth)))
                   .reliable()
                   .durability_volatile();
  if (!declare_parameter<bool>("lio.ros.lidar_reliable", true)) {
    lidar_qos.best_effort();
  }

  sub_imu_ = this->create_subscription<sensor_msgs::msg::Imu>(
      g_imu_topic,
      imu_qos,
      std::bind(&ROSWrapper::imuHandler, this, std::placeholders::_1),
      sensor_sub_opt);

  sub_lidar_std_ =
      this->create_subscription<sensor_msgs::msg::PointCloud2>(
          g_lidar_topic,
          lidar_qos,
          std::bind(&ROSWrapper::stdMsgHandler, this, std::placeholders::_1),
          lidar_sub_opt);

  /// output ======================================
  const auto odom_qos = rclcpp::QoS(rclcpp::KeepLast(1))
      .reliable()
      .durability_volatile();
  const bool pub_robot_odom = declare_parameter<bool>("lio.output.publish_robot_odometry", false);
  if (g_publish_high_rate_odom) {
    pub_odom_ = this->create_publisher<nav_msgs::msg::Odometry>(
        "/lio/odom", odom_qos);
    if (pub_robot_odom) {
      pub_robot_odom_ = this->create_publisher<nav_msgs::msg::Odometry>(
          "/lio/robo/odom", odom_qos);
    }
  }

  const int queue_depth = std::max(20, g_output_queue_depth);
  const auto lidar_odom_qos = rclcpp::QoS(rclcpp::KeepLast(queue_depth))
      .reliable()
      .durability_volatile();
  pub_lidar_odom_ = this->create_publisher<nav_msgs::msg::Odometry>(
      "/lio/odom_lidar", lidar_odom_qos);

  const auto deskewed_scan_qos = rclcpp::QoS(rclcpp::KeepLast(queue_depth))
      .reliable()
      .durability_volatile();
  pub_deskewed_scan_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
      g_deskewed_scan_topic, deskewed_scan_qos);

  pub_path_ = this->create_publisher<nav_msgs::msg::Path>(
      "/lio/path", 10);

  pub_cloud_body_ =
    this->create_publisher<sensor_msgs::msg::PointCloud2>(
        "/lio/body_cloud", 10);

  pub_cloud_world_ =
    this->create_publisher<sensor_msgs::msg::PointCloud2>(
        "/lio/cloud_world", 10);

  pub_cloud_world_stamp_ =
    this->create_publisher<std_msgs::msg::Header>(
        "/lio/cloud_world_stamp",
        rclcpp::QoS(5).reliable().durability_volatile());

  pub_relocation_verification_ =
    this->create_publisher<std_msgs::msg::Header>(
        "/lio/relocation/verification",
        rclcpp::QoS(1).reliable().durability_volatile());

  if (g_publish_tf) {
    tf_broadcaster_ =
        std::make_shared<tf2_ros::TransformBroadcaster>(this);
  }
}


void ROSWrapper::imuHandler(const sensor_msgs::msg::Imu::SharedPtr msg){
  ++raw_imu_count_;
  IMUData data;
  data.stamp_ns = stampToNs(msg->header.stamp);
  data.secs = stampToSec(msg->header.stamp);
  data.acc  = V3(msg->linear_acceleration.x,
                 msg->linear_acceleration.y,
                 msg->linear_acceleration.z);
  data.gyr  = V3(msg->angular_velocity.x,
                 msg->angular_velocity.y,
                 msg->angular_velocity.z);

  if (data.secs <= discard_sensor_data_before_.load()) {
    return;
  }

  {
    std::lock_guard<std::mutex> lock(sensor_data_mutex_);
    if (data.secs <= discard_sensor_data_before_.load()) {
      return;
    }
    if (last_timestamp_imu_ns_ >= 0 && data.stamp_ns < last_timestamp_imu_ns_) {
      LOG(WARNING) << "imu loop back, clear buffer";
      imu_buffer_.clear();
      imu_buffer_.push_back(data);
      last_timestamp_imu_ = data.secs;
      last_timestamp_imu_ns_ = data.stamp_ns;
      has_last_synced_imu_ = false;
      // eskf_->Reset();   // todo:
      return;
    }

    imu_buffer_.push_back(data);
    imu_history_.push_back(data);
    constexpr std::size_t kImuHistorySize = 2000;
    while (imu_history_.size() > kImuHistorySize) {
      imu_history_.pop_front();
    }
    last_timestamp_imu_ = data.secs;
    last_timestamp_imu_ns_ = data.stamp_ns;
  }

  if (!pub_odom_ && !tf_broadcaster_) {
    return;
  }

  DynamicState imu_state, robo_state;
  if (!eskf_ || !eskf_->Predict(data, imu_state, robo_state)) {
    return;
  }

  Quat robo_q(robo_state.R);
  robo_q.normalize();

  if (pub_odom_) {
    nav_msgs::msg::Odometry odom;
    odom.header.stamp = msg->header.stamp;
    odom.header.frame_id = g_odom_frame;
    odom.child_frame_id = g_body_frame;
    odom.pose.pose.position.x = robo_state.p(0);
    odom.pose.pose.position.y = robo_state.p(1);
    odom.pose.pose.position.z = robo_state.p(2);
    odom.pose.pose.orientation.x = robo_q.x();
    odom.pose.pose.orientation.y = robo_q.y();
    odom.pose.pose.orientation.z = robo_q.z();
    odom.pose.pose.orientation.w = robo_q.w();

    // SCAN-Planner consumes linear velocity in the odom frame. Preserve the
    // legacy /lio/imu/odom contract while the robot/IMU lever arm is zero.
    odom.twist.twist.linear.x = imu_state.v(0);
    odom.twist.twist.linear.y = imu_state.v(1);
    odom.twist.twist.linear.z = imu_state.v(2);
    odom.twist.twist.angular.x = imu_state.w(0);
    odom.twist.twist.angular.y = imu_state.w(1);
    odom.twist.twist.angular.z = imu_state.w(2);
    pub_odom_->publish(odom);

    if (pub_robot_odom_) {
      const V3 imu_to_robot = -g_odom_robo.R_ * g_odom_robo.t_;
      const V3 world_velocity = imu_state.v + imu_state.R * imu_state.w.cross(imu_to_robot);
      const V3 linear_velocity = robo_state.R.transpose() * world_velocity;
      const V3 angular_velocity = g_odom_robo.R_.transpose() * imu_state.w;
      odom.twist.twist.linear.x = linear_velocity.x();
      odom.twist.twist.linear.y = linear_velocity.y();
      odom.twist.twist.linear.z = linear_velocity.z();
      odom.twist.twist.angular.x = angular_velocity.x();
      odom.twist.twist.angular.y = angular_velocity.y();
      odom.twist.twist.angular.z = angular_velocity.z();
      pub_robot_odom_->publish(odom);
    }
  }

  if (tf_broadcaster_) {
    geometry_msgs::msg::TransformStamped tf_msg;
    tf_msg.header.stamp = msg->header.stamp;
    tf_msg.header.frame_id = g_odom_frame;
    tf_msg.child_frame_id = g_body_frame;
    tf_msg.transform.translation.x = robo_state.p(0);
    tf_msg.transform.translation.y = robo_state.p(1);
    tf_msg.transform.translation.z = robo_state.p(2);
    tf_msg.transform.rotation.x = robo_q.x();
    tf_msg.transform.rotation.y = robo_q.y();
    tf_msg.transform.rotation.z = robo_q.z();
    tf_msg.transform.rotation.w = robo_q.w();
    tf_broadcaster_->sendTransform(tf_msg);
  }

}





void ROSWrapper::stdMsgHandler(const sensor_msgs::msg::PointCloud2::SharedPtr msg){
  ++raw_lidar_count_;
  const int64_t header_ns = stampToNs(msg->header.stamp);
  const double message_time = stampToSec(msg->header.stamp);
  if (message_time <= discard_sensor_data_before_.load() || msg->data.size() < 10) {
    ++empty_lidar_count_;
    return;
  }
  
  LidarData lidar_data;
  lidar_data.ros_time = message_time;
  lidar_data.start_time_ns = header_ns;
  lidar_data.end_time_ns = header_ns;
  lidar_data.frame_id = msg->header.frame_id;
  lidar_data.pc.reset(new pcl::PointCloud<LI2Sup::PointXTZIT>());

  double offset_time = 0.0;
  double max_offset_time = 0.0;

  switch (g_lidar_type) {

  case LID_TYPE::HESAI16:
  {
    pcl::PointCloud<hesai_ros::Point> pl_orig;
    pcl::fromROSMsg(*msg, pl_orig);
    if (pl_orig.empty()) {
      ++empty_lidar_count_;
      return;
    }
    lidar_data.pc->reserve(pl_orig.size() / g_filter_rate + 1);
    const double time_begin = pl_orig.points[0].timestamp;
    lidar_data.start_time = time_begin;
    for(std::size_t i = 0; i < pl_orig.size(); i += g_filter_rate)
    {
      auto& pt = pl_orig.points[i];
      if (!validPoint(pt.x, pt.y, pt.z)) continue;
      offset_time = pt.timestamp - time_begin;
      max_offset_time = std::max(max_offset_time, offset_time);
      lidar_data.pc->emplace_back(
          pt.x, pt.y, pt.z, pt.intensity, offset_time);
    }
    lidar_data.end_time = time_begin + max_offset_time;
    lidar_data.start_time_ns = header_ns + static_cast<int64_t>(std::llround((time_begin - message_time) * 1e9));
    lidar_data.end_time_ns = lidar_data.start_time_ns + static_cast<int64_t>(std::llround(max_offset_time * 1e9));
    break;
  }
  case LID_TYPE::VEL_NCLT:
  {
    pcl::PointCloud<NCLT::Point> pl_orig;
    pcl::fromROSMsg(*msg, pl_orig);
    lidar_data.pc->reserve(pl_orig.size() / g_filter_rate + 1);
    lidar_data.start_time = message_time;
    
    for(std::size_t i = 0; i < pl_orig.size(); i += g_filter_rate){
      auto& pt = pl_orig.points[i];
      if (!validPoint(pt.x, pt.y, pt.z)) continue;
      offset_time = pt.time * 1e-6;
      max_offset_time = std::max(max_offset_time, offset_time);
      lidar_data.pc->emplace_back(
          pt.x, pt.y, pt.z, 1.0, offset_time);
    }
    lidar_data.end_time = lidar_data.start_time + max_offset_time;
    lidar_data.end_time_ns = header_ns + static_cast<int64_t>(std::llround(max_offset_time * 1e9));
    break;
  }
  case LID_TYPE::VELO16:
  case LID_TYPE::VELO32:
  {
    pcl::PointCloud<velodyne_ros::Point> pl_orig;
    pcl::fromROSMsg(*msg, pl_orig);
    lidar_data.pc->reserve(pl_orig.size() / g_filter_rate + 1);
    lidar_data.start_time = message_time;

    for(std::size_t i = 0; i < pl_orig.size(); i += g_filter_rate){
      auto& pt = pl_orig.points[i];
      if (!validPoint(pt.x, pt.y, pt.z)) continue;
      max_offset_time = std::max(max_offset_time, static_cast<double>(pt.time));
      lidar_data.pc->emplace_back(
          pt.x, pt.y, pt.z, pt.intensity, pt.time);
    }
    lidar_data.end_time = lidar_data.start_time + max_offset_time;
    lidar_data.end_time_ns = header_ns + static_cast<int64_t>(std::llround(max_offset_time * 1e9));
    break;
  }
  case OUSTER:
  {
    pcl::PointCloud<ouster_ros::Point> pl_orig;
    pcl::fromROSMsg(*msg, pl_orig);
    lidar_data.pc->reserve(pl_orig.size() / g_filter_rate + 1);
    lidar_data.start_time = message_time;
    uint32_t max_t_ns = 0;

    for(std::size_t i = 0; i < pl_orig.size(); i += g_filter_rate){
      auto& pt = pl_orig.points[i];
      if (!validPoint(pt.x, pt.y, pt.z)) continue;
      max_t_ns = std::max(max_t_ns, pt.t);
      offset_time = pt.t * 1e-9;
      lidar_data.pc->emplace_back(
          pt.x, pt.y, pt.z, pt.intensity, offset_time);
    }
    lidar_data.end_time = lidar_data.start_time + static_cast<double>(max_t_ns) * 1e-9;
    lidar_data.end_time_ns = header_ns + static_cast<int64_t>(max_t_ns);
    break;
  }
  case LID_TYPE::CUSTOM:
  {
    pcl::PointCloud<custom_ros::Point> pl_orig;
    pcl::fromROSMsg(*msg, pl_orig);
    lidar_data.pc->reserve(pl_orig.size() / g_filter_rate + 1);
    lidar_data.start_time = message_time;
    double max_point_time = lidar_data.start_time;
    for(std::size_t i = 0; i < pl_orig.size(); i += g_filter_rate)
    {
      auto& pt = pl_orig.points[i];
      if (!validPoint(pt.x, pt.y, pt.z) || !std::isfinite(pt.timestamp)) continue;
      lidar_data.start_time = std::min(lidar_data.start_time, pt.timestamp);
      max_point_time = std::max(max_point_time, pt.timestamp);
      lidar_data.pc->emplace_back(
          pt.x, pt.y, pt.z, pt.intensity, pt.timestamp);
    }
    for (auto& pt : lidar_data.pc->points) {
      pt.offset_time -= lidar_data.start_time;
    }
    lidar_data.end_time = max_point_time;
    lidar_data.start_time_ns =
      header_ns + static_cast<int64_t>(std::llround((lidar_data.start_time - message_time) * 1e9));
    lidar_data.end_time_ns =
      header_ns + static_cast<int64_t>(std::llround((max_point_time - message_time) * 1e9));
    break;
  }
  case LID_TYPE::NCLT_NS:
  {
    int x_off = -1, y_off = -1, z_off = -1, i_off = -1, t_off = -1;
    uint8_t x_type = 0, y_type = 0, z_type = 0, i_type = 0, t_type = 0;
    for (const auto& f : msg->fields) {
      if (f.name == "x") { x_off = static_cast<int>(f.offset); x_type = f.datatype; }
      else if (f.name == "y") { y_off = static_cast<int>(f.offset); y_type = f.datatype; }
      else if (f.name == "z") { z_off = static_cast<int>(f.offset); z_type = f.datatype; }
      else if (f.name == "intensity") { i_off = static_cast<int>(f.offset); i_type = f.datatype; }
      else if (f.name == "t") { t_off = static_cast<int>(f.offset); t_type = f.datatype; }
    }
    const bool layout_ok =
        (x_off >= 0 && x_type == sensor_msgs::msg::PointField::FLOAT32) &&
        (y_off >= 0 && y_type == sensor_msgs::msg::PointField::FLOAT32) &&
        (z_off >= 0 && z_type == sensor_msgs::msg::PointField::FLOAT32) &&
        (t_off >= 0 && t_type == sensor_msgs::msg::PointField::UINT32) &&
        (msg->point_step > 0);
    if (!layout_ok) {
      LOG(ERROR) << "NCLT_NS PointCloud2 layout mismatch: require FLOAT32 x/y/z and UINT32 t (point_step="
                 << msg->point_step << ")";
      ++empty_lidar_count_;
      return;
    }
    const bool has_intensity_f32 =
        (i_off >= 0 && i_type == sensor_msgs::msg::PointField::FLOAT32 &&
         static_cast<std::size_t>(i_off) + sizeof(float) <= msg->point_step);
    const std::size_t n_pts =
        static_cast<std::size_t>(msg->width) * static_cast<std::size_t>(msg->height);
    const std::size_t step = static_cast<std::size_t>(msg->point_step);
    const std::size_t max_off = static_cast<std::size_t>(
        std::max({x_off, y_off, z_off, t_off})) + sizeof(uint32_t);
    if (n_pts == 0 || step < max_off || msg->data.size() < n_pts * step) {
      ++empty_lidar_count_;
      return;
    }

    const int stride = std::max(1, g_filter_rate);
    lidar_data.pc->reserve(n_pts / stride + 1);
    lidar_data.start_time = message_time;
    uint32_t max_t_ns = 0;
    const uint8_t* raw = msg->data.data();

    for (std::size_t idx = 0; idx < n_pts; idx += static_cast<std::size_t>(stride)) {
      const uint8_t* ptr = raw + idx * step;
      float x = 0.0f, y = 0.0f, z = 0.0f, intensity = 1.0f;
      uint32_t t_ns = 0;
      std::memcpy(&x, ptr + x_off, sizeof(float));
      std::memcpy(&y, ptr + y_off, sizeof(float));
      std::memcpy(&z, ptr + z_off, sizeof(float));
      std::memcpy(&t_ns, ptr + t_off, sizeof(uint32_t));
      if (has_intensity_f32) {
        std::memcpy(&intensity, ptr + i_off, sizeof(float));
        if (!std::isfinite(intensity)) {
          intensity = 0.0f;
        }
      }
      if (!validPoint(x, y, z)) continue;
      if (t_ns > 2000000000U) {
        continue;
      }
      if (t_ns > max_t_ns) {
        max_t_ns = t_ns;
      }
      offset_time = static_cast<double>(t_ns) * 1e-9;
      lidar_data.pc->emplace_back(x, y, z, intensity, offset_time);
    }
    lidar_data.end_time = lidar_data.start_time + static_cast<double>(max_t_ns) * 1e-9;
    lidar_data.end_time_ns = header_ns + static_cast<int64_t>(max_t_ns);
    break;
  }
  default:
    return;
  }

  if (lidar_data.pc->empty()) {
    ++empty_lidar_count_;
    return;
  }

  {
    std::lock_guard<std::mutex> lock(sensor_data_mutex_);
    if (message_time <= discard_sensor_data_before_.load()) {
      return;
    }
    lidar_buffer_.push_back(lidar_data);
    lidar_history_.push_back(std::move(lidar_data));
    constexpr std::size_t kLidarHistorySize = 100;
    while (lidar_history_.size() > kLidarHistorySize) {
      lidar_history_.pop_front();
    }
    while (!imu_history_.empty() && !lidar_history_.empty() &&
           imu_history_.front().secs < lidar_history_.front().start_time - 0.1) {
      imu_history_.pop_front();
    }
  }
}


bool ROSWrapper::sync_measure(MeasureGroup& meas){
  std::lock_guard<std::mutex> lock(sensor_data_mutex_);

  if (lidar_buffer_.empty() || imu_buffer_.empty()) {
    return false;
  }

  if (!lidar_pushed_) {
    meas.lidar = lidar_buffer_.front();
    lidar_pushed_ = true;
  }

  const int64_t end_time_ns = meas.lidar.end_time_ns;
  if (last_timestamp_lidar_ns_ >= 0 && last_timestamp_lidar_ns_ >= end_time_ns) {
    ++dropped_out_of_order_lidar_count_;
    lidar_buffer_.pop_front();
    lidar_pushed_ = false;
    return false;
  }

  if (last_timestamp_imu_ns_ < end_time_ns) {
    return false;
  }

  meas.imu.clear();
  while (!imu_buffer_.empty() && imu_buffer_.front().stamp_ns <= end_time_ns) {
    meas.imu.push_back(imu_buffer_.front());
    imu_buffer_.pop_front();
  }

  const bool exact_end_hit =
      !meas.imu.empty() && meas.imu.back().stamp_ns == end_time_ns;
  if (!exact_end_hit) {
    if (imu_buffer_.empty()) {
      ++dropped_unbracketed_lidar_count_;
      lidar_buffer_.pop_front();
      lidar_pushed_ = false;
      return false;
    }
    const IMUData* left_imu = nullptr;
    if (!meas.imu.empty()) {
      left_imu = &meas.imu.back();
    } else if (has_last_synced_imu_ && last_synced_imu_.stamp_ns < end_time_ns) {
      left_imu = &last_synced_imu_;
    } else {
      ++dropped_unbracketed_lidar_count_;
      LOG(WARNING) << "Dropping LiDAR scan at end_time_ns=" << end_time_ns
                   << " with no preceding IMU sample for end interpolation.";
      lidar_buffer_.pop_front();
      lidar_pushed_ = false;
      return false;
    }

    const IMUData& right_imu = imu_buffer_.front();
    const int64_t denom_ns = right_imu.stamp_ns - left_imu->stamp_ns;
    const double alpha = denom_ns > 0
        ? static_cast<double>(end_time_ns - left_imu->stamp_ns) /
              static_cast<double>(denom_ns)
        : 0.0;
    const scalar w_right = static_cast<scalar>(std::clamp(alpha, 0.0, 1.0));
    const scalar w_left = static_cast<scalar>(1.0) - w_right;

    IMUData interp_imu;
    interp_imu.stamp_ns = end_time_ns;
    interp_imu.secs = stampToSec(nsToRosTime(end_time_ns));
    interp_imu.acc = w_left * left_imu->acc + w_right * right_imu.acc;
    interp_imu.gyr = w_left * left_imu->gyr + w_right * right_imu.gyr;
    meas.imu.push_back(interp_imu);
  }

  last_synced_imu_ = meas.imu.back();
  has_last_synced_imu_ = true;
  last_timestamp_lidar_ = meas.lidar.end_time;
  last_timestamp_lidar_ns_ = end_time_ns;
  lidar_buffer_.pop_front();
  lidar_pushed_ = false;
  return true;
}


void ROSWrapper::pub_lidar_odom(const NavState& state){
  if (!pub_lidar_odom_) return;

  const Eigen::Matrix3d R_O_I = state.R.R_.cast<double>();
  const Eigen::Vector3d t_O_I = state.p.cast<double>();
  const Eigen::Vector3d robo_position_d =
      R_O_I * (-g_odom_robo_R_d * g_odom_robo_t_d) + t_O_I;
  const Eigen::Matrix3d robo_rotation_d = R_O_I * g_odom_robo_R_d;
  Eigen::Quaterniond robo_quat(robo_rotation_d);
  robo_quat.normalize();
  const V3 robo_position = robo_position_d.cast<scalar>();

  nav_msgs::msg::Odometry odom;
  odom.header.frame_id = g_odom_frame;
  odom.child_frame_id = g_body_frame;
  odom.header.stamp = state.stamp_ns > 0
      ? nsToRosTime(state.stamp_ns)
      : toRosTime(state.timestamp);
  odom.pose.pose.position.x = robo_position_d[0];
  odom.pose.pose.position.y = robo_position_d[1];
  odom.pose.pose.position.z = robo_position_d[2];
  odom.pose.pose.orientation.x = robo_quat.x();
  odom.pose.pose.orientation.y = robo_quat.y();
  odom.pose.pose.orientation.z = robo_quat.z();
  odom.pose.pose.orientation.w = robo_quat.w();

  // This velocity is expressed in the odom frame, matching the existing
  // SCAN-Planner contract. A non-zero robot/IMU lever arm needs a dedicated
  // robot-origin velocity calculation.
  odom.twist.twist.linear.x = state.v[0];
  odom.twist.twist.linear.y = state.v[1];
  odom.twist.twist.linear.z = state.v[2];
  pub_lidar_odom_->publish(odom);

  if(g_2_robot){
    static auto pub_msg2uav_ = this->create_publisher<geometry_msgs::msg::PoseStamped>(
        "/mavros/vision_pose/pose", 10);
    msg2uav_.header.stamp = odom.header.stamp;
    msg2uav_.pose.position.x = robo_position_d[0];
    msg2uav_.pose.position.y = robo_position_d[1];
    msg2uav_.pose.position.z = robo_position_d[2];
    msg2uav_.pose.orientation.w = robo_quat.w();
    msg2uav_.pose.orientation.x = robo_quat.x();
    msg2uav_.pose.orientation.y = robo_quat.y();
    msg2uav_.pose.orientation.z = robo_quat.z();
    pub_msg2uav_->publish(msg2uav_);
  }

  if((last_path_point_ - robo_position).norm() > 0.1)
  {
    path_.header.stamp = odom.header.stamp;
    geometry_msgs::msg::PoseStamped point;
    point.pose = odom.pose.pose;
    path_.poses.push_back(point);
    pub_path_->publish(path_);
    last_path_point_ = robo_position;
  }
}


void ROSWrapper::pub_deskewed_scan(const FrameOutput& frame){
  if (!pub_deskewed_scan_ || !frame.lidar_cloud) return;
  sensor_msgs::msg::PointCloud2 cloud;
  pcl::toROSMsg(*frame.lidar_cloud, cloud);
  cloud.header.frame_id = frame.lidar_frame;
  cloud.header.stamp = frame.stamp_ns > 0
      ? nsToRosTime(frame.stamp_ns)
      : toRosTime(frame.timestamp);
  pub_deskewed_scan_->publish(cloud);
}


void ROSWrapper::pub_cloud_body(const CloudPtr& pc, double time){
  if (!pub_cloud_body_) return;
  sensor_msgs::msg::PointCloud2 cloud;
  pcl::toROSMsg(*pc, cloud);
  cloud.header.frame_id = g_body_frame;
  cloud.header.stamp = toRosTime(time);
  pub_cloud_body_->publish(cloud);
}


void ROSWrapper::pub_cloud_world(const CloudPtr& pc, double time){
  if (!pub_cloud_world_) return;
  sensor_msgs::msg::PointCloud2 cloud;
  pcl::toROSMsg(*pc, cloud);
  cloud.header.frame_id = g_odom_frame;
  cloud.header.stamp = toRosTime(time);
  pub_cloud_world_->publish(cloud);
  pub_cloud_world_stamp_->publish(cloud.header);
}


void ROSWrapper::pub_cloud2planner(const CloudPtr& pc, double time){
  static auto pub_cloud2robot_ =
    this->create_publisher<sensor_msgs::msg::PointCloud2>(
        "/lio/robo/cloud_world", 10);
  sensor_msgs::msg::PointCloud2 cloud;
  pcl::toROSMsg(*pc, cloud);
  cloud.header.frame_id = g_odom_frame;
  cloud.header.stamp = toRosTime(time);
  pub_cloud2robot_->publish(cloud);
}


void ROSWrapper::pub_cloud_body_pose(const CloudPtr& pc, 
  const NavState& state)
{
  static auto pub_cloud_body_pose_ =
    this->create_publisher<super_lio::msg::CloudPose>(
        "/lio/body/cloud_pose", 10);
  super_lio::msg::CloudPose cloud_pose;
  pcl::toROSMsg(*pc, cloud_pose.cloud);
  cloud_pose.cloud.header.stamp = toRosTime(state.timestamp); 
  cloud_pose.pose.position.x = state.p[0];
  cloud_pose.pose.position.y = state.p[1];
  cloud_pose.pose.position.z = state.p[2];
  V4 temp_q = state.R.coeffs();
  cloud_pose.pose.orientation.x = temp_q[0];
  cloud_pose.pose.orientation.y = temp_q[1];
  cloud_pose.pose.orientation.z = temp_q[2];
  cloud_pose.pose.orientation.w = temp_q[3];

  pub_cloud_body_pose_->publish(cloud_pose);
}


void ROSWrapper::pub_cloud_world_pose(const CloudPtr& pc, 
   const NavState& state)
{
  static auto pub_cloud_world_pose_ =
    this->create_publisher<super_lio::msg::CloudPose>(
        "/lio/world/cloud_pose", 10);
  super_lio::msg::CloudPose cloud_pose;
  pcl::toROSMsg(*pc, cloud_pose.cloud);
  cloud_pose.cloud.header.stamp = toRosTime(state.timestamp);  
  cloud_pose.pose.position.x = state.p[0];
  cloud_pose.pose.position.y = state.p[1];
  cloud_pose.pose.position.z = state.p[2];
  V4 temp_q = state.R.coeffs();
  cloud_pose.pose.orientation.x = temp_q[0];
  cloud_pose.pose.orientation.y = temp_q[1];
  cloud_pose.pose.orientation.z = temp_q[2];
  cloud_pose.pose.orientation.w = temp_q[3];
  pub_cloud_world_pose_->publish(cloud_pose);
}


void ROSWrapper::pub_processing_time(double time, 
  double current_time, double mean_time, double std_time)
{
  static auto pub_processing_time_ =
    this->create_publisher<geometry_msgs::msg::PoseStamped>(
        "/lio/processing_time", 10);
  geometry_msgs::msg::PoseStamped msg;
  msg.header.stamp = toRosTime(time);
  msg.pose.position.x = current_time;
  msg.pose.position.y = mean_time;
  msg.pose.position.z = std_time;
  pub_processing_time_->publish(msg);
}


void ROSWrapper::set_global_map(const BASIC::CloudPtr& global_map){
  pcl::toROSMsg(*global_map, global_map_msg_);
  global_map_msg_.header.frame_id = g_map_frame;

  static auto global_map_pub =
    this->create_publisher<sensor_msgs::msg::PointCloud2>(
          "/lio/global_map", 10);

  static auto global_map_timer =
    this->create_wall_timer(
      std::chrono::seconds(1),
      [this]() {
        static int count = -1;
        static int publish_interval = 1;

        count++;
        if (count % publish_interval != 0) {
          return;
        }

        count = 0;
        publish_interval++;
        if (publish_interval > 10) {
          publish_interval = 10;
        }
        global_map_msg_.header.stamp = this->now();
        global_map_pub->publish(global_map_msg_);
      });
}


bool ROSWrapper::tryLatchCoarseGuess(
  const geometry_msgs::msg::PoseStamped::SharedPtr& msg,
  BASIC::SE3& init_pose,
  bool& flg_get_init_guess,
  bool& initial_guess_ready,
  LidarData& matched_lidar,
  bool& matched_lidar_ready)
{
  if (coarse_guess_latched_ || initial_guess_ready) {
    return true;
  }
  if (msg->header.frame_id != g_map_frame &&
      msg->header.frame_id != g_odom_frame) {
    LOG(ERROR) << RED
               << " ---> BBS coarse guess frame must be " << g_map_frame
               << " or " << g_odom_frame << ", got: "
               << msg->header.frame_id << RESET;
    return true;
  }

  constexpr double kMaxFutureStampSec = 0.1;
  const double stamp = stampToSec(msg->header.stamp);
  const double now = this->get_clock()->now().seconds();
  const double age = now - stamp;
  if (!std::isfinite(stamp) || stamp <= 0.0 ||
      !std::isfinite(age) || age < -kMaxFutureStampSec ||
      age > g_coarse_guess_max_age_sec) {
    LOG(ERROR) << RED
               << " ---> Rejecting BBS coarse guess outside time window, age: "
               << age << " s" << RESET;
    return true;
  }

  constexpr double kMaxScanStampDeltaSec = 0.02;
  std::lock_guard<std::mutex> lock(sensor_data_mutex_);
  if (lidar_history_.empty() ||
      stamp > lidar_history_.back().ros_time + kMaxScanStampDeltaSec) {
    return false;
  }

  auto matched_it = std::min_element(
    lidar_history_.begin(), lidar_history_.end(),
    [stamp](const LidarData& lhs, const LidarData& rhs) {
      return std::abs(lhs.ros_time - stamp) <
             std::abs(rhs.ros_time - stamp);
    });
  if (std::abs(matched_it->ros_time - stamp) > kMaxScanStampDeltaSec) {
    LOG(ERROR) << RED
               << " ---> No LiDAR scan matches BBS source stamp: " << stamp
               << ", history range: [" << lidar_history_.front().ros_time
               << ", " << lidar_history_.back().ros_time << "]"
               << RESET;
    return true;
  }

  const auto& pose = msg->pose;
  const double norm = std::sqrt(
    pose.orientation.x * pose.orientation.x +
    pose.orientation.y * pose.orientation.y +
    pose.orientation.z * pose.orientation.z +
    pose.orientation.w * pose.orientation.w);
  if (!std::isfinite(pose.position.x) ||
      !std::isfinite(pose.position.y) ||
      !std::isfinite(pose.position.z) ||
      !std::isfinite(norm) || std::abs(norm - 1.0) > 1e-3) {
    LOG(ERROR) << RED
               << " ---> Invalid BBS coarse guess or non-unit quaternion, norm: "
               << norm << RESET;
    return true;
  }

  Quat map_lidar_q(
    pose.orientation.w / norm,
    pose.orientation.x / norm,
    pose.orientation.y / norm,
    pose.orientation.z / norm);
  const BASIC::SE3 map_lidar(
    SO3(map_lidar_q.toRotationMatrix()),
    V3(pose.position.x, pose.position.y, pose.position.z));
  const double map_lidar_yaw =
    std::atan2(map_lidar.R_(1, 0), map_lidar.R_(0, 0));
  // g_lidar_imu maps LiDAR coordinates into the IMU frame.
  // The BBS pose is T_map_lidar, so T_map_body is:
  // T_map_lidar * inverse(T_imu_lidar). Roll/pitch and z are
  // discarded only after this lever-arm conversion.
  const BASIC::SE3 map_body = map_lidar * g_lidar_imu.inverse();
  const double yaw = std::atan2(map_body.R_(1, 0), map_body.R_(0, 0));
  const M3 yaw_rotation =
    Eigen::AngleAxis<scalar>(yaw, V3::UnitZ()).toRotationMatrix();
  const V3 translation = map_body.t_;

  init_pose = BASIC::SE3(SO3(yaw_rotation), translation);
  matched_lidar = *matched_it;
  matched_lidar_ready = true;
  flg_get_init_guess = true;
  initial_guess_ready = true;
  coarse_guess_latched_ = true;
  coarse_guess_source_time_ = stamp;

  LOG(INFO) << GREEN
            << " ---> Relocation pose chain: T_map_lidar xyz="
            << map_lidar.t_.transpose() << " yaw_deg="
            << map_lidar_yaw * 180.0 / M_PI
            << "; T_map_body_full xyz=" << map_body.t_.transpose()
            << " yaw_deg=" << yaw * 180.0 / M_PI
            << "; yaw-only init xyz=" << translation.transpose()
            << " yaw_deg=" << yaw * 180.0 / M_PI
            << " matched scan dt: "
            << std::abs(matched_lidar.ros_time - stamp) << " s" << RESET;
  if (msg->header.frame_id == g_map_frame) {
    LOG(INFO) << GREEN
              << " ---> Using identity map -> odom convention for BBS coordinates"
              << RESET;
  }
  return true;
}


void ROSWrapper::set_initial_data(
  BASIC::SE3& init_pose,
  bool& flg_get_init_guess,
  bool& initial_guess_ready,
  LidarData& matched_lidar,
  bool& matched_lidar_ready,
  bool flg_finish_init)
{
  rclcpp::SubscriptionOptions initial_pose_options;
  initial_pose_options.callback_group = cb_relocation_;

  if (!sub_initial_pose_) {
    sub_initial_pose_ =
      this->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
        "/initialpose", rclcpp::QoS(1).reliable().durability_volatile(),
        [this, &init_pose, &flg_get_init_guess, &initial_guess_ready](
          const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg)
        {
          if (msg->header.frame_id != g_map_frame &&
              msg->header.frame_id != g_odom_frame) {
            LOG(ERROR) << RED
                       << " ---> Initial pose frame must be " << g_map_frame << " or " << g_odom_frame << ", got: "
                       << msg->header.frame_id << RESET;
            return;
          }

          const auto& pose = msg->pose.pose;
          const double norm = std::sqrt(
            pose.orientation.x * pose.orientation.x +
            pose.orientation.y * pose.orientation.y +
            pose.orientation.z * pose.orientation.z +
            pose.orientation.w * pose.orientation.w);
          if (!std::isfinite(pose.position.x) ||
              !std::isfinite(pose.position.y) ||
              !std::isfinite(norm) || norm < 1e-6) {
            LOG(ERROR) << RED << " ---> Invalid manual initial pose" << RESET;
            return;
          }

          V3 init_translation(pose.position.x, pose.position.y, 0.0);
          Quat init_rotation(
            pose.orientation.w / norm,
            pose.orientation.x / norm,
            pose.orientation.y / norm,
            pose.orientation.z / norm);
          init_pose = BASIC::SE3(
            SO3(init_rotation.toRotationMatrix()), init_translation);
          flg_get_init_guess = true;
          initial_guess_ready = true;
          coarse_guess_latched_ = true;

          LOG(INFO) << YELLOW
                    << " ---> GET manual initial guess: "
                    << init_translation.transpose() << RESET;
        },
        initial_pose_options);
  }

  if (g_wait_for_coarse_guess && !sub_coarse_guess_) {
    sub_coarse_guess_ =
      this->create_subscription<geometry_msgs::msg::PoseStamped>(
        g_coarse_guess_topic,
        rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local(),
        [this, &init_pose, &flg_get_init_guess, &initial_guess_ready,
         &matched_lidar, &matched_lidar_ready](
          const geometry_msgs::msg::PoseStamped::SharedPtr msg)
        {
          if (coarse_guess_latched_ || initial_guess_ready) {
            LOG(WARNING) << YELLOW
                         << " ---> Ignoring duplicate or late BBS coarse guess"
                         << RESET;
            return;
          }

          pending_coarse_guess_ = msg;
          if (tryLatchCoarseGuess(
                pending_coarse_guess_, init_pose, flg_get_init_guess,
                initial_guess_ready, matched_lidar, matched_lidar_ready)) {
            pending_coarse_guess_.reset();
            return;
          }

          LOG(WARNING) << YELLOW
                       << " ---> BBS source scan is still being converted; "
                       << "deferring coarse guess"
                       << RESET;
          if (!coarse_guess_retry_timer_) {
            coarse_guess_retry_timer_ = this->create_wall_timer(
              std::chrono::milliseconds(10),
              [this, &init_pose, &flg_get_init_guess, &initial_guess_ready,
               &matched_lidar, &matched_lidar_ready]() {
                if (!pending_coarse_guess_) {
                  coarse_guess_retry_timer_->cancel();
                  return;
                }
                if (tryLatchCoarseGuess(
                      pending_coarse_guess_, init_pose, flg_get_init_guess,
                      initial_guess_ready, matched_lidar,
                      matched_lidar_ready)) {
                  pending_coarse_guess_.reset();
                  coarse_guess_retry_timer_->cancel();
                }
              },
              cb_relocation_);
          }
        },
        initial_pose_options);
    LOG(INFO) << YELLOW
              << " ---> Waiting for BBS coarse guess on "
              << g_coarse_guess_topic << RESET;
  }

  if (flg_finish_init) {
    sub_initial_pose_.reset();
    sub_coarse_guess_.reset();
    pending_coarse_guess_.reset();
    if (coarse_guess_retry_timer_) {
      coarse_guess_retry_timer_->cancel();
      coarse_guess_retry_timer_.reset();
    }
  }
}

void ROSWrapper::report_relocation_verification(bool accepted)
{
  std_msgs::msg::Header msg;
  msg.stamp = toRosTime(coarse_guess_source_time_);
  msg.frame_id = accepted ? "accepted" : "rejected";
  if (!accepted) {
    coarse_guess_latched_ = false;
  }
  pub_relocation_verification_->publish(msg);
  if (!accepted) {
    coarse_guess_source_time_ = -1.0;
  }
}

double ROSWrapper::replay_sensor_data_after(double timestamp)
{
  std::lock_guard<std::mutex> lock(sensor_data_mutex_);

  std::deque<IMUData> replay_imu;
  auto imu_it = std::lower_bound(
    imu_history_.begin(), imu_history_.end(), timestamp,
    [](const IMUData& imu, double time) { return imu.secs < time; });
  if (imu_it != imu_history_.begin()) {
    replay_imu.push_back(*std::prev(imu_it));
  }
  replay_imu.insert(replay_imu.end(), imu_it, imu_history_.end());

  std::deque<LidarData> replay_lidar;
  for (const auto& lidar : lidar_history_) {
    if (lidar.end_time > timestamp) {
      replay_lidar.push_back(lidar);
    }
  }

  imu_buffer_ = std::move(replay_imu);
  lidar_buffer_ = std::move(replay_lidar);
  lidar_pushed_ = false;
  last_timestamp_lidar_ = timestamp;
  last_timestamp_lidar_ns_ = static_cast<int64_t>(std::llround(timestamp * 1e9));
  last_timestamp_imu_ =
    imu_history_.empty() ? -1.0 : imu_history_.back().secs;
  last_timestamp_imu_ns_ =
    imu_history_.empty() ? -1 : imu_history_.back().stamp_ns;
  has_last_synced_imu_ = false;
  discard_sensor_data_before_.store(-1.0);

  LOG(INFO) << YELLOW
            << " ---> Replaying sensor data after relocation source time: "
            << timestamp << ", IMU samples: " << imu_buffer_.size()
            << ", LiDAR frames: " << lidar_buffer_.size() << RESET;
  return timestamp;
}

} // namespace END.
