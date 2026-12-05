
#ifndef ROSWRAPPER_HPP_
#define ROSWRAPPER_HPP_

#include <atomic>
#include <map>
#include <mutex>
#include <tuple>
#include <deque>
#include <vector>
#include <execution>

#include <pcl/point_types.h>
#include <pcl/point_cloud.h>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/callback_group.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/msg/transform_stamped.hpp>

#include <sensor_msgs/msg/imu.hpp>
#include <nav_msgs/msg/path.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/header.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <pcl_conversions/pcl_conversions.h>

/// msgs
#include "super_lio/msg/cloud_pose.hpp"
#include "super_lio/msg/cloud_pose2.hpp"


#include "lio/params.h"
#include "basic/alias.h"
#include "basic/logs.h"
#include "basic/Manifold.h"
#include "common/ds.h"

#include "lio/ESKF.h"
#include "OctVoxMap/OctVoxMap.hpp"


namespace LI2Sup{

void LoadParamFromRos(rclcpp::Node& node);



class ROSWrapper : public rclcpp::Node {
public:
  explicit ROSWrapper(
    const rclcpp::NodeOptions& options = rclcpp::NodeOptions(), bool enable_io = true);
  ~ROSWrapper(){};
  using Ptr = std::shared_ptr<ROSWrapper>;
  bool sync_measure(MeasureGroup&);
  void pushImu(const sensor_msgs::msg::Imu::SharedPtr& msg) { imuHandler(msg); }
  void pushLidar(const sensor_msgs::msg::PointCloud2::SharedPtr& msg) { stdMsgHandler(msg); }

  void setESKF(ESKF::Ptr& eskf) { eskf_ = eskf;}

  void clear(){
    std::lock_guard<std::mutex> lock(sensor_data_mutex_);
    lidar_buffer_.clear();
    lidar_history_.clear();
    imu_buffer_.clear();
    imu_history_.clear();
    lidar_pushed_ = false;
    last_timestamp_imu_ = -1.0;
    last_timestamp_imu_ns_ = -1;
    last_timestamp_lidar_ = -1.0;
    last_timestamp_lidar_ns_ = -1;
    has_last_synced_imu_ = false;
  }

  std::size_t pendingLidarCount() {
    std::lock_guard<std::mutex> lock(sensor_data_mutex_);
    return lidar_buffer_.size();
  }
  std::size_t droppedOutOfOrderLidarCount() const { return dropped_out_of_order_lidar_count_; }
  std::size_t droppedUnbracketedLidarCount() const { return dropped_unbracketed_lidar_count_; }
  std::size_t rawImuCount() const { return raw_imu_count_; }
  std::size_t rawLidarCount() const { return raw_lidar_count_; }
  std::size_t emptyLidarCount() const { return empty_lidar_count_; }

  static builtin_interfaces::msg::Time nsToRosTime(int64_t stamp_ns);
  static int64_t stampToNs(const builtin_interfaces::msg::Time& stamp);

  void pub_lidar_odom(const NavState&);
  void pub_deskewed_scan(const FrameOutput& frame);
  void pub_cloud_body(const BASIC::CloudPtr& pc, double time);
  void pub_cloud_world(const BASIC::CloudPtr& pc, double time);
  void pub_cloud2planner(const BASIC::CloudPtr& pc, double time);
  void pub_cloud_world_pose(const BASIC::CloudPtr& pc, 
                            const NavState& state);
  void pub_cloud_body_pose(const BASIC::CloudPtr& pc, 
                           const NavState& state);
  void pub_cloud_body_pose( const BASIC::VV3& pc_body,
                            const NavState& state);  
  void pub_processing_time(double time, double current_time, double mean_time, double std_time);

  void set_global_map(const BASIC::CloudPtr& global_map);

  void set_initial_data(
    BASIC::SE3& init_pose,
    bool& flg_get_init_guess,
    bool& initial_guess_ready,
    LidarData& matched_lidar,
    bool& matched_lidar_ready,
    bool flg_finish_init = false);
  double replay_sensor_data_after(double timestamp);
  void report_relocation_verification(bool accepted);

  rclcpp::CallbackGroup::SharedPtr getSensorCallbackGroup() {
    return cb_sensor_;
  }
  rclcpp::CallbackGroup::SharedPtr getProcessCallbackGroup() {
    return cb_process_;
  }

private:
  void imuHandler(const sensor_msgs::msg::Imu::SharedPtr msg);
  void stdMsgHandler(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
  bool tryLatchCoarseGuess(
    const geometry_msgs::msg::PoseStamped::SharedPtr& msg,
    BASIC::SE3& init_pose,
    bool& flg_get_init_guess,
    bool& initial_guess_ready,
    LidarData& matched_lidar,
    bool& matched_lidar_ready);

  void setupParams();
  void setupIO();

private:
  rclcpp::CallbackGroup::SharedPtr cb_sensor_;
  rclcpp::CallbackGroup::SharedPtr cb_lidar_;
  rclcpp::CallbackGroup::SharedPtr cb_process_;
  rclcpp::CallbackGroup::SharedPtr cb_relocation_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_lidar_std_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr sub_initial_pose_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_coarse_guess_;
  rclcpp::TimerBase::SharedPtr coarse_guess_retry_timer_;
  geometry_msgs::msg::PoseStamped::SharedPtr pending_coarse_guess_;
  bool coarse_guess_latched_ = false;
  double coarse_guess_source_time_ = -1.0;

  std::deque<IMUData>   imu_buffer_;
  std::deque<IMUData>   imu_history_;
  std::deque<LidarData> lidar_buffer_;
  std::deque<LidarData> lidar_history_;
  std::mutex sensor_data_mutex_;
  bool lidar_pushed_ = false;
  double last_timestamp_imu_ = -1.0;
  int64_t last_timestamp_imu_ns_ = -1;
  double last_timestamp_lidar_ = -1.0;
  int64_t last_timestamp_lidar_ns_ = -1;
  IMUData last_synced_imu_;
  bool has_last_synced_imu_ = false;
  std::size_t dropped_out_of_order_lidar_count_ = 0;
  std::size_t dropped_unbracketed_lidar_count_ = 0;
  std::size_t raw_imu_count_ = 0;
  std::size_t raw_lidar_count_ = 0;
  std::size_t empty_lidar_count_ = 0;
  std::atomic<double> discard_sensor_data_before_{-1.0};

  ESKF::Ptr eskf_{nullptr};

  nav_msgs::msg::Path path_;
  geometry_msgs::msg::PoseStamped msg2uav_;
  sensor_msgs::msg::PointCloud2 global_map_msg_;
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  BASIC::V3 last_path_point_ = BASIC::V3(0, 0, -100);

/// output.
private:
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_odom_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_robot_odom_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_lidar_odom_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_deskewed_scan_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_path_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_cloud_body_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_cloud_world_;
  rclcpp::Publisher<std_msgs::msg::Header>::SharedPtr pub_cloud_world_stamp_;
  rclcpp::Publisher<std_msgs::msg::Header>::SharedPtr pub_relocation_verification_;
};

} // namespace END.

#endif
