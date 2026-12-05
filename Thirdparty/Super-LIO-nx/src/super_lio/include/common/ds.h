
#ifndef LI2Sup_DS_COMMON_H
#define LI2Sup_DS_COMMON_H

#include <cstdint>
#include <queue>
#include <deque>
#include <string>

#include "basic/alias.h"
#include "basic/Manifold.h"


namespace LI2Sup{

enum LID_TYPE
{
  HESAI16 = 1,
  VELO16 = 2,
  VELO32 = 3,
  VEL_NCLT = 4,
  LS16 = 5,
  OUSTER = 6,
  CUSTOM = 7,
  NCLT_NS = 8
};

static const std::array<std::string, 9> LID_TYPE_NAMES = {
  "INVALID",
  "HESAI16",
  "VELO16",
  "VELO32",
  "VEL_NCLT",
  "LS16",
  "OUSTER",
  "CUSTOM",
  "NCLT_NS"
};


struct SysState {
  SysState() = default;

  explicit SysState(double time, const BASIC::SO3& R = BASIC::SO3(), const BASIC::V3& t = BASIC::V3::Zero(), const BASIC::V3& v = BASIC::V3::Zero(),
                    const BASIC::V3& bg = BASIC::V3::Zero(), const BASIC::V3& ba = BASIC::V3::Zero())
      : timestamp(time), R(R), p(t), v(v), bg(bg), ba(ba) {}

  SysState(double time, const BASIC::SE3& pose, const BASIC::V3& vel = BASIC::V3::Zero())
      : timestamp(time), R(pose.R()), p(pose.t()), v(vel) {}

  BASIC::SE3 GetSE3() const { return BASIC::SE3(R, p); }

  friend std::ostream& operator<<(std::ostream& os, const SysState& s) {
    os  << "p: " << s.p.transpose() << ", v: " << s.v.transpose()
        << ", q: " << s.R.coeffs().transpose() << ", bg: " << s.bg.transpose()
        << ", ba: " << s.ba.transpose();
    return os;
  }

  double timestamp = 0;
  BASIC::SO3 R;
  BASIC::V3  p = BASIC::V3::Zero();
  BASIC::V3  v = BASIC::V3::Zero();
  BASIC::V3  bg = BASIC::V3::Zero();
  BASIC::V3  ba = BASIC::V3::Zero();
};


struct NavState
{
  NavState() = default;
  explicit NavState(double time, const BASIC::SO3& R = BASIC::SO3(), const BASIC::V3& t = BASIC::V3::Zero(), const BASIC::V3& v = BASIC::V3::Zero(), int64_t time_ns = 0)
      : timestamp(time), stamp_ns(time_ns), R(R), p(t), v(v){}
  
  BASIC::SE3 GetSE3() const { return BASIC::SE3(R, p); }
  double timestamp = 0;
  int64_t stamp_ns = 0;
  BASIC::SO3 R = BASIC::Eye3;
  BASIC::V3  p = BASIC::V3::Zero();
  BASIC::V3  v = BASIC::V3::Zero();
};


struct DynamicState
{
  DynamicState() = default;
  explicit DynamicState(
    double __time, 
    const BASIC::M3& __R, 
    const BASIC::V3& __p, 
    const BASIC::V3& __v,
    const BASIC::V3& __w,
    const BASIC::V3& __a)
  : time(__time), R(__R), p(__p), v(__v), w(__w), a(__a)
  {}

  double time = 0;
  BASIC::M3  R = BASIC::M3::Identity();
  BASIC::V3  p = BASIC::V3::Zero();
  BASIC::V3  v = BASIC::V3::Zero();
  BASIC::V3  w = BASIC::V3::Zero();
  BASIC::V3  a = BASIC::V3::Zero();
};


struct Pose_t
{
  Pose_t() = default;
  explicit Pose_t(double time, const BASIC::SO3& R = BASIC::SO3(), const BASIC::V3& t = BASIC::V3::Zero())
      : timestamp(time), R(R), p(t) {}
  
  BASIC::SE3 GetSE3() const { return BASIC::SE3(R, p); }
  double timestamp = 0;
  BASIC::SO3 R = BASIC::Eye3;
  BASIC::V3  p = BASIC::V3::Zero();
};


struct IMUData{
  double secs = 0.0;
  int64_t stamp_ns = 0;
  BASIC::V3 acc = BASIC::V3::Zero();
  BASIC::V3 gyr = BASIC::V3::Zero();
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};


struct LidarData
{
  double ros_time = 0.0;
  double start_time = 0.0;
  double end_time = 0.0;
  int64_t start_time_ns = 0;
  int64_t end_time_ns = 0;
  std::string frame_id;
  pcl::PointCloud<LI2Sup::PointXTZIT>::Ptr pc{nullptr};
};


struct MeasureGroup {
  LidarData lidar;
  std::deque<IMUData> imu;
};


struct FrameOutput {
  int64_t stamp_ns = 0;
  double timestamp = 0.0;
  std::string odom_frame;
  std::string body_frame;
  std::string lidar_frame;
  Eigen::Vector3d robo_position = Eigen::Vector3d::Zero();
  Eigen::Quaterniond robo_quat = Eigen::Quaterniond::Identity();
  Eigen::Vector3d imu_velocity_odom = Eigen::Vector3d::Zero();
  BASIC::SE3 imu_pose;
  BASIC::CloudPtr lidar_cloud{nullptr};
  std::size_t raw_points = 0;
  std::size_t filtered_points = 0;
  std::size_t registration_points = 0;
};


}

#endif
