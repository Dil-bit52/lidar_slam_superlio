#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>

#include "lio/ESKF.h"
#include "lio/params.h"
#include "lio/super_lio.h"
#include "ros/ROSWrapper.h"

namespace {

void expect(bool cond, const std::string& msg) {
  if (!cond) {
    throw std::runtime_error("TEST FAILED: " + msg);
  }
}

sensor_msgs::msg::Imu::SharedPtr makeImu(int64_t stamp_ns, double ax, double ay, double az,
                                         double gx, double gy, double gz) {
  auto msg = std::make_shared<sensor_msgs::msg::Imu>();
  msg->header.stamp = LI2Sup::ROSWrapper::nsToRosTime(stamp_ns);
  msg->header.frame_id = "imu_link";
  msg->linear_acceleration.x = ax;
  msg->linear_acceleration.y = ay;
  msg->linear_acceleration.z = az;
  msg->angular_velocity.x = gx;
  msg->angular_velocity.y = gy;
  msg->angular_velocity.z = gz;
  return msg;
}

sensor_msgs::msg::PointCloud2::SharedPtr makeCustomScan(int64_t stamp_ns, double offset_sec = 0.0) {
  pcl::PointCloud<custom_ros::Point> cloud;
  custom_ros::Point p;
  p.x = 5.0f;
  p.y = 0.0f;
  p.z = 0.0f;
  p.intensity = 42.0f;
  p.ring = 0;
  const auto ros_t = LI2Sup::ROSWrapper::nsToRosTime(stamp_ns);
  const double base_sec = static_cast<double>(ros_t.sec) + static_cast<double>(ros_t.nanosec) * 1e-9;
  p.timestamp = base_sec + offset_sec;
  cloud.push_back(p);

  auto msg = std::make_shared<sensor_msgs::msg::PointCloud2>();
  pcl::toROSMsg(cloud, *msg);
  msg->header.stamp = ros_t;
  msg->header.frame_id = "rslidar";
  return msg;
}

std::shared_ptr<LI2Sup::ROSWrapper> makeTestWrapper() {
  rclcpp::NodeOptions opts;
  opts.parameter_overrides({
      rclcpp::Parameter("lio.sensor.lidar_type", static_cast<int>(LI2Sup::LID_TYPE::CUSTOM)),
      rclcpp::Parameter("lio.sensor.blind", 0.1),
      rclcpp::Parameter("lio.output.blind", 0.1),
      rclcpp::Parameter("lio.sensor.maxrange", 100.0),
      rclcpp::Parameter("lio.sensor.filter_rate", 1),
      rclcpp::Parameter("lio.extrinsic.lidar_imu", std::vector<double>{
          -0.7487615433949861, 0.3606244584051393, -0.3,
          0.7071067811865476, 0.7071067811865476, 0.0,
          0.7071067811865476, -0.7071067811865476, 0.0,
          0.0, 0.0, -1.0}),
      rclcpp::Parameter("lio.extrinsic.odom_robo", std::vector<double>{
          1.2144543648263, 0.7844543648263, 1.68, 180.0, 0.0, 45.0}),
  });
  return std::make_shared<LI2Sup::ROSWrapper>(opts, /*enable_io=*/false);
}

void testExactStampRoundTrip() {
  const int64_t large_ns = 1790000000123456789LL;
  const auto ros_t = LI2Sup::ROSWrapper::nsToRosTime(large_ns);
  expect(ros_t.sec == 1790000000, "large unix sec mismatch");
  expect(ros_t.nanosec == 123456789u, "large unix nanosec mismatch");
  expect(LI2Sup::ROSWrapper::stampToNs(ros_t) == large_ns, "stampToNs round-trip mismatch");
  std::cout << "[PASS] testExactStampRoundTrip\n";
}

void testSyncExactHit() {
  auto wrapper = makeTestWrapper();
  const int64_t t0 = 1000000000LL;
  wrapper->pushImu(makeImu(t0 + 0, 0, 0, 9.81, 0.1, 0, 0));
  wrapper->pushImu(makeImu(t0 + 10000000LL, 0, 0, 9.81, 0.2, 0, 0));
  wrapper->pushImu(makeImu(t0 + 20000000LL, 0, 0, 9.81, 0.3, 0, 0));
  wrapper->pushLidar(makeCustomScan(t0 + 10000000LL));

  LI2Sup::MeasureGroup meas;
  expect(wrapper->sync_measure(meas), "exact-hit sync should succeed");
  expect(meas.lidar.end_time_ns == t0 + 10000000LL, "exact-hit end_time_ns mismatch");
  expect(meas.imu.size() == 2, "exact-hit should consume exactly 2 IMUs");
  expect(meas.imu.back().stamp_ns == t0 + 10000000LL, "exact-hit last IMU stamp mismatch");
  expect(std::abs(meas.imu.back().gyr.x() - 0.2f) < 1e-6f, "exact-hit last IMU gyr mismatch");

  // Next scan at t0+20ms should consume the preserved t0+20ms IMU.
  wrapper->pushLidar(makeCustomScan(t0 + 20000000LL));
  LI2Sup::MeasureGroup meas2;
  expect(wrapper->sync_measure(meas2), "second exact-hit sync should succeed");
  expect(meas2.imu.size() == 1, "second scan should receive the preserved right IMU");
  expect(meas2.imu.back().stamp_ns == t0 + 20000000LL, "second scan IMU stamp mismatch");
  std::cout << "[PASS] testSyncExactHit\n";
}

void testSyncBetweenImuAndContinuousEskf() {
  auto wrapper = makeTestWrapper();
  const int64_t t0 = 1000000000LL;
  // IMUs at 0ms, 10ms, 20ms, 30ms with linearly ramping gyro & constant accel.
  wrapper->pushImu(makeImu(t0 + 0, 1.0, 0.0, 9.81, 0.0, 0.0, 0.0));
  wrapper->pushImu(makeImu(t0 + 10000000LL, 2.0, 0.0, 9.81, 1.0, 0.0, 0.0));
  wrapper->pushImu(makeImu(t0 + 20000000LL, 3.0, 0.0, 9.81, 2.0, 0.0, 0.0));
  wrapper->pushImu(makeImu(t0 + 30000000LL, 4.0, 0.0, 9.81, 3.0, 0.0, 0.0));

  // Scan 1 ends at 16ms (between 10ms and 20ms, alpha = 0.6).
  wrapper->pushLidar(makeCustomScan(t0 + 16000000LL));
  LI2Sup::MeasureGroup meas1;
  expect(wrapper->sync_measure(meas1), "between-IMU scan 1 should succeed");
  expect(meas1.imu.size() == 3, "scan 1 should have [0ms, 10ms, 16ms_virtual]");
  expect(meas1.imu.back().stamp_ns == t0 + 16000000LL, "virtual IMU stamp_ns must equal end_time_ns");
  expect(std::abs(meas1.imu.back().acc.x() - 2.6f) < 1e-5f, "virtual IMU acc linear interp mismatch");
  expect(std::abs(meas1.imu.back().gyr.x() - 1.6f) < 1e-5f, "virtual IMU gyr linear interp mismatch");

  // Scan 2 ends at 26ms (between 20ms and 30ms, alpha = 0.6).
  // Crucial: the 20ms real IMU MUST still be present in imu_buffer_ and delivered to scan 2!
  wrapper->pushLidar(makeCustomScan(t0 + 26000000LL));
  LI2Sup::MeasureGroup meas2;
  expect(wrapper->sync_measure(meas2), "between-IMU scan 2 should succeed");
  expect(meas2.imu.size() == 2, "scan 2 should have [20ms_real, 26ms_virtual]");
  expect(meas2.imu.front().stamp_ns == t0 + 20000000LL, "right-hand real IMU must be preserved");
  expect(meas2.imu.back().stamp_ns == t0 + 26000000LL, "scan 2 virtual IMU stamp mismatch");
  expect(std::abs(meas2.imu.back().acc.x() - 3.6f) < 1e-5f, "scan 2 virtual acc mismatch");

  // Verify continuous ESKF integration across [16ms -> 20ms -> 26ms] with zero lost time.
  LI2Sup::ESKF kf;
  LI2Sup::ESKF::Options opt;
  kf.SetInitialConditions(opt, BASIC::V3::Zero(), BASIC::V3::Zero(), 1.0f, BASIC::V3(0, 0, -9.81f));
  LI2Sup::SysState s0(meas1.imu.back().secs, BASIC::SO3(), BASIC::V3::Zero(), BASIC::V3::Zero());
  kf.SetX(s0, meas1.imu.back().stamp_ns);
  kf.SeedIntegrationAnchor(meas1.imu.back());
  kf.SetObsTime(meas2.lidar.end_time, meas2.lidar.end_time_ns);
  int predicted_steps = 0;
  for (const auto& imu : meas2.imu) {
    if (kf.Predict(imu)) {
      ++predicted_steps;
    }
  }
  expect(predicted_steps == 2, "ESKF must integrate both [16->20ms] and [20->26ms]");
  expect(kf.GetTimeNs() == t0 + 26000000LL, "ESKF final time_ns must equal scan 2 end_time_ns");
  // Expected dv_x = integral_{16ms}^{26ms} a_x(t) dt:
  // a_x(16ms)=2.6, a_x(20ms)=3.0, a_x(26ms)=3.6
  // trap1 = 0.5*(2.6+3.0)*0.004 = 0.0112; trap2 = 0.5*(3.0+3.6)*0.006 = 0.0198; total = 0.0310 m/s
  const auto nav = kf.GetNavState();
  expect(std::abs(nav.v.x() - 0.0310f) < 1e-4f, "ESKF integrated velocity mismatch (dropped dt!)");
  std::cout << "[PASS] testSyncBetweenImuAndContinuousEskf\n";
}

void testSyncMissingRightImuAtEof() {
  auto wrapper = makeTestWrapper();
  const int64_t t0 = 1000000000LL;
  wrapper->pushImu(makeImu(t0 + 0, 0, 0, 9.81, 0, 0, 0));
  wrapper->pushImu(makeImu(t0 + 10000000LL, 0, 0, 9.81, 0, 0, 0));
  // Scan ends at 16ms, but no IMU > 10ms exists yet.
  wrapper->pushLidar(makeCustomScan(t0 + 16000000LL));

  LI2Sup::MeasureGroup meas;
  expect(!wrapper->sync_measure(meas), "scan without right IMU must NOT sync");
  expect(wrapper->pendingLidarCount() == 1, "trailing scan must remain pending");
  std::cout << "[PASS] testSyncMissingRightImuAtEof\n";
}

void testTwoScansWithinOneImuInterval() {
  auto wrapper = makeTestWrapper();
  const int64_t t0 = 1000000000LL;
  wrapper->pushImu(makeImu(t0 + 0, 0.0, 0.0, 9.81, 0.0, 0.0, 0.0));
  wrapper->pushImu(makeImu(t0 + 10000000LL, 1.0, 0.0, 9.81, 1.0, 0.0, 0.0));
  wrapper->pushLidar(makeCustomScan(t0 + 4000000LL));
  wrapper->pushLidar(makeCustomScan(t0 + 8000000LL));

  LI2Sup::MeasureGroup m1, m2;
  expect(wrapper->sync_measure(m1), "first sub-interval scan should sync");
  expect(std::abs(m1.imu.back().acc.x() - 0.4f) < 1e-5f, "first sub-interval acc mismatch");
  expect(wrapper->sync_measure(m2), "second sub-interval scan should sync via last_synced_imu_");
  expect(m2.imu.size() == 1, "second sub-interval scan should emit single interpolated IMU");
  expect(std::abs(m2.imu.back().acc.x() - 0.8f) < 1e-5f, "second sub-interval acc mismatch");
  std::cout << "[PASS] testTwoScansWithinOneImuInterval\n";
}

void testRigidIdentityAndPortalExtrinsics() {
  auto wrapper = makeTestWrapper();
  (void)wrapper;
  const Eigen::Matrix3d R_B_I = LI2Sup::g_odom_robo_R_d.transpose();
  const Eigen::Vector3d& t_B_I = LI2Sup::g_odom_robo_t_d;
  const Eigen::Matrix3d R_B_L = R_B_I * LI2Sup::g_lidar_imu_R_d;
  const Eigen::Vector3d t_B_L = R_B_I * LI2Sup::g_lidar_imu_t_d + t_B_I;

  expect((R_B_L - Eigen::Matrix3d::Identity()).norm() < 1e-6, "Portal R_B_L must be identity");
  expect((t_B_L - Eigen::Vector3d(0.94, 0.0, 1.98)).norm() < 1e-5, "Portal t_B_L must be [0.94, 0, 1.98]");

  // Arbitrary non-zero 3D pose T_O_I
  const Eigen::Matrix3d R_O_I =
      (Eigen::AngleAxisd(0.7, Eigen::Vector3d::UnitZ()) *
       Eigen::AngleAxisd(-0.12, Eigen::Vector3d::UnitY()) *
       Eigen::AngleAxisd(0.08, Eigen::Vector3d::UnitX())).toRotationMatrix();
  const Eigen::Vector3d t_O_I(12.34, -5.67, 2.89);

  const Eigen::Matrix3d R_O_B = R_O_I * LI2Sup::g_odom_robo_R_d;
  const Eigen::Vector3d t_O_B = R_O_I * (-LI2Sup::g_odom_robo_R_d * t_B_I) + t_O_I;

  const Eigen::Vector3d p_I(4.2, -3.1, 0.85);
  const Eigen::Vector3d p_L = LI2Sup::g_lidar_imu_R_d.transpose() * (p_I - LI2Sup::g_lidar_imu_t_d);
  const Eigen::Vector3d p_O_via_base = R_O_B * (R_B_L * p_L + t_B_L) + t_O_B;
  const Eigen::Vector3d p_O_via_imu = R_O_I * p_I + t_O_I;
  expect((p_O_via_base - p_O_via_imu).norm() < 1e-12, "rigid-body identity violated");

  // Sloped start: state.p = R_O_I * g_odom_robo_R_d * t_B_I => robo_p == [0, 0, 0]
  const Eigen::Vector3d slope_p_I = R_O_I * (LI2Sup::g_odom_robo_R_d * t_B_I);
  const Eigen::Vector3d slope_robo_p = R_O_I * (-LI2Sup::g_odom_robo_R_d * t_B_I) + slope_p_I;
  expect(slope_robo_p.norm() < 1e-12, "sloped start robot origin must be zero");
  std::cout << "[PASS] testRigidIdentityAndPortalExtrinsics\n";
}

sensor_msgs::msg::PointCloud2::SharedPtr makeNcltNsScan(
    int64_t header_ns,
    const std::vector<std::array<float, 4>>& xyzi,
    const std::vector<uint32_t>& t_ns_vec,
    bool include_t_field = true) {
  auto msg = std::make_shared<sensor_msgs::msg::PointCloud2>();
  msg->header.stamp = LI2Sup::ROSWrapper::nsToRosTime(header_ns);
  msg->header.frame_id = "velodyne";
  msg->height = 1;
  msg->width = static_cast<uint32_t>(xyzi.size());
  msg->is_bigendian = false;
  msg->is_dense = true;

  auto addField = [&](const std::string& name, uint32_t offset, uint8_t datatype) {
    sensor_msgs::msg::PointField f;
    f.name = name;
    f.offset = offset;
    f.datatype = datatype;
    f.count = 1;
    msg->fields.push_back(f);
  };
  addField("x", 0, sensor_msgs::msg::PointField::FLOAT32);
  addField("y", 4, sensor_msgs::msg::PointField::FLOAT32);
  addField("z", 8, sensor_msgs::msg::PointField::FLOAT32);
  addField("intensity", 12, sensor_msgs::msg::PointField::FLOAT32);
  if (include_t_field) {
    addField("t", 16, sensor_msgs::msg::PointField::UINT32);
    msg->point_step = 20;
  } else {
    msg->point_step = 16;
  }
  msg->row_step = msg->point_step * msg->width;
  msg->data.resize(msg->row_step, 0);

  for (std::size_t i = 0; i < xyzi.size(); ++i) {
    uint8_t* ptr = msg->data.data() + i * msg->point_step;
    std::memcpy(ptr + 0, &xyzi[i][0], sizeof(float));
    std::memcpy(ptr + 4, &xyzi[i][1], sizeof(float));
    std::memcpy(ptr + 8, &xyzi[i][2], sizeof(float));
    std::memcpy(ptr + 12, &xyzi[i][3], sizeof(float));
    if (include_t_field) {
      std::memcpy(ptr + 16, &t_ns_vec[i], sizeof(uint32_t));
    }
  }
  return msg;
}

void testNcltNsParserLayoutAndTimestamps() {
  rclcpp::NodeOptions opts;
  opts.parameter_overrides({
      rclcpp::Parameter("lio.sensor.lidar_type", static_cast<int>(LI2Sup::LID_TYPE::NCLT_NS)),
      rclcpp::Parameter("lio.sensor.blind", 0.2),
      rclcpp::Parameter("lio.output.blind", 0.2),
      rclcpp::Parameter("lio.sensor.base_blind", 1.0),
      rclcpp::Parameter("lio.sensor.maxrange", 80.0),
      rclcpp::Parameter("lio.sensor.filter_rate", 1),
      rclcpp::Parameter("lio.extrinsic.lidar_imu", std::vector<double>{
          0.112, 0.176, -0.247,
          -0.012269144492, -0.999920531721, -0.002897988138,
           0.999825043040, -0.012308793181,  0.014084634196,
          -0.014119185651, -0.002724674703,  0.999896607027}),
      rclcpp::Parameter("lio.extrinsic.odom_robo", std::vector<double>{
          -0.11, 0.18, 0.71, 180.0, 0.0, 0.0}),
  });
  auto wrapper = std::make_shared<LI2Sup::ROSWrapper>(opts, /*enable_io=*/false);

  const int64_t hdr_ns = 1326658080003845000LL;
  // Valid NCLT scan with 3 points and max t = 99,534,000 ns
  auto scan = makeNcltNsScan(
      hdr_ns,
      {{4.0f, 1.0f, 0.5f, 75.0f}, {6.0f, -2.0f, 1.0f, 180.0f}, {10.0f, 3.0f, -0.5f, 255.0f}},
      {0u, 45123000u, 99534000u},
      true);
  wrapper->pushImu(makeImu(hdr_ns, 0, 0, -9.81, 0, 0, 0));
  wrapper->pushImu(makeImu(hdr_ns + 100000000LL, 0, 0, -9.81, 0, 0, 0));
  wrapper->pushLidar(scan);

  LI2Sup::MeasureGroup meas;
  expect(wrapper->sync_measure(meas), "NCLT_NS valid scan must sync");
  expect(meas.lidar.start_time_ns == hdr_ns, "NCLT_NS start_time_ns mismatch");
  expect(meas.lidar.end_time_ns == hdr_ns + 99534000LL, "NCLT_NS exact end_time_ns mismatch");
  expect(meas.lidar.pc && meas.lidar.pc->size() == 3, "NCLT_NS point count mismatch");
  expect(std::abs(meas.lidar.pc->points[0].intensity - 75.0f) < 1e-6f, "NCLT_NS intensity[0] mismatch");
  expect(std::abs(meas.lidar.pc->points[2].intensity - 255.0f) < 1e-6f, "NCLT_NS intensity[2] mismatch");
  expect(std::abs(meas.lidar.pc->points[1].offset_time - 0.045123) < 1e-9, "NCLT_NS offset_time[1] mismatch");
  expect(meas.lidar.frame_id == "velodyne", "NCLT_NS frame_id mismatch");

  // Malformed cloud missing 't' field must be rejected (counted as empty)
  const std::size_t empty_before = wrapper->emptyLidarCount();
  auto bad_scan = makeNcltNsScan(hdr_ns + 200000000LL, {{5.0f, 0.0f, 0.0f, 100.0f}}, {0u}, false);
  wrapper->pushLidar(bad_scan);
  expect(wrapper->emptyLidarCount() == empty_before + 1, "missing 't' field must be rejected");
  std::cout << "[PASS] testNcltNsParserLayoutAndTimestamps\n";
}

void testMovingStartInitZeroBiasSingleFrame() {
  rclcpp::NodeOptions opts;
  opts.parameter_overrides({
      rclcpp::Parameter("lio.ros.body_frame", std::string("base_link")),
      rclcpp::Parameter("lio.ros.lidar_frame", std::string("velodyne")),
      rclcpp::Parameter("lio.sensor.lidar_type", static_cast<int>(LI2Sup::LID_TYPE::NCLT_NS)),
      rclcpp::Parameter("lio.sensor.blind", 0.2),
      rclcpp::Parameter("lio.output.blind", 0.2),
      rclcpp::Parameter("lio.sensor.base_blind", 1.0),
      rclcpp::Parameter("lio.sensor.maxrange", 80.0),
      rclcpp::Parameter("lio.sensor.filter_rate", 1),
      rclcpp::Parameter("lio.sensor.voxel_fliter_size", 0.2),
      rclcpp::Parameter("lio.sensor.gravity_norm", 9.81),
      rclcpp::Parameter("lio.sensor.imu_na", 0.05),
      rclcpp::Parameter("lio.sensor.imu_ng", 0.01),
      rclcpp::Parameter("lio.sensor.imu_nba", 0.0001),
      rclcpp::Parameter("lio.sensor.imu_nbg", 0.0001),
      rclcpp::Parameter("lio.init.min_imu_count", 5),
      rclcpp::Parameter("lio.init.map_init_frames", 4),
      rclcpp::Parameter("lio.init.moving_start_enable", true),
      rclcpp::Parameter("lio.init.moving_start_max_gyro_rad_s", 0.02),
      rclcpp::Parameter("lio.init.moving_start_max_gyro_std_rad_s", 0.02),
      rclcpp::Parameter("lio.init.moving_start_max_acc_std", 0.15),
      rclcpp::Parameter("lio.init.moving_start_vel_std", 2.0),
      rclcpp::Parameter("lio.hash_map.hash_capacity", 200000),
      rclcpp::Parameter("lio.hash_map.vox_resolution", 0.5),
      rclcpp::Parameter("lio.kf.kf_max_iterations", 4),
      rclcpp::Parameter("lio.kf.kf_quit_eps", 0.001),
      rclcpp::Parameter("lio.runtime.tbb_threads", 1),
      rclcpp::Parameter("lio.extrinsic.lidar_imu", std::vector<double>{
          0.112, 0.176, -0.247,
          -0.012269144492, -0.999920531721, -0.002897988138,
           0.999825043040, -0.012308793181,  0.014084634196,
          -0.014119185651, -0.002724674703,  0.999896607027}),
      rclcpp::Parameter("lio.extrinsic.odom_robo", std::vector<double>{
          -0.11, 0.18, 0.71, 180.0, 0.0, 0.0}),
  });
  auto wrapper = std::make_shared<LI2Sup::ROSWrapper>(opts, /*enable_io=*/false);
  auto lio = std::make_shared<LI2Sup::SuperLIO>();
  lio->setROSWrapper(wrapper);
  lio->init();

  std::size_t cb_count = 0;
  LI2Sup::FrameOutput last_frame;
  lio->setFrameCallback([&](const LI2Sup::FrameOutput& f) {
    ++cb_count;
    last_frame = f;
  });

  // Synthetic 3 orthogonal planes (ground + 2 walls) for well-conditioned scan registration.
  std::vector<std::array<float, 4>> pts;
  std::vector<uint32_t> ts;
  for (int i = -5; i <= 5; ++i) {
    for (int j = -5; j <= 5; ++j) {
      pts.push_back({static_cast<float>(i) * 0.8f + 5.0f, static_cast<float>(j) * 0.8f, 0.9f, 100.0f});
      ts.push_back(50000000u);
      pts.push_back({10.0f, static_cast<float>(i) * 0.6f, static_cast<float>(j) * 0.4f, 120.0f});
      ts.push_back(75000000u);
      pts.push_back({static_cast<float>(i) * 0.6f + 5.0f, 8.0f, static_cast<float>(j) * 0.4f, 140.0f});
      ts.push_back(99000000u);
    }
  }

  const int64_t t0 = 1326658080000000000LL;
  // 12 IMUs at 50 Hz (20 ms spacing) with Z-down gravity and 0.45 rad/s yaw rate (moving start).
  for (int k = 0; k < 12; ++k) {
    wrapper->pushImu(makeImu(t0 + k * 20000000LL, 0.0, 0.0, -9.81, 0.0, 0.0, 0.45));
  }
  wrapper->pushLidar(makeNcltNsScan(t0, pts, ts, true));
  expect(lio->processOnce(), "scan 0 must be processed");
  expect(lio->movingStartDetected(), "moving start must be detected on 0.45 rad/s turn");
  expect(lio->kfInitFramesConsumed() == 1, "moving start must finish KF+map init on scan 0");
  expect(lio->mapInitFramesConsumed() == 0, "single-frame moving-start init must not double-count scan 0");
  expect(lio->outputFramesEmitted() == 0, "scan 0 seeds map without emitting duplicate pose");
  const auto init_state = lio->getESKF()->GetSysState();
  expect(init_state.bg.norm() < 1e-6f, "moving-start must zero gyro bias (not absorb 0.45 rad/s!)");
  expect(init_state.ba.norm() < 1e-6f, "moving-start must zero accel bias");

  // Scan 1 should immediately run stateProcess and emit a valid FrameOutput.
  wrapper->pushLidar(makeNcltNsScan(t0 + 100000000LL, pts, ts, true));
  expect(lio->processOnce(), "scan 1 must be processed");
  expect(lio->outputFramesEmitted() == 1 && cb_count == 1, "scan 1 must emit FrameOutput");
  expect(last_frame.robo_position.allFinite(), "scan 1 pose must be finite");
  expect(last_frame.stamp_ns == t0 + 199000000LL, "scan 1 stamp_ns must equal exact end_time_ns");
  std::cout << "[PASS] testMovingStartInitZeroBiasSingleFrame\n";
}

void testNcltExtrinsicIdentity() {
  rclcpp::NodeOptions opts;
  opts.parameter_overrides({
      rclcpp::Parameter("lio.sensor.lidar_type", static_cast<int>(LI2Sup::LID_TYPE::NCLT_NS)),
      rclcpp::Parameter("lio.extrinsic.lidar_imu", std::vector<double>{
          0.112, 0.176, -0.247,
          -0.012269144492, -0.999920531721, -0.002897988138,
           0.999825043040, -0.012308793181,  0.014084634196,
          -0.014119185651, -0.002724674703,  0.999896607027}),
      rclcpp::Parameter("lio.extrinsic.odom_robo", std::vector<double>{
          -0.11, 0.18, 0.71, 180.0, 0.0, 0.0}),
  });
  auto wrapper = std::make_shared<LI2Sup::ROSWrapper>(opts, /*enable_io=*/false);
  (void)wrapper;

  const Eigen::Matrix3d R_B_I = LI2Sup::g_odom_robo_R_d.transpose();
  const Eigen::Vector3d& t_B_I = LI2Sup::g_odom_robo_t_d;
  const Eigen::Matrix3d R_B_L = R_B_I * LI2Sup::g_lidar_imu_R_d;
  const Eigen::Vector3d t_B_L = R_B_I * LI2Sup::g_lidar_imu_t_d + t_B_I;

  // Expected T_B_L from rko_lio_nclt.yaml: quat_xyzw = [0.70273, 0.71142, -0.003992, -0.00598], t = [0.002, 0.004, 0.957]
  const Eigen::Quaterniond q_exp(-0.00598, 0.70273, 0.71142, -0.003992);
  const Eigen::Matrix3d R_exp = q_exp.normalized().toRotationMatrix();
  const Eigen::Vector3d t_exp(0.002, 0.004, 0.957);

  expect((R_B_L - R_exp).norm() < 1e-6, "NCLT R_B_L mismatch vs rko_lio_nclt.yaml");
  expect((t_B_L - t_exp).norm() < 1e-6, "NCLT t_B_L mismatch vs rko_lio_nclt.yaml");
  std::cout << "[PASS] testNcltExtrinsicIdentity\n";
}

void testConcurrentImuForwardPredictAndUpdate() {
  auto wrapper = makeTestWrapper();
  (void)wrapper;

  LI2Sup::ESKF kf;
  LI2Sup::ESKF::Options opt;
  opt.num_iterations_ = 2;
  kf.SetInitialConditions(opt, BASIC::V3::Zero(), BASIC::V3::Zero(), 1.0f, BASIC::V3(0, 0, -9.81f));
  const int64_t t0 = 1000000000LL;
  LI2Sup::SysState s0(1.0, BASIC::SO3(), BASIC::V3::Zero(), BASIC::V3::Zero());
  kf.SetX(s0, t0);
  LI2Sup::IMUData anchor;
  anchor.stamp_ns = t0;
  anchor.secs = 1.0;
  anchor.acc = BASIC::V3(0.0f, 0.0f, 9.81f);
  anchor.gyr = BASIC::V3::Zero();
  kf.SeedIntegrationAnchor(anchor);
  kf.init_ = true;
  kf.PublishForwardSnapshot(true);

  std::atomic<bool> done{false};
  std::atomic<int> forward_ok{0};
  std::atomic<bool> saw_non_finite{false};

  std::thread imu_thread([&]() {
    for (int i = 1; i <= 2000 && !done.load(); ++i) {
      LI2Sup::IMUData im;
      im.stamp_ns = t0 + static_cast<int64_t>(i) * 2000000LL;
      im.secs = static_cast<double>(im.stamp_ns) * 1e-9;
      im.acc = BASIC::V3(0.05f, 0.0f, 9.81f);
      im.gyr = BASIC::V3(0.0f, 0.0f, 0.02f);
      LI2Sup::DynamicState ds_imu, ds_robo;
      if (kf.Predict(im, ds_imu, ds_robo)) {
        if (!ds_robo.p.allFinite() || !ds_robo.R.allFinite() || !ds_imu.v.allFinite()) {
          saw_non_finite.store(true);
        }
        forward_ok.fetch_add(1);
      }
    }
  });

  // Main filter thread publishing updated snapshots concurrently
  for (int k = 1; k <= 200; ++k) {
    const int64_t obs_ns = t0 + static_cast<int64_t>(k) * 20000000LL;
    LI2Sup::IMUData im;
    im.stamp_ns = obs_ns;
    im.secs = static_cast<double>(obs_ns) * 1e-9;
    im.acc = BASIC::V3(0.05f, 0.0f, 9.81f);
    im.gyr = BASIC::V3(0.0f, 0.0f, 0.02f);
    kf.SetObsTime(im.secs, obs_ns);
    kf.Predict(im);
    kf.UpdateObserve([](const LI2Sup::ESKF::KFState&, BASIC::M6& HTVH, BASIC::V6& HTVr) {
      HTVH = 100.0f * BASIC::M6::Identity();
      HTVr = BASIC::V6::Zero();
    });
  }
  done.store(true);
  imu_thread.join();

  expect(!saw_non_finite.load(), "concurrent forward prediction produced non-finite state");
  expect(forward_ok.load() > 0, "concurrent forward prediction must produce valid states");
  std::cout << "[PASS] testConcurrentImuForwardPredictAndUpdate (forward_ok=" << forward_ok.load() << ")\n";
}

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    testExactStampRoundTrip();
    testSyncExactHit();
    testSyncBetweenImuAndContinuousEskf();
    testSyncMissingRightImuAtEof();
    testTwoScansWithinOneImuInterval();
    testRigidIdentityAndPortalExtrinsics();
    testNcltNsParserLayoutAndTimestamps();
    testMovingStartInitZeroBiasSingleFrame();
    testNcltExtrinsicIdentity();
    testConcurrentImuForwardPredictAndUpdate();
    std::cout << "ALL SUPER_LIO UNIT TESTS PASSED\n";
    rclcpp::shutdown();
    return 0;
  } catch (const std::exception& ex) {
    std::cerr << ex.what() << std::endl;
    rclcpp::shutdown();
    return 1;
  }
}
