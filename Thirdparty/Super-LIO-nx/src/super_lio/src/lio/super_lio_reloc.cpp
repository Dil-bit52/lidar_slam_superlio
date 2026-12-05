
#include "lio/super_lio_reloc.h"

#include <sys/resource.h>
#include <tbb/parallel_for.h>
#include <tbb/blocked_range.h>
#include <tbb/concurrent_vector.h>
#include <tbb/enumerable_thread_specific.h>

#include <pcl/registration/icp.h>
#include <pcl/registration/ndt.h>
#include <pcl/kdtree/kdtree_flann.h>

#include <stdexcept>

using namespace BASIC;

namespace LI2Sup{

inline bool calc_plane_coeff(const int N, const std::array<V3, 5>& points, std::array<double, 4>& abcd)
{
  Eigen::Vector3d normvec;
  if (N == 5) {
    Eigen::Matrix<double, 5, 3> A;
    Eigen::Matrix<double, 5, 1> b;
    for (int j = 0; j < 5; j++) {
      A.row(j) = points[j].cast<double>();
      b(j) = -1.0;
    }
    normvec = A.colPivHouseholderQr().solve(b);
  }
  else {
    Eigen::Matrix<double, 4, 3> A;
    Eigen::Matrix<double, 4, 1> b;

    for (int j = 0; j < N; j++) {
      A.row(j) = points[j].cast<double>();
      b(j) = -1.0;
    }
    normvec = A.colPivHouseholderQr().solve(b);
  }

  double n = normvec.norm();
  if (n < 1e-6f) return false;

  abcd[3] = 1.0 / n;
  normvec *= abcd[3];
  abcd[0] = normvec[0];
  abcd[1] = normvec[1];
  abcd[2] = normvec[2];
  
  for (int i = 0; i < N; ++i) {
    const V3& p = points[i];
    auto dist = abcd[0] * p(0) + abcd[1] * p(1) + abcd[2] * p(2) + abcd[3];
    if (std::abs(dist) > 0.1) return false;
  }
  return true;
}


inline bool compute_error(
  const std::array<double, 4>& abcd, const V3& point, 
  const float length, scalar& error)
{
  error = abcd[0] * point[0] + abcd[1] * point[1] + abcd[2] * point[2] + abcd[3];
  return length > 81 * error * error;
}


void SuperLIOReLoc::init(){
  ivox_.reset(new OctVoxMapType(OctVoxMapType::Options{g_ivox_resolution, g_ivox_capacity}));
  kf_.reset(new ESKF());
  data_wrapper_->setESKF(kf_);
  
  scan_undistort_full_.reset(new PointCloudType());
  localization_cloud_.reset(new PointCloudType());
  ds_undistort_.reset(new PointCloudType());
  world_pc_.reset(new PointCloudType());
  ds_world_.reset(new PointCloudType());
  point_map_.reset(new PointCloudType());
  init_obs_data_.reset(new PointCloudType());
  
  points_world_v3_.reserve(21000);
  effect_mask_.assign(20000, 0);
  effect_knn_mask_.assign(20000, 0);
  abcd_vec_.resize(20000);
  effect_knn_idxs_.resize(20000);
  voxel_grid_fliter_.setLeafSize(g_voxel_fliter_size);

  LOG(INFO) << GREEN << " ---> [SuperLIO]: initialized." << RESET;

  // Subscribe before loading the map so a Volatile coarse guess cannot be lost
  // during the potentially long PCD and voxel-map initialization.
  data_wrapper_->set_initial_data(
    re_init_pose_, flg_get_init_guess_, initial_guess_ready_,
    matched_lidar_, matched_lidar_ready_);

  auto start_time = std::chrono::high_resolution_clock::now();
  if (!SuperLIOReLoc::map_init()) {
    throw std::runtime_error("Super-LIO relocation map initialization failed");
  }
  auto end_time = std::chrono::high_resolution_clock::now();
  auto duration = std::chrono::duration_cast<std::chrono::milliseconds>(end_time - start_time);
  LOG(INFO) << GREEN << " ---> [SuperLIO]: Map init success. Time: " << duration.count() << " ms." << RESET;

  state_fn_ = &SuperLIOReLoc::stateWaitKFInit;
}


bool SuperLIOReLoc::map_init(){
  static bool pcd_loaded = false;
  if (pcd_loaded) {
    stateProcess();
    return true;
  }

  std::string map_name = g_map_path.empty() ? g_save_map_dir + "/" + g_map_name : g_map_path;
  if(pcl::io::loadPCDFile<PointType>(map_name, *point_map_) == -1){
    LOG(ERROR) << RED << " ---> Load map failed. File: " << map_name << RESET;
    return false;
  }

  std::vector<int> useless_indices;
  pcl::removeNaNFromPointCloud(*point_map_, *point_map_, useless_indices);

  VV3 point_map_v3;
  point_map_v3.reserve(point_map_->size());
  for(const auto& point: *point_map_){
    V3 pt(point.x, point.y, point.z);
    point_map_v3.push_back(pt);
  }

  ivox_->insert(point_map_v3);

  LOG(INFO) << GREEN << " ---> Load map success. File: " << map_name << RESET;
  LOG(INFO) << GREEN << " ---> Map size: " << point_map_->size() << RESET;
  ivox_->printInfo();

  pcd_loaded = true;

  data_wrapper_->set_global_map(point_map_);
  return true;
}


bool SuperLIOReLoc::kf_init(){
  if (!initial_guess_ready_) {
    return false;
  }

  static int imu_count = 0;
  static V3 mean_gyro = V3::Zero();
  static V3 mean_acce = V3::Zero();

  if (flg_get_init_guess_) {
    imu_count = 0;
    mean_gyro = V3::Zero();
    mean_acce = V3::Zero();
    init_obs_data_->clear();
    flg_get_init_guess_ = false;
    return false;
  }

  const bool is_bbs_candidate = matched_lidar_ready_;
  if (!matched_lidar_ready_) {
    matched_lidar_ = measures_.lidar;
    matched_lidar_ready_ = true;
    LOG(WARNING) << YELLOW
                 << " ---> No timestamp-matched BBS scan; using current LiDAR scan"
                 << RESET;
  }

  for (const auto& imu: measures_.imu) {
    imu_count++;
    mean_gyro += (imu.gyr - mean_gyro) / imu_count;
    mean_acce += (imu.acc - mean_acce) / imu_count;
  }
  if (imu_count < 20) {
    return false;
  }

  init_obs_data_->clear();
  init_obs_data_->reserve(matched_lidar_.pc->size());
  for (const auto& p: matched_lidar_.pc->points) {
    const double range2 = p.x * p.x + p.y * p.y + p.z * p.z;
    if (range2 <= g_blind2)
      continue;
    PointType point;
    point.x = p.x;
    point.y = p.y;
    point.z = p.z;
    point.intensity = p.intensity;
    init_obs_data_->push_back(point);
  }

  LOG(INFO) << YELLOW
            << " ---> INIT matched single scan... source stamp: "
            << matched_lidar_.ros_time << " obs_data size: "
            << init_obs_data_->size() << " target size: "
            << point_map_->size() << RESET;

  V3 gravity = - mean_acce * g_gravity_norm / mean_acce.norm();
  V3 ref_gravity(0, 0, - g_gravity_norm);
  M3 init_rot = Quat::FromTwoVectors(gravity, ref_gravity).toRotationMatrix();
  V3 n = init_rot.col(0);
  double gravity_yaw = atan2(n(1), n(0));
  M3 remove_gravity_yaw =
    Eigen::AngleAxis<scalar>(-gravity_yaw, V3::UnitZ()).toRotationMatrix();
  M3 gravity_roll_pitch = remove_gravity_yaw * init_rot;

  M4 initial_transform = M4::Identity();
  initial_transform.block<3, 3>(0, 0) =
    re_init_pose_.R_ * gravity_roll_pitch;
  initial_transform.block<3, 1>(0, 3) = re_init_pose_.t_;

  constexpr scalar kLocalMapHorizontalRadius = 60.0;
  constexpr scalar kLocalMapVerticalRadius = 15.0;
  PointCloudType::Ptr local_map(new PointCloudType());
  local_map->reserve(point_map_->size());
  const V3 coarse_position = initial_transform.block<3, 1>(0, 3);
  for (const auto& point : *point_map_) {
    const scalar dx = point.x - coarse_position.x();
    const scalar dy = point.y - coarse_position.y();
    const scalar dz = point.z - coarse_position.z();
    if (dx * dx + dy * dy <=
          kLocalMapHorizontalRadius * kLocalMapHorizontalRadius &&
        std::abs(dz) <= kLocalMapVerticalRadius) {
      local_map->push_back(point);
    }
  }

  LOG(INFO) << YELLOW
            << " ---> Local refinement map size: " << local_map->size()
            << " / " << point_map_->size() << RESET;

  M4 final_transform = initial_transform;
  constexpr std::size_t kMinLocalMapPoints = 100;
  if (local_map->size() >= kMinLocalMapPoints) {
    pcl::PointCloud<pcl::PointXYZI>::Ptr source_imu(
      new pcl::PointCloud<pcl::PointXYZI>());
    pcl::transformPointCloud(
      *init_obs_data_, *source_imu, g_lidar_imu.matrix().cast<float>());

    pcl::NormalDistributionsTransform<pcl::PointXYZI, pcl::PointXYZI> ndt;
    ndt.setTransformationEpsilon(1e-4);
    ndt.setEuclideanFitnessEpsilon(1e-4);
    ndt.setMaximumIterations(25);
    ndt.setResolution(1.0);
    ndt.setInputTarget(local_map);
    ndt.setInputSource(source_imu);

    pcl::IterativeClosestPoint<pcl::PointXYZI, pcl::PointXYZI> icp;
    icp.setMaxCorrespondenceDistance(4.0);
    icp.setMaximumIterations(40);
    icp.setTransformationEpsilon(1e-4);
    icp.setEuclideanFitnessEpsilon(1e-4);
    icp.setRANSACIterations(0);
    icp.setInputTarget(local_map);
    icp.setInputSource(source_imu);

    pcl::PointCloud<pcl::PointXYZI>::Ptr aligned(
      new pcl::PointCloud<pcl::PointXYZI>());
    ndt.align(*aligned, initial_transform.cast<float>());
    icp.align(*aligned, ndt.getFinalTransformation());

    if (icp.hasConverged() && icp.getFitnessScore() <= 1.5) {
      final_transform = icp.getFinalTransformation().cast<scalar>();
      const M4 correction = initial_transform.inverse() * final_transform;
      const scalar translation_correction =
        correction.block<3, 1>(0, 3).norm();
      const scalar rotation_correction_deg =
        Eigen::AngleAxis<scalar>(correction.block<3, 3>(0, 0)).angle() *
        180.0 / M_PI;
      LOG(INFO) << GREEN
                << " ---> Local single-scan ICP accepted. FitnessScore: "
                << icp.getFitnessScore()
                << ", translation correction: " << translation_correction
                << " m, rotation correction: " << rotation_correction_deg
                << " deg" << RESET;
    } else {
      LOG(WARNING) << YELLOW
                   << " ---> Local single-scan ICP failed. FitnessScore: "
                   << icp.getFitnessScore() << "; using BBS+IMU pose" << RESET;
    }
  } else {
    LOG(WARNING) << YELLOW
                 << " ---> Local refinement map has too few points; "
                 << "using BBS+IMU pose" << RESET;
  }

  LOG(INFO) << "\n" << final_transform;

  ESKF::Options options;
  options.gyro_var_ = g_imu_ng;
  options.acce_var_ = g_imu_na;
  options.bias_gyro_var_ = g_imu_nbg;
  options.bias_acce_var_ = g_imu_nba;
  options.num_iterations_ = g_kf_max_iterations;
  options.quit_eps_ = g_kf_quit_eps;

  float imu_scale = g_gravity_norm / mean_acce.norm();
  kf_->SetInitialConditions(
    options, mean_gyro, V3::Zero(), imu_scale, ref_gravity);
  auto state = kf_->GetSysState();
  state.R = SO3(final_transform.block<3, 3>(0, 0));
  state.p = final_transform.block<3, 1>(0, 3);
  state.timestamp =
    data_wrapper_->replay_sensor_data_after(matched_lidar_.end_time);
  kf_->SetX(state);
  kf_->SetLastObsTime(state.timestamp);
  sys_init_pose_ = kf_->GetSE3();

  point_map_->clear();
  point_map_.reset(new PointCloudType());
  init_obs_data_->clear();
  init_obs_data_ = nullptr;
  matched_lidar_.pc.reset();
  matched_lidar_ready_ = false;
  data_wrapper_->set_initial_data(
    re_init_pose_, flg_get_init_guess_, initial_guess_ready_,
    matched_lidar_, matched_lidar_ready_, true);
  if (is_bbs_candidate) {
    data_wrapper_->report_relocation_verification(true);
  }

  return true;
}


void SuperLIOReLoc::UpdateMap() {
  if(g_update_map){
    static int __update_delay = 100;
    if(__update_delay > 0){
      __update_delay--;
      std::cout << "Update map Delay: " << 100 - __update_delay << " %" << std::endl;
      return;
    }
  }

  const size_t ptsize = ds_undistort_->size();
  if (ptsize == 0) return;
  
  last_pose_ = kf_->GetSE3();
  points_world_v3_.resize(ptsize);
  
  const auto R = last_pose_.R_;
  const auto t = last_pose_.t_;
  
  for (size_t i = 0; i < ptsize; ++i) {
    const auto& pt = points_body_v3_[i];
    points_world_v3_[i] = R * pt + t;
  }
  
  ivox_->insert(points_world_v3_);

}


void SuperLIOReLoc::Output() {
  auto state = kf_->GetNavState();
  data_wrapper_->pub_lidar_odom(state);
  data_wrapper_->pub_cloud_body(ds_undistort_, state.timestamp);

  Eigen::Matrix4f transformation = Eigen::Matrix4f::Identity();
  transformation.block<3, 3>(0, 0) = state.R.R_.cast<float>();
  transformation.block<3, 1>(0, 3) = state.p.cast<float>();

  CloudPtr world_pc(new PointCloudType());
  
  if(g_visual_map){
    static int count = -1;
    count++;
    if(count % g_pub_step != 0){
      return;
    }
    count = 0;
    if(g_visual_dense){
      pcl::transformPointCloud(*scan_undistort_full_, *world_pc, transformation);
      data_wrapper_->pub_cloud_world(world_pc, state.timestamp);
    }else{
      pcl::transformPointCloud(*ds_undistort_, *world_pc, transformation);
      data_wrapper_->pub_cloud_world(world_pc, state.timestamp);
    }
  }

}



} // namespace END.
