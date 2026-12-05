
#include "lio/super_lio.h"

#include <algorithm>
#include <iterator>
#include <sys/resource.h>
#include <tbb/parallel_for.h>
#include <tbb/blocked_range.h>
#include <tbb/concurrent_vector.h>
#include <tbb/enumerable_thread_specific.h>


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


void SuperLIO::init(){
  g_flg_map_init = true;
  frame_num_ = 0;
  kf_init_imu_count_ = 0;
  kf_init_mean_gyro_ = V3::Zero();
  kf_init_mean_acce_ = V3::Zero();
  kf_init_mean_gyro_d_ = Eigen::Vector3d::Zero();
  kf_init_mean_acce_d_ = Eigen::Vector3d::Zero();
  kf_init_m2_gyro_d_ = Eigen::Vector3d::Zero();
  kf_init_m2_acce_d_ = Eigen::Vector3d::Zero();
  moving_start_detected_ = false;
  target_map_init_frames_ = std::max(1, g_init_map_init_frames);
  scan_wait_num_ = 0;
  rm_pcd_dir_done_ = false;
  visual_pub_count_ = -1;
  kf_init_frames_consumed_ = 0;
  map_init_frames_consumed_ = 0;
  output_frames_emitted_ = 0;

  if (g_tbb_threads > 0) {
    tbb_control_ = std::make_unique<tbb::global_control>(
        tbb::global_control::max_allowed_parallelism,
        static_cast<std::size_t>(g_tbb_threads));
  } else {
    tbb_control_.reset();
  }

  ivox_.reset(new OctVoxMapType(OctVoxMapType::Options{g_ivox_resolution, g_ivox_capacity}));
  kf_.reset(new ESKF());
  data_wrapper_->setESKF(kf_);
  
  scan_undistort_full_.reset(new PointCloudType());
  localization_cloud_.reset(new PointCloudType());
  ds_undistort_.reset(new PointCloudType());
  world_pc_.reset(new PointCloudType());
  ds_world_.reset(new PointCloudType());

  if(g_save_map){
    point_map_.reset(new PointCloudType());
  }
  
  points_world_v3_.reserve(21000);
  effect_mask_.assign(20000, 0);
  effect_knn_mask_.assign(20000, 0);
  abcd_vec_.resize(20000);
  effect_knn_idxs_.resize(20000);
  voxel_grid_fliter_.setLeafSize(g_voxel_fliter_size);

  state_fn_ = &SuperLIO::stateWaitKFInit;

  LOG(INFO) << GREEN << " ---> [SuperLIO]: initialized." << RESET;
}


void SuperLIO::stateWaitKFInit()
{
  ++kf_init_frames_consumed_;
  if (kf_init()) {
    if (moving_start_detected_ && target_map_init_frames_ <= 1) {
      if (map_init()) {
        kf_->init_ = true;
        kf_->PublishForwardSnapshot(true);
        state_fn_ = &SuperLIO::stateProcess;
        LOG(INFO) << GREEN << " ---> [SuperLIO]: KF + moving-start single-frame map init done" << RESET;
        return;
      }
    }
    state_fn_ = &SuperLIO::stateWaitMapInit;
    LOG(INFO) << GREEN << " ---> [SuperLIO]: KF init done" << RESET;
  }
}

void SuperLIO::stateWaitMapInit()
{
  ++map_init_frames_consumed_;
  if (map_init()) {
    kf_->init_ = true;
    kf_->PublishForwardSnapshot(true);
    state_fn_ = &SuperLIO::stateProcess;
    LOG(INFO) << GREEN << " ---> [SuperLIO]: Map init done" << RESET;
  }
}

void SuperLIO::process(){
  processOnce();
}

bool SuperLIO::processOnce(){
  if(!data_wrapper_->sync_measure(measures_)){
    return false;
  }
  (this->*state_fn_)();
  return true;
}


bool SuperLIO::kf_init(){
  for (const auto& imu : measures_.imu) {
    kf_init_imu_count_++;
    const Eigen::Vector3d gyr_d = imu.gyr.cast<double>();
    const Eigen::Vector3d acc_d = imu.acc.cast<double>();
    const Eigen::Vector3d dg = gyr_d - kf_init_mean_gyro_d_;
    kf_init_mean_gyro_d_ += dg / static_cast<double>(kf_init_imu_count_);
    kf_init_m2_gyro_d_ += dg.cwiseProduct(gyr_d - kf_init_mean_gyro_d_);
    const Eigen::Vector3d da = acc_d - kf_init_mean_acce_d_;
    kf_init_mean_acce_d_ += da / static_cast<double>(kf_init_imu_count_);
    kf_init_m2_acce_d_ += da.cwiseProduct(acc_d - kf_init_mean_acce_d_);
  }
  kf_init_mean_gyro_ = kf_init_mean_gyro_d_.cast<scalar>();
  kf_init_mean_acce_ = kf_init_mean_acce_d_.cast<scalar>();

  const int min_imu_count = std::max(1, g_init_min_imu_count);
  if (kf_init_imu_count_ < min_imu_count) {
    return false;
  }

  const double acc_norm_d = kf_init_mean_acce_d_.norm();
  if (!std::isfinite(acc_norm_d) || acc_norm_d < 1e-3) {
    return false;
  }

  const double var_denom = static_cast<double>(std::max(1, kf_init_imu_count_ - 1));
  const Eigen::Vector3d std_gyro = (kf_init_m2_gyro_d_ / var_denom).cwiseMax(0.0).cwiseSqrt();
  const Eigen::Vector3d std_acce = (kf_init_m2_acce_d_ / var_denom).cwiseMax(0.0).cwiseSqrt();

  moving_start_detected_ = false;
  if (g_init_moving_start_enable) {
    const bool high_gyro =
        (g_init_moving_max_gyro_rad_s > 0.0) &&
        (kf_init_mean_gyro_d_.norm() > g_init_moving_max_gyro_rad_s);
    const bool high_gyro_std =
        (g_init_moving_max_gyro_std_rad_s > 0.0) &&
        (std_gyro.norm() > g_init_moving_max_gyro_std_rad_s);
    const bool high_acc_std =
        (g_init_moving_max_acc_std > 0.0) &&
        (std_acce.norm() > g_init_moving_max_acc_std);
    moving_start_detected_ = high_gyro || high_gyro_std || high_acc_std;
  }

  V3 gravity = - kf_init_mean_acce_ * g_gravity_norm / kf_init_mean_acce_.norm();
  V3 ref_gravity(0, 0, - g_gravity_norm);
  M3 init_rot = Quat::FromTwoVectors(gravity, ref_gravity).toRotationMatrix();
  V3 n = init_rot.col(0);
  double yaw = atan2(n(1), n(0));

  M3 R_yaw_inv = Eigen::AngleAxis<scalar>(-yaw, V3::UnitZ()).toRotationMatrix(); 

  // init_rot represents the IMU orientation after gravity alignment (level orientation).
  // Perform LiDAR leveling correction, then transform the orientation into the robot frame.
  M3 rot = g_lidar_robo_yaw * R_yaw_inv * init_rot;  

  ESKF::Options options;
  options.gyro_var_ = g_imu_ng;
  options.acce_var_ = g_imu_na;
  options.bias_gyro_var_ = g_imu_nbg;
  options.bias_acce_var_ = g_imu_nba;
  options.num_iterations_ = g_kf_max_iterations;
  options.quit_eps_ = g_kf_quit_eps;

  V3 init_bg = kf_init_mean_gyro_;
  V3 init_ba = V3::Zero();
  float imu_scale = static_cast<float>(g_gravity_norm / kf_init_mean_acce_.norm());

  if (moving_start_detected_) {
    init_bg = V3::Zero();
    init_ba = V3::Zero();
    imu_scale = (acc_norm_d > 3.0) ? 1.0f : static_cast<float>(g_gravity_norm / acc_norm_d);
    target_map_init_frames_ = 1;
    LOG(INFO) << YELLOW << " ---> [SuperLIO]: moving-start detected (n_imu=" << kf_init_imu_count_
              << ", ||mean_gyr||=" << kf_init_mean_gyro_d_.norm()
              << ", ||std_gyr||=" << std_gyro.norm()
              << ", ||std_acc||=" << std_acce.norm()
              << "), zeroing biases & enabling single-frame map init (vel_std="
              << g_init_moving_vel_std << ")" << RESET;
  } else {
    target_map_init_frames_ = std::max(1, g_init_map_init_frames);
  }

  kf_->SetInitialConditions(options, init_bg, init_ba, imu_scale, ref_gravity);
  if (moving_start_detected_ && g_init_moving_vel_std > 0.0) {
    kf_->SetInitialVelocityVariance(
        static_cast<float>(g_init_moving_vel_std * g_init_moving_vel_std));
  }
  auto state = kf_->GetSysState();
  state.R = SO3(rot);
  // Place the initial robot origin at [0, 0, 0] even when starting on a slope.
  state.p = state.R.R_ * (g_odom_robo.R_ * g_odom_robo.t_);
  state.timestamp = measures_.imu.back().secs;
  kf_->SetX(state, measures_.imu.back().stamp_ns);
  sys_init_pose_ = kf_->GetSE3();
  return true;
}


bool SuperLIO::map_init(){
  frame_num_++;

  const auto& raw_pts = measures_.lidar.pc->points;
  const std::size_t ptsize = raw_pts.size();
  points_world_v3_.clear();
  points_world_v3_.reserve(ptsize);

  const SE3 transform = sys_init_pose_ * g_lidar_imu;
  const M3 R_B_I = g_odom_robo.R_.transpose();
  const V3 t_B_I = g_odom_robo.t_;

  const bool use_rot_deskew = moving_start_detected_ && measures_.imu.size() >= 2;
  std::vector<std::pair<double, Quat>> rel_rots;
  if (use_rot_deskew) {
    const std::size_t m = measures_.imu.size();
    rel_rots.resize(m);
    rel_rots[m - 1] = {measures_.imu[m - 1].secs, Quat::Identity()};
    for (std::size_t k = m - 1; k > 0; --k) {
      const auto& im_prev = measures_.imu[k - 1];
      const auto& im_next = measures_.imu[k];
      const double dt = (im_next.stamp_ns > 0 && im_prev.stamp_ns > 0)
                            ? static_cast<double>(im_next.stamp_ns - im_prev.stamp_ns) * 1e-9
                            : (im_next.secs - im_prev.secs);
      if (dt > 0.0) {
        const V3 w_mid = 0.5f * (im_prev.gyr + im_next.gyr);
        const Quat dq(SO3::Exp(-w_mid, static_cast<scalar>(dt)).R_);
        rel_rots[k - 1] = {im_prev.secs, (rel_rots[k].second * dq).normalized()};
      } else {
        rel_rots[k - 1] = {im_prev.secs, rel_rots[k].second};
      }
    }
  }

  for (std::size_t idx = 0; idx < ptsize; ++idx) {
    const auto& point_pcl = raw_pts[idx];
    if (!std::isfinite(point_pcl.x) || !std::isfinite(point_pcl.y) || !std::isfinite(point_pcl.z)) {
      continue;
    }
    const V3 point_lidar(point_pcl.x, point_pcl.y, point_pcl.z);
    V3 point_imu = g_lidar_imu * point_lidar;
    if (use_rot_deskew) {
      const double query_time = measures_.lidar.start_time + point_pcl.offset_time;
      Quat q_rel = Quat::Identity();
      if (query_time <= rel_rots.front().first) {
        const double dt_pre = std::clamp(rel_rots.front().first - query_time, 0.0, 0.05);
        const Quat dq_pre(SO3::Exp(-measures_.imu.front().gyr, static_cast<scalar>(dt_pre)).R_);
        q_rel = (rel_rots.front().second * dq_pre).normalized();
      } else if (query_time < rel_rots.back().first) {
        const auto next = std::upper_bound(
            rel_rots.begin(), rel_rots.end(), query_time,
            [](double t, const std::pair<double, Quat>& entry) { return t < entry.first; });
        if (next != rel_rots.begin() && next != rel_rots.end()) {
          const auto prev = std::prev(next);
          const double span = next->first - prev->first;
          if (span > 0.0) {
            const scalar frac = static_cast<scalar>((query_time - prev->first) / span);
            q_rel = prev->second.slerp(frac, next->second);
          } else {
            q_rel = prev->second;
          }
        }
      }
      point_imu = q_rel.toRotationMatrix() * point_imu;
    }
    if (point_imu.squaredNorm() <= g_blind2) {
      continue;
    }
    if (g_base_blind2 > 0.0f) {
      const V3 point_base = R_B_I * point_imu + t_B_I;
      const float base_r2 = point_base.squaredNorm();
      if (base_r2 <= g_base_blind2 || base_r2 >= g_maxrange2) {
        continue;
      }
    }
    points_world_v3_.push_back(use_rot_deskew ? (sys_init_pose_ * point_imu)
                                              : (transform * point_lidar));
  }

  ivox_->insert(points_world_v3_);
  kf_->SetLastObsTime(measures_.lidar.end_time, measures_.lidar.end_time_ns);

  if (frame_num_ >= target_map_init_frames_) {
    if (!measures_.imu.empty()) {
      kf_->SeedIntegrationAnchor(measures_.imu.back());
    }
    g_flg_map_init = false;
    return true;
  }
  return false;
}


void SuperLIO::stateProcess(){
  frame_num_++;
  if(g_time_eva){
    time_record_.Evaluate([this](){Propagation_Undistort();}, "[Undistort]");
    time_record_.Evaluate([this]() { DownSample(); }, "[DownSample]");
    time_record_.Evaluate([this]() { Observe(); }, "[Observe]");
    time_record_.Evaluate([this]() { UpdateMap(); }, "[UpdateMap]");
  }else{
    Propagation_Undistort();
    DownSample();
    Observe();
    UpdateMap();
  }
  Output();
  caceData();
}


CloudPtr SuperLIO::mapCloudForSaving(){
  auto state = kf_->GetNavState();
  Eigen::Matrix4f transformation = Eigen::Matrix4f::Identity();
  transformation.block<3, 3>(0, 0) = state.R.R_.cast<float>();
  transformation.block<3, 1>(0, 3) = state.p.cast<float>();
  CloudPtr cloud(new PointCloudType());
  if(g_if_filter){
    pcl::transformPointCloud(*ds_undistort_, *cloud, transformation);
  }else{
    pcl::transformPointCloud(*scan_undistort_full_, *cloud, transformation);
  }
  return cloud;
}

void SuperLIO::caceData(){
  if(!g_save_map) return;
  world_pc_ = mapCloudForSaving();

  if(!world_pc_->empty()){
    *point_map_ += *world_pc_;
    scan_wait_num_++;
  }

  if(g_pcd_save_interval < 0) {
    scan_wait_num_ = 0;
    return;
  }

  if(!rm_pcd_dir_done_){
    rm_pcd_dir_done_ = true;
    std::string cmd = "rm -rf " + g_save_map_dir + "/PCD";
    [[maybe_unused]] int res;
    res = system(cmd.c_str());
    cmd = "mkdir -p " + g_save_map_dir + "/PCD";
    res = system(cmd.c_str());
  }

  if (point_map_->size() > 0 && scan_wait_num_ >= g_pcd_save_interval) {
    pcd_index_++;
    std::string map_name(std::string(g_save_map_dir + "/PCD/scans_") + std::to_string(pcd_index_) +
                               std::string(".pcd"));
    LOG(INFO) << GREEN << " ---> current scan saved to /PCD/scans_" << pcd_index_ << "  size:  " << point_map_->size() << RESET;
    pcl::io::savePCDFileBinary(map_name, *point_map_);
    point_map_->clear();
    scan_wait_num_ = 0;
  }
}


void SuperLIO::ProcessCaceMap(){
  mergeFragments(g_save_map_dir + "/PCD", g_save_map_dir + "/" + g_map_name);
}


bool SuperLIO::mergeFragments(
  const std::string& pcd_folder, const std::string& output_map_name){
  namespace fs = std::filesystem;

  LOG(INFO) << YELLOW << " ---> Merging PCD fragments in: " << pcd_folder << RESET;

  PointCloudType::Ptr merged_map(new PointCloudType());

  int count = 0;
  for (const auto& entry : fs::directory_iterator(pcd_folder)) {
    if (entry.path().extension() == ".pcd" &&
      entry.path().filename().string().find("scans_") != std::string::npos) {
      PointCloudType::Ptr tmp_cloud(new PointCloudType());
      if (pcl::io::loadPCDFile<PointType>(entry.path().string(), *tmp_cloud) == 0) {
        *merged_map += *tmp_cloud;
        count++;
      } else {
        LOG(WARNING) << RED << " ---> Failed to load: " << entry.path().string() << RESET;
      }
    }
  }

  LOG(INFO) << YELLOW << " ---> Total merged fragments: " << count << RESET;

  PointCloudType filtered_map;

  if(g_if_filter){
    LOG(INFO) << YELLOW << " ---> Downsampling merged map before final save..." << RESET;
    pcl::VoxelGrid<PointType> voxel_filter;
    voxel_filter.setLeafSize(g_map_ds_size, g_map_ds_size, g_map_ds_size);

    voxel_filter.setInputCloud(merged_map);
    voxel_filter.filter(filtered_map);
  }else{
    LOG(INFO) << YELLOW << " ---> Not Downsampling merged map before final save..." << RESET;
    filtered_map = *merged_map;
  }

  if (filtered_map.empty()) return false;
  filtered_map.width = filtered_map.size();
  filtered_map.height = 1;
  filtered_map.is_dense = false;

  const std::string temporary = output_map_name + ".tmp";
  if (pcl::io::savePCDFileBinary(temporary, filtered_map) != 0) return false;
  fs::rename(temporary, output_map_name);

  LOG(INFO) << GREEN << " ---> Final map saved to: " << output_map_name << RESET;
  LOG(INFO) << GREEN << " ---> Final map size: " << filtered_map.size() << RESET;
  return true;
}


bool SuperLIO::savePendingFragment(){
  if(!g_save_map || g_pcd_save_interval <= 0 || !point_map_ || point_map_->empty()) {
    return false;
  }
  std::filesystem::create_directories(g_save_map_dir + "/PCD");
  pcd_index_++;
  std::string map_name(std::string(g_save_map_dir + "/PCD/scans_") + std::to_string(pcd_index_) +
                           std::string(".pcd"));
  LOG(INFO) << GREEN << " ---> current scan saved to /PCD/scans_" << pcd_index_
            << "  size:  " << point_map_->size() << RESET;
  if (pcl::io::savePCDFileBinary(map_name, *point_map_) != 0) {
    pcd_index_--;
    return false;
  }
  point_map_->clear();
  return true;
}


bool SuperLIO::saveMapSnapshot(const std::string& snapshot_dir){
  namespace fs = std::filesystem;
  if(!g_save_map || g_pcd_save_interval <= 0) return false;
  savePendingFragment();

  const fs::path source_dir = fs::path(g_save_map_dir) / "PCD";
  const fs::path snapshot_pcd_dir = fs::path(snapshot_dir) / "PCD";
  fs::create_directories(snapshot_pcd_dir);
  for (const auto& entry : fs::directory_iterator(source_dir)) {
    if (entry.is_regular_file() && entry.path().extension() == ".pcd" &&
        entry.path().filename().string().find("scans_") == 0) {
      fs::copy_file(
        entry.path(), snapshot_pcd_dir / entry.path().filename(),
        fs::copy_options::overwrite_existing);
    }
  }
  if(!g_merge_map_fragments) return true;
  return mergeFragments(snapshot_pcd_dir.string(), (fs::path(snapshot_dir) / g_map_name).string());
}


void SuperLIO::saveMap(){
  if(!g_save_map) return;
  if(g_pcd_save_interval > 0){
    LOG(INFO) << YELLOW << " ---> Saving last cace ... " << RESET;
    savePendingFragment();
    LOG(INFO) << GREEN << " ---> Save last cace success. " << RESET;
    if(g_merge_map_fragments){
      LOG(INFO) << YELLOW << " ---> Process cace map ... " << RESET;
      ProcessCaceMap();
      LOG(INFO) << GREEN << " ---> Process cace map success. " << RESET;
    }else{
      LOG(INFO) << GREEN << " ---> Keep PCD fragments as backup; skip frontend map merge. " << RESET;
    }
    return;
  }

  LOG(INFO) << YELLOW << " ---> Saving map..... " << RESET;
  if(!point_map_->empty()){
    std::string map_name = g_save_map_dir + "/" + g_map_name;
    LOG(INFO) << YELLOW << " ---> Save map to: " << map_name << RESET;
    pcl::VoxelGrid<PointType> voxel_fliter;
    PointCloudType latst_map;
    voxel_fliter.setInputCloud(point_map_);
    voxel_fliter.setLeafSize(g_map_ds_size, g_map_ds_size, g_map_ds_size);
    voxel_fliter.filter(latst_map);
    if(latst_map.size() > 0){
      latst_map.width = latst_map.size();
      latst_map.height = 1;
      latst_map.is_dense = false;
    }
    pcl::io::savePCDFileBinary(map_name, latst_map);
    LOG(INFO) << GREEN << " ---> Save map success. File: " << map_name << RESET;
    LOG(INFO) << GREEN << " ---> Map size: " << latst_map.size() << RESET;
  }
}


inline double get_cpu_time_seconds() {
  struct rusage usage;
  getrusage(RUSAGE_SELF, &usage);
  return usage.ru_utime.tv_sec + usage.ru_utime.tv_usec / 1e6 +
         usage.ru_stime.tv_sec + usage.ru_stime.tv_usec / 1e6;
}


void SuperLIO::Propagation_Undistort(){
  propagate_states_.clear();
  propagate_states_.emplace_back(kf_->GetDynamicState());
  kf_->SetObsTime(measures_.lidar.end_time, measures_.lidar.end_time_ns);
  for (auto &imu : measures_.imu) {
    kf_->Predict(imu);
    propagate_states_.emplace_back(kf_->GetDynamicState());
  }

  const M3 TLI_R = g_lidar_imu.R_;
  const V3 TLI_t = g_lidar_imu.t_;
  const SE3 T_end = kf_->GetSE3();
  const M3  R_inv = T_end.R_.transpose();
  const V3  T_end_t = T_end.t_;
  const double start_time = measures_.lidar.start_time;
  auto& raw_pc = measures_.lidar.pc;

  std::size_t ptsize = raw_pc->points.size();
  scan_undistort_full_->resize(ptsize); 

  tbb::parallel_for(
  tbb::blocked_range<size_t>(0, ptsize),
  [&](const tbb::blocked_range<size_t>& r) {
    for (size_t idx = r.begin(); idx < r.end(); ++idx) {  
      auto& pt_full = scan_undistort_full_->points[idx];
      const auto& pt = raw_pc->points[idx];
      pt_full.intensity = pt.intensity;
      const V3 raw_point(pt.x, pt.y, pt.z);
      V3 point_imu = TLI_R * raw_point + TLI_t;
      // Measurements at the last state (including snapshot lidars) need no interpolation.
      const double query_time = std::max(
        start_time + pt.offset_time, propagate_states_.front().time);
      if (query_time < propagate_states_.back().time) {
        const auto next = std::upper_bound(
          propagate_states_.begin(), propagate_states_.end(), query_time,
          [](double time, const DynamicState& state) { return time < state.time; });
        if (next != propagate_states_.begin() && next != propagate_states_.end()) {
          const auto previous = std::prev(next);
          const double span = next->time - previous->time;
          if (span > 0.0) {
            const double tau = query_time - previous->time;
            const double fraction = tau / span;
            const M3 rotation = Quat(previous->R).slerp(fraction, Quat(next->R)).toRotationMatrix();
            const V3 position = previous->p + previous->v * tau + 0.5 * next->a * tau * tau;
            point_imu = R_inv * (rotation * point_imu + position - T_end_t);
          }
        }
      }
      pt_full.x = point_imu.x();
      pt_full.y = point_imu.y();
      pt_full.z = point_imu.z();
    }
  });
}


void SuperLIO::DownSample(){
  localization_cloud_->clear();
  localization_cloud_->reserve(scan_undistort_full_->size());
  const M3 R_B_I = g_odom_robo.R_.transpose();
  const V3 t_B_I = g_odom_robo.t_;
  for (const auto& point : scan_undistort_full_->points) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
      continue;
    }
    const double range2 = point.x * point.x + point.y * point.y + point.z * point.z;
    if (range2 <= g_blind2) {
      continue;
    }
    if (g_base_blind2 > 0.0f) {
      const V3 p_base = R_B_I * V3(point.x, point.y, point.z) + t_B_I;
      const float base_r2 = p_base.squaredNorm();
      if (base_r2 <= g_base_blind2 || base_r2 >= g_maxrange2) {
        continue;
      }
    }
    localization_cloud_->push_back(point);
  }

  voxel_grid_fliter_.setInputCloud(localization_cloud_);
  voxel_grid_fliter_.filter(ds_undistort_);
}


struct ThreadACC{
  M6d HTVH = M6d::Zero();
  V6d HTVr = V6d::Zero();
  ThreadACC(): HTVH(M6d::Zero()), HTVr(V6d::Zero()) {}
};


void SuperLIO::Observe(){
  size_t ptsize = ds_undistort_->size();
  
  points_body_v3_.resize(ptsize);
  observe_lengths_.resize(ptsize);
  if (effect_mask_.size() < ptsize) {
    effect_mask_.resize(ptsize, 0);
    effect_knn_mask_.resize(ptsize, 0);
    abcd_vec_.resize(ptsize);
    effect_knn_idxs_.resize(ptsize);
  }

  effect_knn_num_ = ptsize;
  std::iota(effect_knn_idxs_.begin(), effect_knn_idxs_.begin() + ptsize, 0);

  for(size_t i = 0; i < ptsize; ++i){
    const auto& point_body_pcl = ds_undistort_->points[i];
    points_body_v3_[i] = V3(point_body_pcl.x, point_body_pcl.y, point_body_pcl.z);
    observe_lengths_[i] = points_body_v3_[i].norm();
  }

  ivox_->reset_max_group();
  int iter_num = 0;

  kf_->UpdateObserve([&, this](const ESKF::KFState &kf_state, M6 &HTVH, V6 &HTVr) {
    const SE3 pose = kf_state.pose;
    const bool need_converge = kf_state.need_converge;
    const M3d R_transpose = (pose.R_.transpose()).cast<double>();

    tbb::enumerable_thread_specific<ThreadACC> tls_acc;

    tbb::parallel_for(
      tbb::blocked_range<size_t>(0, effect_knn_num_),
      [&](const tbb::blocked_range<size_t>& r) {
        KNNHeapType top_K;
        auto& local_acc = tls_acc.local();
        for (size_t r_s = r.begin(); r_s < r.end(); ++r_s) {
          int idx = effect_knn_idxs_[r_s];
          V3& point_body = points_body_v3_[idx];
          V3 point_world = pose * point_body;

          if(!need_converge){
            top_K.reset();
            ivox_->getTopK(point_world, top_K);
            if(top_K.count < 4){
              effect_mask_[idx] = 0;
              effect_knn_mask_[idx] = 0;
              continue;
            }
            effect_knn_mask_[idx] = 1;
            effect_mask_[idx] = calc_plane_coeff(top_K.count, top_K.points_, abcd_vec_[idx]) ? 1 : 0;
          }

          if(!effect_mask_[idx]) continue;

          auto& abcd = abcd_vec_[idx];
          scalar error;
          effect_mask_[idx] = compute_error(abcd, point_world, observe_lengths_[idx], error) ? 1 : 0;
          if(!effect_mask_[idx]) continue;
          
          {
            V3d normvec(abcd[0], abcd[1], abcd[2]);
            V3d nb = R_transpose * normvec;
            V3d point_body_d = point_body.cast<double>();
            V6d J;
            J.head<3>() = point_body_d.cross(nb);
            J.tail<3>() = normvec;
      
            local_acc.HTVH += J * 1000 * J.transpose();
            local_acc.HTVr -= J * 1000 * error;
          }
        }
    });

    M6d sum_HTVH = M6d::Zero();
    V6d sum_HTVr = V6d::Zero();
    for(const auto& local_acc : tls_acc){
      sum_HTVH += local_acc.HTVH;
      sum_HTVr += local_acc.HTVr;
    }
    HTVH = sum_HTVH.cast<scalar>();
    HTVr = sum_HTVr.cast<scalar>();

    if(need_converge) return;

    int _effect_knn_num = 0;
    for(size_t i = 0; i < effect_knn_num_; ++i){
      int idx = effect_knn_idxs_[i];
      if(!effect_knn_mask_[idx]) continue;
      effect_knn_idxs_[_effect_knn_num] = idx;
      _effect_knn_num++;
    }

    // LOG(INFO) << "effect_knn_num_: " << effect_knn_num_ << ", _effect_knn_num: " << _effect_knn_num;
    effect_knn_num_ = _effect_knn_num;

    iter_num++;
  });

  frame_num_++;
}


void SuperLIO::UpdateMap() {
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


FrameOutput SuperLIO::buildFrameOutput() const {
  const auto state = kf_->GetNavState();
  FrameOutput out;
  out.stamp_ns = state.stamp_ns > 0 ? state.stamp_ns : measures_.lidar.end_time_ns;
  out.timestamp = state.timestamp;
  out.odom_frame = g_odom_frame;
  out.body_frame = g_body_frame;
  out.lidar_frame = !g_lidar_frame.empty() ? g_lidar_frame : measures_.lidar.frame_id;
  if (out.lidar_frame.empty()) {
    out.lidar_frame = "lidar";
  }

  const Eigen::Matrix3d R_O_I = state.R.R_.cast<double>();
  const Eigen::Vector3d t_O_I = state.p.cast<double>();
  out.robo_position = R_O_I * (-g_odom_robo_R_d * g_odom_robo_t_d) + t_O_I;
  out.robo_quat = Eigen::Quaterniond(R_O_I * g_odom_robo_R_d).normalized();
  out.imu_velocity_odom = state.v.cast<double>();
  out.imu_pose = state.GetSE3();

  const CloudPtr& source =
      (g_output_deskewed_source == "ds_undistort") ? ds_undistort_ : localization_cloud_;
  out.raw_points = measures_.lidar.pc ? measures_.lidar.pc->size() : 0;
  out.filtered_points = localization_cloud_ ? localization_cloud_->size() : 0;
  out.registration_points = ds_undistort_ ? ds_undistort_->size() : 0;

  CloudPtr lidar_cloud(new PointCloudType());
  if (source) {
    lidar_cloud->reserve(source->size());
    const Eigen::Matrix3d R_L_I = g_lidar_imu_R_d.transpose();
    const Eigen::Vector3d& t_I_L = g_lidar_imu_t_d;
    for (const auto& pt_i : source->points) {
      if (!std::isfinite(pt_i.x) || !std::isfinite(pt_i.y) || !std::isfinite(pt_i.z)) {
        continue;
      }
      const Eigen::Vector3d p_l = R_L_I * (Eigen::Vector3d(pt_i.x, pt_i.y, pt_i.z) - t_I_L);
      PointType pt_l{};
      pt_l.x = static_cast<float>(p_l.x());
      pt_l.y = static_cast<float>(p_l.y());
      pt_l.z = static_cast<float>(p_l.z());
      pt_l.intensity = pt_i.intensity;
      lidar_cloud->push_back(pt_l);
    }
    lidar_cloud->width = static_cast<uint32_t>(lidar_cloud->size());
    lidar_cloud->height = 1;
    lidar_cloud->is_dense = true;
  }
  out.lidar_cloud = std::move(lidar_cloud);
  return out;
}


void SuperLIO::Output(){
  ++output_frames_emitted_;
  auto state = kf_->GetNavState();
  const FrameOutput frame = buildFrameOutput();

  data_wrapper_->pub_deskewed_scan(frame);
  data_wrapper_->pub_lidar_odom(state);
  data_wrapper_->pub_cloud_body(ds_undistort_, state.timestamp);
  if (frame_callback_) {
    frame_callback_(frame);
  }

  Eigen::Matrix4f transformation = Eigen::Matrix4f::Identity();
  transformation.block<3, 3>(0, 0) = state.R.R_.cast<float>();
  transformation.block<3, 1>(0, 3) = state.p.cast<float>();

  CloudPtr world_pc(new PointCloudType());
  
  if(g_visual_map){
    visual_pub_count_++;
    if(g_pub_step <= 0 || visual_pub_count_ % g_pub_step != 0){
      return;
    }
    visual_pub_count_ = 0;
    if(g_visual_dense){
      pcl::transformPointCloud(*scan_undistort_full_, *world_pc, transformation);
      data_wrapper_->pub_cloud_world(world_pc, state.timestamp);
    }else{
      pcl::transformPointCloud(*ds_undistort_, *world_pc, transformation);
      data_wrapper_->pub_cloud_world(world_pc, state.timestamp);
    }
  }
}

void SuperLIO::printTimeRecord(){
  if(!g_time_eva) return;
  time_record_.PrintAll();
}

} // namespace END.
