

#include "lio/params.h"

using namespace std;
using namespace BASIC;

namespace LI2Sup{

  const std::string g_root_dir = std::string(ROOT);
  std::atomic<bool> g_flag_run = true; 
  bool g_flg_map_init = true;

  /// evaluation
  bool g_time_eva = false;

  bool   g_save_map;
  bool   g_merge_map_fragments;
  bool   g_if_filter; 
  string g_save_map_dir;
  string g_map_name;
  string g_map_path;
  float  g_map_ds_size;
  int    g_pcd_save_interval;
  
  string g_imu_topic;
  string g_lidar_topic;
  string g_map_frame = "map";
  string g_odom_frame = "odom";
  string g_body_frame = "base_link_dog";
  string g_lidar_frame = "";
  bool   g_publish_tf = true;
  int    g_output_queue_depth = 128;
  bool   g_imu_reliable = false;
  int    g_imu_queue_depth = 2000;
  int    g_lidar_queue_depth = 64;
  bool   g_publish_high_rate_odom = true;

  int    g_lidar_type;
  float  g_blind2;
  float  g_base_blind2 = 0.0f;
  float  g_maxrange2;
  int    g_filter_rate;
  bool   g_enable_downsample;
  float  g_voxel_fliter_size;
  float  g_output_blind2;

  int    g_init_min_imu_count = 50;
  int    g_init_map_init_frames = 4;
  bool   g_init_moving_start_enable = false;
  double g_init_moving_max_gyro_rad_s = 0.02;
  double g_init_moving_max_gyro_std_rad_s = 0.02;
  double g_init_moving_max_acc_std = 0.15;
  double g_init_moving_vel_std = 2.0;

  int    g_imu_type;
  double g_gravity_norm = 9.7946;
  double g_imu_na;
  double g_imu_ng;
  double g_imu_nba;
  double g_imu_nbg;

  SE3 g_lidar_imu;
  SE3 g_odom_robo;
  M3  g_lidar_robo_yaw;
  Eigen::Matrix3d g_lidar_imu_R_d = Eigen::Matrix3d::Identity();
  Eigen::Vector3d g_lidar_imu_t_d = Eigen::Vector3d::Zero();
  Eigen::Matrix3d g_odom_robo_R_d = Eigen::Matrix3d::Identity();
  Eigen::Vector3d g_odom_robo_t_d = Eigen::Vector3d::Zero();
  int g_tbb_threads = 0;
  string g_deskewed_scan_topic = "/super_lio/deskewed_scan";
  string g_output_deskewed_source = "localization";

  /// hash_map
  std::size_t g_ivox_capacity = 100000;
  float       g_ivox_resolution = 0.5;

  /// kf
  int g_kf_type = 1;                // 1: ESKF, 2: InESKF
  int g_kf_max_iterations = 4;
  bool g_kf_align_gravity = true;
  double g_kf_quit_eps;

  /// submap 
  double g_submap_resolution;
  int    g_submap_capacity;

  /// output
  bool g_2_robot    = false;
  bool g_2_plan_env_world = false; 
  bool g_2_plan_env_body  = false;
  bool g_2_ml_map = false;
  bool g_visual_map = true;
  bool g_visual_dense = false;
  int  g_pub_step;

  /// for planner
  bool g_planner_enable;

  ResidualType g_residual_type = PROB;

  /// for relocation
  bool g_update_map = false;
  bool g_wait_for_coarse_guess = false;
  string g_coarse_guess_topic = "/lio/relocation/coarse_guess";
  double g_coarse_guess_max_age_sec = 2.0;
  double g_init_px, g_init_py, g_init_pz, g_init_roll, g_init_pitch, g_init_yaw;

}
