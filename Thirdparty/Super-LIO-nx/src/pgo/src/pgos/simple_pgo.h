#pragma once
#include "commons.h"
#include <cstdint>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/registration/icp.h>
#include <gtsam/geometry/Rot3.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/nonlinear/Values.h>
#include <gtsam/slam/PriorFactor.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>

struct KeyPoseWithCloud
{
  M3D r_local;
  V3D t_local;
  M3D r_global;
  V3D t_global;
  double time;
  CloudType::Ptr body_cloud;
};
struct LoopPair
{
  size_t source_id;
  size_t target_id;
  M3D r_offset;
  V3D t_offset;
  double score;
};

struct Config
{
  double key_pose_delta_deg = 10;
  double key_pose_delta_trans = 1.0;
  double loop_search_radius = 1.0;
  double loop_time_tresh = 60.0;
  double loop_score_tresh = 0.15;
  int loop_submap_half_range = 5;
  double submap_resolution = 0.1;
  double min_loop_detect_duration = 10.0;
  bool scan_context_enabled = true;
  int scan_context_num_rings = 20;
  int scan_context_num_sectors = 60;
  double scan_context_max_radius = 80.0;
  double scan_context_lidar_height = 2.0;
  int scan_context_history_frames = 0;
  double scan_context_distance_threshold = 0.78;
  int scan_context_query_interval = 5;
  int scan_context_ring_key_candidates = 20;
  int scan_context_num_candidates = 1;
  int scan_context_candidate_separation = 10;
  int scan_context_min_confirmations = 2;
  int scan_context_target_consistency = 15;
  double scan_context_yaw_consistency_deg = 15.0;
  int scan_context_bbs_cooldown_keyframes = 50;
  double bbs_source_resolution = 0.5;
  double bbs_min_level_resolution = 0.5;
  int bbs_max_level = 6;
  double bbs_xy_search_range = 10.0;
  double bbs_z_search_range = 3.0;
  double bbs_roll_pitch_search_deg = 7.0;
  double bbs_yaw_search_deg = 180.0;
  double bbs_score_threshold_percentage = 0.25;
  std::string bbs_backend = "cpu";
  int bbs_num_threads = 4;
  int bbs_timeout_ms = 3000;
  double loop_overlap_distance = 0.5;
  double loop_min_source_overlap = 0.5;
  double loop_max_icp_refinement_translation = 3.0;
  double loop_max_icp_refinement_rotation_deg = 10.0;
  double loop_rotation_sigma_deg = 2.0;
  double loop_translation_sigma = 0.5;
  double loop_huber_threshold = 10.0;
  bool second_pass_enabled = false;
  double second_pass_search_radius = 2.0;
  int second_pass_top_k = 3;
  double second_pass_cluster_radius = 10.0;
  int second_pass_nms_separation = 15;
  int second_pass_max_loops_per_region = 2;
  bool loop_search_xy_only = false;
  bool loop_debug = false;
  int forced_loop_target = -1;
  int forced_loop_source = -1;
  bool forced_loop_only = false;
  bool evaluate_all_candidates = false;
};

struct SecondPassLoop
{
  size_t source_id;
  size_t target_id;
  double fitness;
  double source_overlap;
};

struct SecondPassStats
{
  uint64_t candidates = 0;
  uint64_t icp_attempts = 0;
  uint64_t gate_passed = 0;
  uint64_t added = 0;
  std::vector < SecondPassLoop > loops;
};

struct LoopSearchStats
{
  uint64_t search_calls = 0;
  uint64_t radius_candidates = 0;
  uint64_t time_candidates = 0;
  uint64_t forced_candidates = 0;
  uint64_t scan_context_queries = 0;
  uint64_t scan_context_candidates = 0;
  uint64_t scan_context_confirmed = 0;
  uint64_t scan_context_cooldown_rejected = 0;
  uint64_t bbs_attempts = 0;
  uint64_t bbs_localized = 0;
  uint64_t bbs_rejected = 0;
  uint64_t icp_attempts = 0;
  uint64_t icp_converged = 0;
  uint64_t fitness_rejected = 0;
  uint64_t overlap_rejected = 0;
  uint64_t refinement_rejected = 0;
  uint64_t accepted = 0;
};

class SimplePGO
{
public:
  SimplePGO(const Config & config);

  bool isKeyPose(const PoseWithTime & pose);

  bool addKeyPose(const CloudWithPose & cloud_with_pose);

  bool hasLoop() {return m_cache_pairs.size() > 0;}

  bool searchForLoopPairs();

  void smoothAndUpdate();

  size_t runSecondPass();

  CloudType::Ptr getSubMap(int idx, int half_range, double resolution);
  std::vector < std::pair < size_t, size_t >> &historyPairs() {
    return m_history_pairs;
  }
  std::vector < KeyPoseWithCloud > &keyPoses() {
    return m_key_poses;
  }

  M3D offsetR() {return m_r_offset;}
  V3D offsetT() {return m_t_offset;}
  double lastLoopScore() const {return m_last_loop_score;}
  const LoopSearchStats & loopStats() const {return m_loop_stats;}
  const SecondPassStats & secondPassStats() const {return m_second_pass_stats;}

private:
  struct ScanContextDescriptor
  {
    Eigen::MatrixXf matrix;
    Eigen::VectorXf ring_key;
  };

  struct ScanContextCandidate
  {
    size_t target_id;
    double distance;
    double yaw_rad;
  };

  ScanContextDescriptor makeScanContext(const CloudType::ConstPtr & cloud) const;
  std::pair < double, double > compareScanContexts(
    const ScanContextDescriptor & target,
    const ScanContextDescriptor & source) const;
  std::vector < ScanContextCandidate > findScanContextCandidates(size_t source_idx);
  CloudType::Ptr getLocalSubMap(int idx, int half_range, double resolution);
  bool findBbsInitialGuess(
    size_t target_idx, size_t source_idx, double yaw_rad,
    M4F & initial_guess, double & score_percentage);
  double sourceOverlap(
    const CloudType::ConstPtr & source,
    const CloudType::ConstPtr & target,
    double max_distance) const;
  bool evaluateLoopPair(
    size_t target_idx, size_t source_idx, bool forced,
    bool use_bbs = false, double scan_context_yaw = 0.0);

  Config m_config;
  LoopSearchStats m_loop_stats;
  SecondPassStats m_second_pass_stats;
  bool m_second_pass_completed = false;
  std::vector < KeyPoseWithCloud > m_key_poses;
  std::vector < ScanContextDescriptor > m_scan_contexts;
  bool m_has_pending_scan_context = false;
  size_t m_pending_scan_context_target = 0;
  size_t m_pending_scan_context_source = 0;
  double m_pending_scan_context_yaw = 0.0;
  int m_pending_scan_context_confirmations = 0;
  bool m_has_last_bbs_attempt = false;
  size_t m_last_bbs_target = 0;
  size_t m_last_bbs_source = 0;
  std::vector < std::pair < size_t, size_t >> m_history_pairs;
  std::vector < LoopPair > m_cache_pairs;
  M3D m_r_offset;
  V3D m_t_offset;
  double m_last_loop_score = 0.0;
  std::shared_ptr < gtsam::ISAM2 > m_isam2;
  gtsam::Values m_initial_values;
  gtsam::NonlinearFactorGraph m_graph;
  pcl::IterativeClosestPoint < PointType, PointType > m_icp;
};
