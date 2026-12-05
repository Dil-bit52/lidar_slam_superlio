#include "simple_pgo.h"

#include <cpu_bbs3d/bbs3d.hpp>
#include <gpu_bbs3d/bbs3d.cuh>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>

#include <pcl/common/point_tests.h>
#include <gtsam/linear/LossFunctions.h>
#include <gtsam/linear/NoiseModel.h>

SimplePGO::SimplePGO(const Config & config)
: m_config(config)
{
  gtsam::ISAM2Params isam2_params;
  isam2_params.relinearizeThreshold = 0.01;
  isam2_params.relinearizeSkip = 1;
  m_isam2 = std::make_shared<gtsam::ISAM2>(isam2_params);
  m_initial_values.clear();
  m_graph.resize(0);
  m_r_offset.setIdentity();
  m_t_offset.setZero();

  if (m_config.scan_context_num_rings <= 0 ||
    m_config.scan_context_num_sectors <= 0 ||
    m_config.scan_context_max_radius <= 0.0 ||
    m_config.scan_context_history_frames < 0 ||
    m_config.scan_context_query_interval <= 0 ||
    m_config.scan_context_ring_key_candidates <= 0 ||
    m_config.scan_context_num_candidates <= 0 ||
    m_config.scan_context_candidate_separation < 0 ||
    m_config.scan_context_min_confirmations <= 0 ||
    m_config.scan_context_target_consistency < 0 ||
    m_config.scan_context_yaw_consistency_deg < 0.0 ||
    m_config.scan_context_bbs_cooldown_keyframes < 0 ||
    m_config.bbs_source_resolution <= 0.0 ||
    m_config.bbs_min_level_resolution <= 0.0 ||
    m_config.bbs_max_level < 0 ||
    m_config.bbs_xy_search_range <= 0.0 ||
    m_config.bbs_z_search_range <= 0.0 ||
    (m_config.bbs_backend != "cpu" && m_config.bbs_backend != "gpu") ||
    m_config.bbs_num_threads <= 0 ||
    m_config.bbs_timeout_ms <= 0 ||
    m_config.loop_overlap_distance <= 0.0 ||
    m_config.loop_min_source_overlap < 0.0 ||
    m_config.loop_min_source_overlap > 1.0 ||
    m_config.loop_max_icp_refinement_translation <= 0.0 ||
    m_config.loop_max_icp_refinement_rotation_deg <= 0.0 ||
    m_config.loop_rotation_sigma_deg <= 0.0 ||
    m_config.loop_translation_sigma <= 0.0 ||
    m_config.loop_huber_threshold <= 0.0 ||
    m_config.second_pass_search_radius <= 0.0 ||
    m_config.second_pass_top_k <= 0 ||
    m_config.second_pass_cluster_radius <= 0.0 ||
    m_config.second_pass_nms_separation < 0 ||
    m_config.second_pass_max_loops_per_region <= 0)
  {
    throw std::invalid_argument("invalid ScanContext, BBS, or loop overlap configuration");
  }

  m_icp.setMaximumIterations(50);
  m_icp.setMaxCorrespondenceDistance(10);
  m_icp.setTransformationEpsilon(1e-6);
  m_icp.setEuclideanFitnessEpsilon(1e-6);
  m_icp.setRANSACIterations(0);
}

bool SimplePGO::isKeyPose(const PoseWithTime & pose)
{
  if (m_key_poses.size() == 0) {
    return true;
  }
  const KeyPoseWithCloud & last_item = m_key_poses.back();
  double delta_trans = (pose.t - last_item.t_local).norm();
  double delta_deg = Eigen::Quaterniond(pose.r).angularDistance(
    Eigen::Quaterniond(
      last_item.r_local)) * 57.324;
  if (delta_trans > m_config.key_pose_delta_trans || delta_deg > m_config.key_pose_delta_deg) {
    return true;
  }
  return false;
}
bool SimplePGO::addKeyPose(const CloudWithPose & cloud_with_pose)
{
  bool is_key_pose = isKeyPose(cloud_with_pose.pose);
  if (!is_key_pose) {
    return false;
  }
  size_t idx = m_key_poses.size();
  M3D init_r = m_r_offset * cloud_with_pose.pose.r;
  V3D init_t = m_r_offset * cloud_with_pose.pose.t + m_t_offset;
  // 添加初始值
  m_initial_values.insert(idx, gtsam::Pose3(gtsam::Rot3(init_r), gtsam::Point3(init_t)));
  if (idx == 0) {
    // 添加先验约束
    gtsam::noiseModel::Diagonal::shared_ptr noise = gtsam::noiseModel::Diagonal::Variances(
      gtsam::Vector6::Ones() * 1e-12);
    m_graph.add(
      gtsam::PriorFactor<gtsam::Pose3>(
        idx,
        gtsam::Pose3(gtsam::Rot3(init_r), gtsam::Point3(init_t)), noise));
  } else {
    // 添加里程计约束
    const KeyPoseWithCloud & last_item = m_key_poses.back();
    M3D r_between = last_item.r_local.transpose() * cloud_with_pose.pose.r;
    V3D t_between = last_item.r_local.transpose() * (cloud_with_pose.pose.t - last_item.t_local);
    gtsam::noiseModel::Diagonal::shared_ptr noise =
      gtsam::noiseModel::Diagonal::Variances(
      (gtsam::Vector(
        6) << 1e-6, 1e-6, 1e-6, 1e-4, 1e-4, 1e-6).finished());
    m_graph.add(
      gtsam::BetweenFactor<gtsam::Pose3>(
        idx - 1, idx,
        gtsam::Pose3(gtsam::Rot3(r_between), gtsam::Point3(t_between)), noise));
  }
  KeyPoseWithCloud item;
  item.time = cloud_with_pose.pose.second;
  item.r_local = cloud_with_pose.pose.r;
  item.t_local = cloud_with_pose.pose.t;
  item.body_cloud = cloud_with_pose.cloud;
  item.r_global = init_r;
  item.t_global = init_t;
  m_key_poses.push_back(item);
  m_scan_contexts.push_back(
    makeScanContext(
      getLocalSubMap(
        static_cast<int>(idx), m_config.scan_context_history_frames,
        m_config.bbs_source_resolution)));
  return true;
}

SimplePGO::ScanContextDescriptor SimplePGO::makeScanContext(
  const CloudType::ConstPtr & cloud) const
{
  ScanContextDescriptor descriptor;
  descriptor.matrix = Eigen::MatrixXf::Zero(
    m_config.scan_context_num_rings, m_config.scan_context_num_sectors);
  const double sector_angle = 2.0 * M_PI / m_config.scan_context_num_sectors;
  for (const auto & point : *cloud) {
    if (!pcl::isFinite(point)) {
      continue;
    }
    const double radius = std::hypot(point.x, point.y);
    if (radius <= 0.0 || radius > m_config.scan_context_max_radius) {
      continue;
    }
    const int ring = std::min(
      m_config.scan_context_num_rings - 1,
      static_cast<int>(radius / m_config.scan_context_max_radius *
      m_config.scan_context_num_rings));
    double angle = std::atan2(point.y, point.x);
    if (angle < 0.0) {
      angle += 2.0 * M_PI;
    }
    const int sector = std::min(
      m_config.scan_context_num_sectors - 1,
      static_cast<int>(angle / sector_angle));
    descriptor.matrix(ring, sector) = std::max(
      descriptor.matrix(ring, sector),
      point.z + static_cast<float>(m_config.scan_context_lidar_height));
  }
  descriptor.ring_key = Eigen::VectorXf::Zero(m_config.scan_context_num_rings);
  for (int ring = 0; ring < m_config.scan_context_num_rings; ++ring) {
    double height_sum = 0.0;
    int occupied_sectors = 0;
    for (int sector = 0; sector < m_config.scan_context_num_sectors; ++sector) {
      const float height = descriptor.matrix(ring, sector);
      if (height > 0.0f) {
        height_sum += height;
        ++occupied_sectors;
      }
    }
    if (occupied_sectors > 0) {
      descriptor.ring_key(ring) = height_sum / occupied_sectors;
    }
  }
  const float ring_key_norm = descriptor.ring_key.norm();
  if (ring_key_norm > std::numeric_limits<float>::epsilon()) {
    descriptor.ring_key /= ring_key_norm;
  }
  return descriptor;
}

std::pair<double, double> SimplePGO::compareScanContexts(
  const ScanContextDescriptor & target,
  const ScanContextDescriptor & source) const
{
  double best_distance = std::numeric_limits<double>::infinity();
  int best_shift = 0;
  const int sectors = m_config.scan_context_num_sectors;
  for (int shift = 0; shift < sectors; ++shift) {
    double similarity_sum = 0.0;
    int valid_sectors = 0;
    for (int target_sector = 0; target_sector < sectors; ++target_sector) {
      const int source_sector = (target_sector - shift + sectors) % sectors;
      const Eigen::VectorXf target_column = target.matrix.col(target_sector);
      const Eigen::VectorXf source_column = source.matrix.col(source_sector);
      const float denominator = target_column.norm() * source_column.norm();
      if (denominator <= std::numeric_limits<float>::epsilon()) {
        continue;
      }
      similarity_sum += target_column.dot(source_column) / denominator;
      ++valid_sectors;
    }
    if (valid_sectors == 0) {
      continue;
    }
    const double distance = 1.0 - similarity_sum / sectors;
    if (distance < best_distance) {
      best_distance = distance;
      best_shift = shift;
    }
  }
  const double yaw = best_shift * 2.0 * M_PI / sectors;
  return {best_distance, yaw};
}

std::vector<SimplePGO::ScanContextCandidate>
SimplePGO::findScanContextCandidates(size_t source_idx)
{
  ++m_loop_stats.scan_context_queries;
  const auto & source = m_scan_contexts[source_idx];
  std::vector<std::pair<double, size_t>> ring_key_candidates;
  for (size_t target_idx = 0; target_idx < source_idx; ++target_idx) {
    if (std::abs(m_key_poses[source_idx].time - m_key_poses[target_idx].time) <=
      m_config.loop_time_tresh)
    {
      continue;
    }
    ring_key_candidates.emplace_back(
      (source.ring_key - m_scan_contexts[target_idx].ring_key).norm(),
      target_idx);
  }
  const size_t ring_key_limit = std::min(
    ring_key_candidates.size(),
    static_cast<size_t>(m_config.scan_context_ring_key_candidates));
  std::partial_sort(
    ring_key_candidates.begin(), ring_key_candidates.begin() + ring_key_limit,
    ring_key_candidates.end());

  std::vector<ScanContextCandidate> ranked_candidates;
  for (size_t i = 0; i < ring_key_limit; ++i) {
    const size_t target_idx = ring_key_candidates[i].second;
    const auto [distance, yaw] = compareScanContexts(
      m_scan_contexts[target_idx], source);
    if (distance <= m_config.scan_context_distance_threshold) {
      ranked_candidates.push_back({target_idx, distance, yaw});
    }
  }
  std::sort(
    ranked_candidates.begin(), ranked_candidates.end(),
    [](const auto & lhs, const auto & rhs) {return lhs.distance < rhs.distance;});

  std::vector<ScanContextCandidate> candidates;
  for (const auto & candidate : ranked_candidates) {
    const bool near_selected = std::any_of(
      candidates.begin(), candidates.end(),
      [&candidate, this](const auto & selected) {
        const size_t delta = candidate.target_id > selected.target_id ?
        candidate.target_id - selected.target_id :
        selected.target_id - candidate.target_id;
        return delta <=
        static_cast<size_t>(m_config.scan_context_candidate_separation);
      });
    if (near_selected) {
      continue;
    }
    candidates.push_back(candidate);
    if (candidates.size() >=
      static_cast<size_t>(m_config.scan_context_num_candidates))
    {
      break;
    }
  }
  m_loop_stats.scan_context_candidates += candidates.size();
  if (m_config.loop_debug) {
    for (const auto & candidate : candidates) {
      std::cout << "LOOP SC target=" << candidate.target_id
                << " source=" << source_idx
                << " distance=" << candidate.distance
                << " yaw_deg=" << candidate.yaw_rad * 180.0 / M_PI
                << std::endl;
    }
  }
  return candidates;
}

CloudType::Ptr SimplePGO::getLocalSubMap(
  int idx, int half_range, double resolution)
{
  assert(idx >= 0 && idx < static_cast<int>(m_key_poses.size()));
  const int min_idx = std::max(0, idx - half_range);
  const int max_idx = std::min(
    static_cast<int>(m_key_poses.size()) - 1, idx + half_range);
  const Eigen::Isometry3d center_pose = [&]() {
      Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
      pose.linear() = m_key_poses[idx].r_global;
      pose.translation() = m_key_poses[idx].t_global;
      return pose;
    }();

  CloudType::Ptr result(new CloudType);
  for (int i = min_idx; i <= max_idx; ++i) {
    Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
    pose.linear() = m_key_poses[i].r_global;
    pose.translation() = m_key_poses[i].t_global;
    CloudType local_cloud;
    pcl::transformPointCloud(
      *m_key_poses[i].body_cloud, local_cloud,
      (center_pose.inverse() * pose).matrix().cast<float>());
    *result += local_cloud;
  }
  if (resolution > 0.0) {
    pcl::VoxelGrid<PointType> voxel_grid;
    voxel_grid.setLeafSize(resolution, resolution, resolution);
    voxel_grid.setInputCloud(result);
    voxel_grid.filter(*result);
  }
  return result;
}

bool SimplePGO::findBbsInitialGuess(
  size_t target_idx, size_t source_idx, double yaw_rad,
  M4F & initial_guess, double & score_percentage)
{
  ++m_loop_stats.bbs_attempts;
  const auto total_start = std::chrono::steady_clock::now();
  const auto target_cloud = getLocalSubMap(
    static_cast<int>(target_idx), m_config.loop_submap_half_range,
    m_config.submap_resolution);
  const auto source_cloud = getLocalSubMap(
    static_cast<int>(source_idx), 0, m_config.bbs_source_resolution);
  const auto submap_ready = std::chrono::steady_clock::now();
  if (target_cloud->empty() || source_cloud->empty()) {
    ++m_loop_stats.bbs_rejected;
    return false;
  }

  bool localized = false;
  bool timed_out = false;
  double target_build_ms = 0.0;
  double source_enqueue_ms = 0.0;
  double search_ms = 0.0;
  Eigen::Matrix4f bbs_pose = Eigen::Matrix4f::Identity();

  if (m_config.bbs_backend == "gpu") {
    std::vector<Eigen::Vector3f> target_points;
    std::vector<Eigen::Vector3f> source_points;
    target_points.reserve(target_cloud->size());
    source_points.reserve(source_cloud->size());
    for (const auto & point : *target_cloud) {
      if (pcl::isFinite(point)) {
        target_points.emplace_back(point.x, point.y, point.z);
      }
    }
    for (const auto & point : *source_cloud) {
      if (pcl::isFinite(point)) {
        source_points.emplace_back(point.x, point.y, point.z);
      }
    }
    if (target_points.empty() || source_points.empty()) {
      ++m_loop_stats.bbs_rejected;
      return false;
    }

    int device_count = 0;
    if (cudaGetDeviceCount(&device_count) != cudaSuccess || device_count <= 0) {
      ++m_loop_stats.bbs_rejected;
      if (m_config.loop_debug) {
        std::cout << "LOOP BBS backend=gpu unavailable" << std::endl;
      }
      return false;
    }

    gpu::BBS3D bbs;
    bbs.set_expand_finest_level_neighbors(false);
    bbs.set_strict_warm_start(true);
    bbs.set_score_threshold_percentage(
      static_cast<float>(m_config.bbs_score_threshold_percentage));
    const auto target_build_start = std::chrono::steady_clock::now();
    bbs.set_tar_points(
      target_points, static_cast<float>(m_config.bbs_min_level_resolution),
      m_config.bbs_max_level);
    bbs.set_trans_search_range(
      Eigen::Vector3f(
        -m_config.bbs_xy_search_range, -m_config.bbs_xy_search_range,
        -m_config.bbs_z_search_range),
      Eigen::Vector3f(
        m_config.bbs_xy_search_range, m_config.bbs_xy_search_range,
        m_config.bbs_z_search_range));
    const auto target_build_end = std::chrono::steady_clock::now();
    const double roll_pitch_range =
      m_config.bbs_roll_pitch_search_deg * M_PI / 180.0;
    const double yaw_range = m_config.bbs_yaw_search_deg * M_PI / 180.0;
    bbs.set_angular_search_range(
      Eigen::Vector3f(
        -roll_pitch_range, -roll_pitch_range, yaw_rad - yaw_range),
      Eigen::Vector3f(
        roll_pitch_range, roll_pitch_range, yaw_rad + yaw_range));
    const auto source_enqueue_start = std::chrono::steady_clock::now();
    bbs.set_src_points(source_points);
    const auto source_enqueue_end = std::chrono::steady_clock::now();
    bbs.enable_timeout();
    bbs.set_timeout_duration_in_msec(m_config.bbs_timeout_ms);
    bbs.localize();

    target_build_ms = std::chrono::duration<double, std::milli>(
      target_build_end - target_build_start).count();
    source_enqueue_ms = std::chrono::duration<double, std::milli>(
      source_enqueue_end - source_enqueue_start).count();
    search_ms = bbs.get_elapsed_time();
    localized = bbs.has_localized();
    timed_out = bbs.has_timed_out();
    score_percentage = bbs.get_best_score_percentage();
    if (localized) {
      bbs_pose = bbs.get_global_pose();
    }
  } else {
    const auto to_eigen = [](const CloudType::ConstPtr & cloud) {
        std::vector<Eigen::Vector3d> points;
        points.reserve(cloud->size());
        for (const auto & point : *cloud) {
          if (pcl::isFinite(point)) {
            points.emplace_back(point.x, point.y, point.z);
          }
        }
        return points;
      };
    const auto target_points = to_eigen(target_cloud);
    const auto source_points = to_eigen(source_cloud);
    if (target_points.empty() || source_points.empty()) {
      ++m_loop_stats.bbs_rejected;
      return false;
    }

    cpu::BBS3D bbs;
    const auto target_build_start = std::chrono::steady_clock::now();
    bbs.set_tar_points(
      target_points, m_config.bbs_min_level_resolution,
      m_config.bbs_max_level);
    bbs.set_trans_search_range(
      Eigen::Vector3d(
        -m_config.bbs_xy_search_range, -m_config.bbs_xy_search_range,
        -m_config.bbs_z_search_range),
      Eigen::Vector3d(
        m_config.bbs_xy_search_range, m_config.bbs_xy_search_range,
        m_config.bbs_z_search_range));
    const auto target_build_end = std::chrono::steady_clock::now();
    const double roll_pitch_range =
      m_config.bbs_roll_pitch_search_deg * M_PI / 180.0;
    const double yaw_range = m_config.bbs_yaw_search_deg * M_PI / 180.0;
    bbs.set_angular_search_range(
      Eigen::Vector3d(
        -roll_pitch_range, -roll_pitch_range, yaw_rad - yaw_range),
      Eigen::Vector3d(
        roll_pitch_range, roll_pitch_range, yaw_rad + yaw_range));
    const auto source_enqueue_start = std::chrono::steady_clock::now();
    bbs.set_src_points(source_points);
    const auto source_enqueue_end = std::chrono::steady_clock::now();
    bbs.set_expand_finest_level_neighbors(true);
    bbs.set_num_threads(m_config.bbs_num_threads);
    bbs.set_score_threshold_percentage(
      m_config.bbs_score_threshold_percentage);
    bbs.enable_timeout();
    bbs.set_timeout_duration_in_msec(m_config.bbs_timeout_ms);
    bbs.localize();

    target_build_ms = std::chrono::duration<double, std::milli>(
      target_build_end - target_build_start).count();
    source_enqueue_ms = std::chrono::duration<double, std::milli>(
      source_enqueue_end - source_enqueue_start).count();
    search_ms = bbs.get_elapsed_time();
    localized = bbs.has_localized();
    timed_out = bbs.has_timed_out();
    score_percentage = bbs.get_best_score_percentage();
    if (localized) {
      bbs_pose = bbs.get_global_pose().cast<float>();
    }
  }

  const auto total_end = std::chrono::steady_clock::now();
  if (m_config.loop_debug) {
    std::cout << "LOOP BBS backend=" << m_config.bbs_backend
              << " target=" << target_idx
              << " source=" << source_idx
              << " score=" << score_percentage
              << " submap_prepare_ms="
              << std::chrono::duration<double, std::milli>(
                   submap_ready - total_start).count()
              << " target_build_ms=" << target_build_ms
              << " source_enqueue_ms=" << source_enqueue_ms
              << " search_ms=" << search_ms
              << " total_ms="
              << std::chrono::duration<double, std::milli>(
                   total_end - total_start).count()
              << " localized=" << localized
              << " timed_out=" << timed_out
              << std::endl;
  }
  if (!localized || timed_out ||
    score_percentage < m_config.bbs_score_threshold_percentage)
  {
    ++m_loop_stats.bbs_rejected;
    return false;
  }
  ++m_loop_stats.bbs_localized;

  Eigen::Isometry3d target_pose = Eigen::Isometry3d::Identity();
  target_pose.linear() = m_key_poses[target_idx].r_global;
  target_pose.translation() = m_key_poses[target_idx].t_global;
  Eigen::Isometry3d source_pose = Eigen::Isometry3d::Identity();
  source_pose.linear() = m_key_poses[source_idx].r_global;
  source_pose.translation() = m_key_poses[source_idx].t_global;
  initial_guess = (
    target_pose * Eigen::Isometry3d(bbs_pose.cast<double>()) *
    source_pose.inverse()).matrix().cast<float>();
  return true;
}

double SimplePGO::sourceOverlap(
  const CloudType::ConstPtr & source,
  const CloudType::ConstPtr & target,
  double max_distance) const
{
  if (source->empty() || target->empty()) {
    return 0.0;
  }
  pcl::KdTreeFLANN<PointType> tree;
  tree.setInputCloud(target);
  std::vector<int> indices(1);
  std::vector<float> squared_distances(1);
  const float max_squared_distance = max_distance * max_distance;
  size_t valid_points = 0;
  size_t matched_points = 0;
  for (const auto & point : *source) {
    if (!pcl::isFinite(point)) {
      continue;
    }
    ++valid_points;
    if (tree.nearestKSearch(point, 1, indices, squared_distances) > 0 &&
      squared_distances[0] <= max_squared_distance)
    {
      ++matched_points;
    }
  }
  return valid_points == 0 ? 0.0 :
         static_cast<double>(matched_points) / valid_points;
}

CloudType::Ptr SimplePGO::getSubMap(int idx, int half_range, double resolution)
{
  assert(idx >= 0 && idx < static_cast<int>(m_key_poses.size()));
  int min_idx = std::max(0, idx - half_range);
  int max_idx = std::min(static_cast<int>(m_key_poses.size()) - 1, idx + half_range);

  CloudType::Ptr ret(new CloudType);
  for (int i = min_idx; i <= max_idx; i++) {

    CloudType::Ptr body_cloud = m_key_poses[i].body_cloud;
    CloudType::Ptr global_cloud(new CloudType);
    pcl::transformPointCloud(
      *body_cloud, *global_cloud, m_key_poses[i].t_global, Eigen::Quaterniond(
        m_key_poses[i].r_global));
    *ret += *global_cloud;
  }
  if (resolution > 0) {
    pcl::VoxelGrid<PointType> voxel_grid;
    voxel_grid.setLeafSize(resolution, resolution, resolution);
    voxel_grid.setInputCloud(ret);
    voxel_grid.filter(*ret);
  }
  return ret;
}

bool SimplePGO::searchForLoopPairs()
{
  if (m_key_poses.size() < 10) {
    return false;
  }

  ++m_loop_stats.search_calls;
  const size_t cur_idx = m_key_poses.size() - 1;
  const bool has_forced_pair = m_config.forced_loop_source >= 0;
  const bool forced = has_forced_pair &&
    cur_idx == static_cast<size_t>(m_config.forced_loop_source);
  if (m_config.forced_loop_only && has_forced_pair && !forced) {
    return false;
  }
  if (forced) {
    if (m_config.forced_loop_target < 0 ||
      m_config.forced_loop_target >= m_config.forced_loop_source)
    {
      if (m_config.loop_debug) {
        std::cout << "LOOP DEBUG invalid forced pair target="
                  << m_config.forced_loop_target << " source="
                  << m_config.forced_loop_source << std::endl;
      }
      return false;
    }
    ++m_loop_stats.forced_candidates;
    return evaluateLoopPair(
      static_cast<size_t>(m_config.forced_loop_target), cur_idx, true);
  }

  if (m_config.min_loop_detect_duration > 0.0 && !m_history_pairs.empty()) {
    const double current_time = m_key_poses.back().time;
    const double last_time = m_key_poses[m_history_pairs.back().second].time;
    if (current_time - last_time < m_config.min_loop_detect_duration) {
      return false;
    }
  }

  const KeyPoseWithCloud & last_item = m_key_poses.back();
  pcl::PointXYZ last_pose_pt;
  last_pose_pt.x = last_item.t_global(0);
  last_pose_pt.y = last_item.t_global(1);
  last_pose_pt.z = m_config.loop_search_xy_only ? 0.0 : last_item.t_global(2);

  pcl::PointCloud<pcl::PointXYZ>::Ptr key_poses_cloud(new pcl::PointCloud<pcl::PointXYZ>);
  for (size_t i = 0; i < m_key_poses.size() - 1; i++) {
    pcl::PointXYZ pt;
    pt.x = m_key_poses[i].t_global(0);
    pt.y = m_key_poses[i].t_global(1);
    pt.z = m_config.loop_search_xy_only ? 0.0 : m_key_poses[i].t_global(2);
    key_poses_cloud->push_back(pt);
  }

  pcl::KdTreeFLANN<pcl::PointXYZ> kdtree;
  kdtree.setInputCloud(key_poses_cloud);
  std::vector<int> ids;
  std::vector<float> sqdists;
  const int neighbors = kdtree.radiusSearch(
    last_pose_pt, m_config.loop_search_radius, ids, sqdists);
  m_loop_stats.radius_candidates += static_cast<uint64_t>(neighbors);

  std::vector<size_t> time_candidates;
  for (const int idx : ids) {
    if (std::abs(last_item.time - m_key_poses[idx].time) >
      m_config.loop_time_tresh)
    {
      time_candidates.push_back(static_cast<size_t>(idx));
    }
  }
  m_loop_stats.time_candidates += time_candidates.size();
  if (!time_candidates.empty()) {
    const size_t radius_limit = m_config.evaluate_all_candidates ?
      time_candidates.size() : 1;
    for (size_t i = 0; i < radius_limit; ++i) {
      if (evaluateLoopPair(time_candidates[i], cur_idx, false)) {
        return true;
      }
    }
  }

  if (!m_config.scan_context_enabled ||
    cur_idx % static_cast<size_t>(m_config.scan_context_query_interval) != 0)
  {
    return false;
  }
  const auto scan_context_candidates = findScanContextCandidates(cur_idx);
  if (scan_context_candidates.empty()) {
    m_has_pending_scan_context = false;
    m_pending_scan_context_confirmations = 0;
    return false;
  }

  const auto & candidate = scan_context_candidates.front();
  const auto index_delta = [](size_t lhs, size_t rhs) {
      return lhs > rhs ? lhs - rhs : rhs - lhs;
    };
  const auto angular_distance = [](double lhs, double rhs) {
      return std::abs(std::remainder(lhs - rhs, 2.0 * M_PI));
    };
  const bool consecutive_query = m_has_pending_scan_context &&
    cur_idx - m_pending_scan_context_source ==
    static_cast<size_t>(m_config.scan_context_query_interval);
  const bool consistent_target = m_has_pending_scan_context &&
    index_delta(candidate.target_id, m_pending_scan_context_target) <=
    static_cast<size_t>(m_config.scan_context_target_consistency);
  const bool consistent_yaw = m_has_pending_scan_context &&
    angular_distance(candidate.yaw_rad, m_pending_scan_context_yaw) <=
    m_config.scan_context_yaw_consistency_deg * M_PI / 180.0;
  if (consecutive_query && consistent_target && consistent_yaw) {
    ++m_pending_scan_context_confirmations;
  } else {
    m_pending_scan_context_confirmations = 1;
  }
  m_has_pending_scan_context = true;
  m_pending_scan_context_target = candidate.target_id;
  m_pending_scan_context_source = cur_idx;
  m_pending_scan_context_yaw = candidate.yaw_rad;
  if (m_config.loop_debug) {
    std::cout << "LOOP SC CONFIRM target=" << candidate.target_id
              << " source=" << cur_idx
              << " confirmations=" << m_pending_scan_context_confirmations
              << '/' << m_config.scan_context_min_confirmations
              << std::endl;
  }

  if (m_pending_scan_context_confirmations <
    m_config.scan_context_min_confirmations)
  {
    return false;
  }
  ++m_loop_stats.scan_context_confirmed;

  const bool same_recent_place = m_has_last_bbs_attempt &&
    index_delta(candidate.target_id, m_last_bbs_target) <=
    static_cast<size_t>(m_config.scan_context_target_consistency) &&
    cur_idx - m_last_bbs_source <
    static_cast<size_t>(m_config.scan_context_bbs_cooldown_keyframes);
  if (same_recent_place) {
    ++m_loop_stats.scan_context_cooldown_rejected;
    if (m_config.loop_debug) {
      std::cout << "LOOP SC COOLDOWN target=" << candidate.target_id
                << " source=" << cur_idx << std::endl;
    }
    return false;
  }

  m_has_last_bbs_attempt = true;
  m_last_bbs_target = candidate.target_id;
  m_last_bbs_source = cur_idx;
  m_has_pending_scan_context = false;
  m_pending_scan_context_confirmations = 0;
  return evaluateLoopPair(
    candidate.target_id, cur_idx, false, true, candidate.yaw_rad);
}

bool SimplePGO::evaluateLoopPair(
  size_t target_idx, size_t source_idx, bool forced,
  bool use_bbs, double scan_context_yaw)
{
  CloudType::Ptr target_cloud = getSubMap(
    static_cast<int>(target_idx), m_config.loop_submap_half_range,
    m_config.submap_resolution);
  CloudType::Ptr source_cloud = getSubMap(
    static_cast<int>(source_idx), 0, m_config.submap_resolution);
  CloudType::Ptr align_cloud(new CloudType);
  M4F initial_guess = M4F::Identity();
  double bbs_score = 0.0;
  if (use_bbs && !findBbsInitialGuess(
      target_idx, source_idx, scan_context_yaw, initial_guess, bbs_score))
  {
    if (m_config.loop_debug) {
      std::cout << "LOOP BBS target=" << target_idx << " source="
                << source_idx << " scan_context_yaw_deg="
                << scan_context_yaw * 180.0 / M_PI
                << " accepted=0" << std::endl;
    }
    return false;
  }

  ++m_loop_stats.icp_attempts;
  m_icp.setInputSource(source_cloud);
  m_icp.setInputTarget(target_cloud);
  m_icp.align(*align_cloud, initial_guess);

  const bool converged = m_icp.hasConverged();
  const double score = m_icp.getFitnessScore();
  if (converged) {
    ++m_loop_stats.icp_converged;
  }
  if (!converged) {
    if (m_config.loop_debug) {
      std::cout << "LOOP ICP target=" << target_idx << " source="
                << source_idx << " forced=" << forced
                << " bbs=" << use_bbs << " converged=0" << std::endl;
    }
    return false;
  }
  if (score >= m_config.loop_score_tresh) {
    ++m_loop_stats.fitness_rejected;
    if (m_config.loop_debug) {
      std::cout << "LOOP ICP target=" << target_idx << " source="
                << source_idx << " forced=" << forced
                << " bbs=" << use_bbs << " bbs_score=" << bbs_score
                << " converged=1 score=" << score
                << " accepted=0 reason=fitness" << std::endl;
    }
    return false;
  }

  const M4F loop_transform = m_icp.getFinalTransformation();
  M4F source_pose = M4F::Identity();
  source_pose.block<3, 3>(0, 0) =
    m_key_poses[source_idx].r_global.cast<float>();
  source_pose.block<3, 1>(0, 3) =
    m_key_poses[source_idx].t_global.cast<float>();
  const M4F refinement =
    (initial_guess * source_pose).inverse() * loop_transform * source_pose;
  const double refinement_translation =
    refinement.block<3, 1>(0, 3).norm();
  const Eigen::AngleAxisf refinement_rotation(
    refinement.block<3, 3>(0, 0));
  const double refinement_rotation_deg =
    std::abs(refinement_rotation.angle()) * 180.0 / M_PI;
  if (!std::isfinite(refinement_translation) ||
    !std::isfinite(refinement_rotation_deg) ||
    refinement_translation > m_config.loop_max_icp_refinement_translation ||
    refinement_rotation_deg > m_config.loop_max_icp_refinement_rotation_deg)
  {
    ++m_loop_stats.refinement_rejected;
    if (m_config.loop_debug) {
      std::cout << "LOOP ICP target=" << target_idx << " source="
                << source_idx << " forced=" << forced
                << " bbs=" << use_bbs << " bbs_score=" << bbs_score
                << " converged=1 score=" << score
                << " icp_refinement_translation=" << refinement_translation
                << " icp_refinement_rotation_deg=" << refinement_rotation_deg
                << " accepted=0 reason=refinement" << std::endl;
    }
    return false;
  }

  const double overlap = sourceOverlap(
    align_cloud, target_cloud, m_config.loop_overlap_distance);
  if (overlap < m_config.loop_min_source_overlap) {
    ++m_loop_stats.overlap_rejected;
    if (m_config.loop_debug) {
      std::cout << "LOOP ICP target=" << target_idx << " source="
                << source_idx << " forced=" << forced
                << " bbs=" << use_bbs << " bbs_score=" << bbs_score
                << " converged=1 score=" << score
                << " source_overlap=" << overlap
                << " accepted=0 reason=overlap" << std::endl;
    }
    return false;
  }

  LoopPair one_pair;
  one_pair.source_id = source_idx;
  one_pair.target_id = target_idx;
  one_pair.score = score;
  const M3D r_refined =
    loop_transform.block<3, 3>(0, 0).cast<double>() *
    m_key_poses[source_idx].r_global;
  const V3D t_refined =
    loop_transform.block<3, 3>(0, 0).cast<double>() *
    m_key_poses[source_idx].t_global +
    loop_transform.block<3, 1>(0, 3).cast<double>();
  one_pair.r_offset =
    m_key_poses[target_idx].r_global.transpose() * r_refined;
  one_pair.t_offset =
    m_key_poses[target_idx].r_global.transpose() *
    (t_refined - m_key_poses[target_idx].t_global);
  m_cache_pairs.push_back(one_pair);
  m_history_pairs.emplace_back(one_pair.target_id, one_pair.source_id);
  m_last_loop_score = one_pair.score;
  ++m_loop_stats.accepted;

  if (m_config.loop_debug) {
    std::cout << "LOOP ICP target=" << target_idx << " source="
              << source_idx << " forced=" << forced
              << " bbs=" << use_bbs << " bbs_score=" << bbs_score
              << " converged=1 score=" << score
              << " source_overlap=" << overlap
              << " icp_refinement_translation=" << refinement_translation
              << " icp_refinement_rotation_deg=" << refinement_rotation_deg
              << " accepted=1" << std::endl;
  }
  return true;
}

size_t SimplePGO::runSecondPass()
{
  if (!m_config.second_pass_enabled || m_second_pass_completed) {
    return 0;
  }
  m_second_pass_completed = true;
  if (m_key_poses.size() < 2) {
    return 0;
  }

  struct Candidate
  {
    size_t target_id;
    size_t source_id;
    double distance;
  };
  struct AcceptedCandidate
  {
    LoopPair pair;
    double overlap;
  };

  pcl::PointCloud<pcl::PointXYZ>::Ptr pose_points(
    new pcl::PointCloud<pcl::PointXYZ>);
  pose_points->reserve(m_key_poses.size());
  for (const auto & pose : m_key_poses) {
    pcl::PointXYZ point;
    point.x = pose.t_global.x();
    point.y = pose.t_global.y();
    point.z = pose.t_global.z();
    pose_points->push_back(point);
  }
  pcl::KdTreeFLANN<pcl::PointXYZ> kdtree;
  kdtree.setInputCloud(pose_points);

  std::vector<Candidate> candidates;
  for (size_t source_id = 0; source_id < m_key_poses.size(); ++source_id) {
    std::vector<int> ids;
    std::vector<float> squared_distances;
    kdtree.radiusSearch(
      pose_points->at(source_id), m_config.second_pass_search_radius,
      ids, squared_distances);
    std::vector<Candidate> nearby;
    nearby.reserve(ids.size());
    for (size_t i = 0; i < ids.size(); ++i) {
      const size_t target_id = static_cast<size_t>(ids[i]);
      if (target_id >= source_id ||
        m_key_poses[source_id].time - m_key_poses[target_id].time <=
        m_config.loop_time_tresh)
      {
        continue;
      }
      nearby.push_back(
        {target_id, source_id, std::sqrt(squared_distances[i])});
    }
    std::sort(
      nearby.begin(), nearby.end(),
      [](const Candidate & lhs, const Candidate & rhs) {
        return lhs.distance < rhs.distance;
      });
    const size_t count = std::min(
      nearby.size(), static_cast<size_t>(m_config.second_pass_top_k));
    candidates.insert(candidates.end(), nearby.begin(), nearby.begin() + count);
  }
  m_second_pass_stats.candidates = candidates.size();

  const auto pose_distance = [this](size_t lhs, size_t rhs) {
      return (m_key_poses[lhs].t_global -
             m_key_poses[rhs].t_global).norm();
    };
  const auto first_pass_pairs = m_history_pairs;
  std::vector<AcceptedCandidate> accepted;
  accepted.reserve(candidates.size());
  for (const auto & candidate : candidates) {
    const bool covered_by_first_pass = std::any_of(
      first_pass_pairs.begin(), first_pass_pairs.end(),
      [&candidate, &pose_distance, this](const auto & existing) {
        return pose_distance(candidate.target_id, existing.first) <=
        m_config.second_pass_cluster_radius &&
        pose_distance(candidate.source_id, existing.second) <=
        m_config.second_pass_cluster_radius;
      });
    if (covered_by_first_pass) {
      continue;
    }
    CloudType::Ptr target_cloud = getSubMap(
      static_cast<int>(candidate.target_id), m_config.loop_submap_half_range,
      m_config.submap_resolution);
    CloudType::Ptr source_cloud = getSubMap(
      static_cast<int>(candidate.source_id), 0, m_config.submap_resolution);
    CloudType::Ptr aligned(new CloudType);
    ++m_second_pass_stats.icp_attempts;
    m_icp.setInputSource(source_cloud);
    m_icp.setInputTarget(target_cloud);
    m_icp.align(*aligned, M4F::Identity());
    if (!m_icp.hasConverged()) {
      continue;
    }
    const double fitness = m_icp.getFitnessScore();
    if (fitness >= m_config.loop_score_tresh) {
      continue;
    }
    const double overlap = sourceOverlap(
      aligned, target_cloud, m_config.loop_overlap_distance);
    if (overlap < m_config.loop_min_source_overlap) {
      continue;
    }

    const M4F correction = m_icp.getFinalTransformation();
    M4F source_pose = M4F::Identity();
    source_pose.block<3, 3>(0, 0) =
      m_key_poses[candidate.source_id].r_global.cast<float>();
    source_pose.block<3, 1>(0, 3) =
      m_key_poses[candidate.source_id].t_global.cast<float>();
    const M4F refinement =
      source_pose.inverse() * correction * source_pose;
    const double refinement_translation =
      refinement.block<3, 1>(0, 3).norm();
    const Eigen::AngleAxisf refinement_rotation(
      refinement.block<3, 3>(0, 0));
    const double refinement_rotation_deg =
      std::abs(refinement_rotation.angle()) * 180.0 / M_PI;
    if (!std::isfinite(refinement_translation) ||
      !std::isfinite(refinement_rotation_deg) ||
      refinement_translation > m_config.loop_max_icp_refinement_translation ||
      refinement_rotation_deg > m_config.loop_max_icp_refinement_rotation_deg)
    {
      continue;
    }

    const M3D refined_rotation =
      correction.block<3, 3>(0, 0).cast<double>() *
      m_key_poses[candidate.source_id].r_global;
    const V3D refined_translation =
      correction.block<3, 3>(0, 0).cast<double>() *
      m_key_poses[candidate.source_id].t_global +
      correction.block<3, 1>(0, 3).cast<double>();
    LoopPair pair;
    pair.target_id = candidate.target_id;
    pair.source_id = candidate.source_id;
    pair.score = fitness;
    pair.r_offset =
      m_key_poses[candidate.target_id].r_global.transpose() * refined_rotation;
    pair.t_offset =
      m_key_poses[candidate.target_id].r_global.transpose() *
      (refined_translation - m_key_poses[candidate.target_id].t_global);
    accepted.push_back({pair, overlap});
  }
  m_second_pass_stats.gate_passed = accepted.size();

  std::vector<size_t> parent(accepted.size());
  for (size_t i = 0; i < parent.size(); ++i) {
    parent[i] = i;
  }
  const auto find_root = [&parent](size_t index) {
      while (parent[index] != index) {
        parent[index] = parent[parent[index]];
        index = parent[index];
      }
      return index;
    };
  for (size_t i = 0; i < accepted.size(); ++i) {
    for (size_t j = i + 1; j < accepted.size(); ++j) {
      if (pose_distance(accepted[i].pair.target_id, accepted[j].pair.target_id) <=
        m_config.second_pass_cluster_radius &&
        pose_distance(accepted[i].pair.source_id, accepted[j].pair.source_id) <=
        m_config.second_pass_cluster_radius)
      {
        const size_t root_i = find_root(i);
        const size_t root_j = find_root(j);
        if (root_i != root_j) {
          parent[root_j] = root_i;
        }
      }
    }
  }

  std::vector<std::vector<size_t>> clusters;
  for (size_t i = 0; i < accepted.size(); ++i) {
    const size_t root = find_root(i);
    auto cluster = std::find_if(
      clusters.begin(), clusters.end(),
      [&find_root, root](const std::vector<size_t> & items) {
        return find_root(items.front()) == root;
      });
    if (cluster == clusters.end()) {
      clusters.push_back({i});
    } else {
      cluster->push_back(i);
    }
  }

  const auto index_delta = [](size_t lhs, size_t rhs) {
      return lhs > rhs ? lhs - rhs : rhs - lhs;
    };
  for (auto & cluster : clusters) {
    std::sort(
      cluster.begin(), cluster.end(),
      [&accepted](size_t lhs, size_t rhs) {
        if (accepted[lhs].pair.score != accepted[rhs].pair.score) {
          return accepted[lhs].pair.score < accepted[rhs].pair.score;
        }
        return accepted[lhs].overlap > accepted[rhs].overlap;
      });
    std::vector<size_t> selected;
    for (const size_t index : cluster) {
      const bool suppressed = std::any_of(
        selected.begin(), selected.end(),
        [&accepted, &index_delta, index, this](size_t other) {
          return index_delta(
            accepted[index].pair.target_id,
            accepted[other].pair.target_id) <
          static_cast<size_t>(m_config.second_pass_nms_separation) ||
          index_delta(
            accepted[index].pair.source_id,
            accepted[other].pair.source_id) <
          static_cast<size_t>(m_config.second_pass_nms_separation);
        });
      if (suppressed) {
        continue;
      }
      selected.push_back(index);
      if (selected.size() >=
        static_cast<size_t>(m_config.second_pass_max_loops_per_region))
      {
        break;
      }
    }
    for (const size_t index : selected) {
      const auto & result = accepted[index];
      m_cache_pairs.push_back(result.pair);
      m_history_pairs.emplace_back(result.pair.target_id, result.pair.source_id);
      m_second_pass_stats.loops.push_back(
        {result.pair.source_id, result.pair.target_id,
          result.pair.score, result.overlap});
    }
  }

  m_second_pass_stats.added = m_second_pass_stats.loops.size();
  std::cout << "SECOND PASS candidates=" << m_second_pass_stats.candidates
            << " icp_attempts=" << m_second_pass_stats.icp_attempts
            << " gate_passed=" << m_second_pass_stats.gate_passed
            << " loops_added=" << m_second_pass_stats.added << std::endl;
  for (const auto & loop : m_second_pass_stats.loops) {
    std::cout << "SECOND PASS LOOP target=" << loop.target_id
              << " source=" << loop.source_id
              << " fitness=" << loop.fitness
              << " source_overlap=" << loop.source_overlap << std::endl;
  }
  if (!m_cache_pairs.empty()) {
    smoothAndUpdate();
  }
  return m_second_pass_stats.added;
}

void SimplePGO::smoothAndUpdate()
{
  const bool has_loop = !m_cache_pairs.empty();
  if (has_loop) {
    const double rotation_sigma =
      m_config.loop_rotation_sigma_deg * M_PI / 180.0;
    gtsam::Vector6 sigmas;
    sigmas << rotation_sigma, rotation_sigma, rotation_sigma,
      m_config.loop_translation_sigma, m_config.loop_translation_sigma,
      m_config.loop_translation_sigma;
    const auto base_noise = gtsam::noiseModel::Diagonal::Sigmas(sigmas);
    const auto robust_noise = gtsam::noiseModel::Robust::Create(
      gtsam::noiseModel::mEstimator::Huber::Create(
        m_config.loop_huber_threshold),
      base_noise);

    for (const LoopPair & pair : m_cache_pairs) {
      m_graph.add(
        gtsam::BetweenFactor<gtsam::Pose3>(
          pair.target_id, pair.source_id,
          gtsam::Pose3(
            gtsam::Rot3(pair.r_offset),
            gtsam::Point3(pair.t_offset)),
          robust_noise));
    }
    std::vector<LoopPair>().swap(m_cache_pairs);
  }

  m_isam2->update(m_graph, m_initial_values);
  m_isam2->update();
  if (has_loop) {
    m_isam2->update();
    m_isam2->update();
    m_isam2->update();
    m_isam2->update();
  }
  m_graph.resize(0);
  m_initial_values.clear();

  const gtsam::Values estimate_values = m_isam2->calculateBestEstimate();
  for (size_t i = 0; i < m_key_poses.size(); i++) {
    const gtsam::Pose3 pose = estimate_values.at<gtsam::Pose3>(i);
    m_key_poses[i].r_global = pose.rotation().matrix().cast<double>();
    m_key_poses[i].t_global = pose.translation().matrix().cast<double>();
  }

  const KeyPoseWithCloud & last_item = m_key_poses.back();
  m_r_offset = last_item.r_global * last_item.r_local.transpose();
  m_t_offset = last_item.t_global - m_r_offset * last_item.t_local;
}
