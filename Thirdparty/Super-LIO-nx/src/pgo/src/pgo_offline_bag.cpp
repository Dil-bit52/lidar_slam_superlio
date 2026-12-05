#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <memory>
#include <string>
#include <type_traits>
#include <vector>

#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialization.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <rosbag2_storage/storage_filter.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <yaml-cpp/yaml.h>

#include <lio/super_lio.h>

#include "pgos/simple_pgo.h"

namespace
{
template<typename MessageT>
typename MessageT::SharedPtr deserialize(
  const std::shared_ptr<rosbag2_storage::SerializedBagMessage> & bag_message)
{
  rclcpp::SerializedMessage serialized(*bag_message->serialized_data);
  rclcpp::Serialization<MessageT> serialization;
  auto message = std::make_shared<MessageT>();
  serialization.deserialize_message(&serialized, message.get());
  return message;
}

struct Options
{
  std::string bag_path;
  std::string output_directory;
  std::string config_path;
  std::string imu_topic = "/IMU";
  std::string lidar_topic = "/LIDAR/POINTS";
  double loop_search_radius = -1.0;
  bool loop_search_xy_only = false;
  bool loop_debug = false;
  bool loop_debug_overridden = false;
  int forced_loop_target = -1;
  int forced_loop_source = -1;
  bool forced_loop_only = false;
  bool evaluate_all_candidates = false;
};

Options parseArguments(int argc, char ** argv, std::vector<char *> & ros_arguments)
{
  Options options;
  ros_arguments.push_back(argv[0]);
  for (int i = 1; i < argc; ++i) {
    const std::string argument = argv[i];
    if ((argument == "--bag" || argument == "--output" ||
      argument == "--config" || argument == "--imu-topic" ||
      argument == "--lidar-topic" || argument == "--loop-search-radius" ||
      argument == "--loop-search-xy-only" || argument == "--loop-debug" ||
      argument == "--forced-loop-target" || argument == "--forced-loop-source" ||
      argument == "--forced-loop-only" ||
      argument == "--evaluate-all-candidates") &&
      i + 1 < argc)
    {
      const std::string value = argv[++i];
      if (argument == "--bag") {
        options.bag_path = value;
      } else if (argument == "--output") {
        options.output_directory = value;
      } else if (argument == "--config") {
        options.config_path = value;
      } else if (argument == "--imu-topic") {
        options.imu_topic = value;
      } else if (argument == "--lidar-topic") {
        options.lidar_topic = value;
      } else if (argument == "--loop-search-radius") {
        options.loop_search_radius = std::stod(value);
      } else if (argument == "--loop-search-xy-only") {
        options.loop_search_xy_only = value == "true";
      } else if (argument == "--loop-debug") {
        options.loop_debug = value == "true";
        options.loop_debug_overridden = true;
      } else if (argument == "--forced-loop-target") {
        options.forced_loop_target = std::stoi(value);
      } else if (argument == "--forced-loop-source") {
        options.forced_loop_source = std::stoi(value);
      } else if (argument == "--forced-loop-only") {
        options.forced_loop_only = value == "true";
      } else if (argument == "--evaluate-all-candidates") {
        options.evaluate_all_candidates = value == "true";
      }
    } else {
      ros_arguments.push_back(argv[i]);
    }
  }
  if (options.bag_path.empty() || options.output_directory.empty() ||
    options.config_path.empty())
  {
    throw std::invalid_argument(
            "usage: pgo_offline_bag --bag PATH --output DIRECTORY "
            "--config PGO.yaml [--imu-topic TOPIC] [--lidar-topic TOPIC] "
            "[--loop-search-radius METERS] [--loop-search-xy-only true|false] "
            "[--loop-debug true|false] [--forced-loop-target ID] "
            "[--forced-loop-source ID] [--forced-loop-only true|false] "
            "[--evaluate-all-candidates true|false] [--ros-args ...]");
  }
  if ((options.forced_loop_target >= 0) != (options.forced_loop_source >= 0)) {
    throw std::invalid_argument(
            "forced loop target and source must be specified together");
  }
  return options;
}

Config loadPgoConfig(const YAML::Node & config, const Options & options)
{
  Config result;
  result.key_pose_delta_deg = config["key_pose_delta_deg"].as<double>();
  result.key_pose_delta_trans = config["key_pose_delta_trans"].as<double>();
  result.loop_search_radius = options.loop_search_radius > 0.0 ?
    options.loop_search_radius : config["loop_search_radius"].as<double>();
  result.loop_time_tresh = config["loop_time_tresh"].as<double>();
  result.loop_score_tresh = config["loop_score_tresh"].as<double>();
  result.loop_submap_half_range = config["loop_submap_half_range"].as<int>();
  result.submap_resolution = config["submap_resolution"].as<double>();
  result.min_loop_detect_duration =
    config["min_loop_detect_duration"].as<double>();
  const auto read_or = [&config](const char * key, const auto & fallback) {
      return config[key] ? config[key].as<std::decay_t<decltype(fallback)>>() : fallback;
    };
  result.scan_context_enabled = read_or(
    "scan_context_enabled", result.scan_context_enabled);
  result.scan_context_num_rings = read_or(
    "scan_context_num_rings", result.scan_context_num_rings);
  result.scan_context_num_sectors = read_or(
    "scan_context_num_sectors", result.scan_context_num_sectors);
  result.scan_context_max_radius = read_or(
    "scan_context_max_radius", result.scan_context_max_radius);
  result.scan_context_lidar_height = read_or(
    "scan_context_lidar_height", result.scan_context_lidar_height);
  result.scan_context_history_frames = read_or(
    "scan_context_history_frames", result.scan_context_history_frames);
  result.scan_context_distance_threshold = read_or(
    "scan_context_distance_threshold", result.scan_context_distance_threshold);
  result.scan_context_query_interval = read_or(
    "scan_context_query_interval", result.scan_context_query_interval);
  result.scan_context_ring_key_candidates = read_or(
    "scan_context_ring_key_candidates", result.scan_context_ring_key_candidates);
  result.scan_context_num_candidates = read_or(
    "scan_context_num_candidates", result.scan_context_num_candidates);
  result.scan_context_candidate_separation = read_or(
    "scan_context_candidate_separation", result.scan_context_candidate_separation);
  result.scan_context_min_confirmations = read_or(
    "scan_context_min_confirmations", result.scan_context_min_confirmations);
  result.scan_context_target_consistency = read_or(
    "scan_context_target_consistency", result.scan_context_target_consistency);
  result.scan_context_yaw_consistency_deg = read_or(
    "scan_context_yaw_consistency_deg", result.scan_context_yaw_consistency_deg);
  result.scan_context_bbs_cooldown_keyframes = read_or(
    "scan_context_bbs_cooldown_keyframes", result.scan_context_bbs_cooldown_keyframes);
  result.bbs_source_resolution = read_or(
    "bbs_source_resolution", result.bbs_source_resolution);
  result.bbs_min_level_resolution = read_or(
    "bbs_min_level_resolution", result.bbs_min_level_resolution);
  result.bbs_max_level = read_or("bbs_max_level", result.bbs_max_level);
  result.bbs_xy_search_range = read_or(
    "bbs_xy_search_range", result.bbs_xy_search_range);
  result.bbs_z_search_range = read_or(
    "bbs_z_search_range", result.bbs_z_search_range);
  result.bbs_roll_pitch_search_deg = read_or(
    "bbs_roll_pitch_search_deg", result.bbs_roll_pitch_search_deg);
  result.bbs_yaw_search_deg = read_or(
    "bbs_yaw_search_deg", result.bbs_yaw_search_deg);
  result.bbs_score_threshold_percentage = read_or(
    "bbs_score_threshold_percentage", result.bbs_score_threshold_percentage);
  result.bbs_backend = read_or("bbs_backend", result.bbs_backend);
  result.bbs_num_threads = read_or("bbs_num_threads", result.bbs_num_threads);
  result.bbs_timeout_ms = read_or("bbs_timeout_ms", result.bbs_timeout_ms);
  result.loop_overlap_distance = read_or(
    "loop_overlap_distance", result.loop_overlap_distance);
  result.loop_min_source_overlap = read_or(
    "loop_min_source_overlap", result.loop_min_source_overlap);
  result.loop_max_icp_refinement_translation = read_or(
    "loop_max_icp_refinement_translation",
    result.loop_max_icp_refinement_translation);
  result.loop_max_icp_refinement_rotation_deg = read_or(
    "loop_max_icp_refinement_rotation_deg",
    result.loop_max_icp_refinement_rotation_deg);
  result.loop_rotation_sigma_deg = read_or(
    "loop_rotation_sigma_deg", result.loop_rotation_sigma_deg);
  result.loop_translation_sigma = read_or(
    "loop_translation_sigma", result.loop_translation_sigma);
  result.loop_huber_threshold = read_or(
    "loop_huber_threshold", result.loop_huber_threshold);
  result.second_pass_enabled = read_or(
    "second_pass_enabled", result.second_pass_enabled);
  result.second_pass_search_radius = read_or(
    "second_pass_search_radius", result.second_pass_search_radius);
  result.second_pass_top_k = read_or(
    "second_pass_top_k", result.second_pass_top_k);
  result.second_pass_cluster_radius = read_or(
    "second_pass_cluster_radius", result.second_pass_cluster_radius);
  result.second_pass_nms_separation = read_or(
    "second_pass_nms_separation", result.second_pass_nms_separation);
  result.second_pass_max_loops_per_region = read_or(
    "second_pass_max_loops_per_region", result.second_pass_max_loops_per_region);
  result.loop_search_xy_only = options.loop_search_xy_only;
  result.loop_debug = options.loop_debug_overridden ? options.loop_debug :
    read_or("loop_debug", result.loop_debug);
  result.forced_loop_target = options.forced_loop_target;
  result.forced_loop_source = options.forced_loop_source;
  result.forced_loop_only = options.forced_loop_only;
  result.evaluate_all_candidates = options.evaluate_all_candidates;
  return result;
}

class OfflineSuperLIO : public LI2Sup::SuperLIO
{
public:
  explicit OfflineSuperLIO(const std::shared_ptr<SimplePGO> & pgo)
  : pgo_(pgo) {}

  size_t outputCount() const {return output_count_;}
  size_t keyframeCount() const {return pgo_->keyPoses().size();}

protected:
  void Output() override
  {
    const auto state = kf_->GetNavState();
    if (!ds_undistort_ || ds_undistort_->empty()) {
      return;
    }

    CloudWithPose cloud_with_pose;
    cloud_with_pose.cloud = CloudType::Ptr(new CloudType(*ds_undistort_));
    const Eigen::Quaterniond orientation(state.R.R_.cast<double>());
    cloud_with_pose.pose.r = orientation.normalized().toRotationMatrix();
    cloud_with_pose.pose.t = state.p.cast<double>();
    cloud_with_pose.pose.second = state.timestamp;
    cloud_with_pose.pose.sec = static_cast<int32_t>(std::floor(state.timestamp));
    cloud_with_pose.pose.nsec = static_cast<uint32_t>(
      (state.timestamp - cloud_with_pose.pose.sec) * 1e9);
    ++output_count_;

    if (!pgo_->addKeyPose(cloud_with_pose)) {
      return;
    }

    const bool loop_detected = pgo_->searchForLoopPairs();
    pgo_->smoothAndUpdate();
    if (loop_detected) {
      const auto & pair = pgo_->historyPairs().back();
      std::cout << "LOOP ACCEPTED: target=" << pair.first
                << " source=" << pair.second
                << " ICP score=" << std::fixed << std::setprecision(6)
                << pgo_->lastLoopScore()
                << " loops=" << pgo_->historyPairs().size() << '\n';
    }
  }

private:
  std::shared_ptr<SimplePGO> pgo_;
  size_t output_count_ = 0;
};

CloudType::Ptr buildOptimizedMap(SimplePGO & pgo, double resolution)
{
  CloudType::Ptr map(new CloudType);
  for (const auto & key_pose : pgo.keyPoses()) {
    CloudType transformed;
    pcl::transformPointCloud(
      *key_pose.body_cloud, transformed, key_pose.t_global,
      Eigen::Quaterniond(key_pose.r_global));
    *map += transformed;
  }
  if (resolution <= 0.0 || map->empty()) {
    return map;
  }

  pcl::VoxelGrid<PointType> voxel_grid;
  voxel_grid.setLeafSize(resolution, resolution, resolution);
  voxel_grid.setInputCloud(map);
  CloudType::Ptr filtered(new CloudType);
  voxel_grid.filter(*filtered);
  return filtered;
}

bool saveResults(
  SimplePGO & pgo, const std::filesystem::path & directory,
  double map_resolution, bool save_patches)
{
  if (pgo.keyPoses().empty()) {
    std::cerr << "No PGO keyframes are available\n";
    return false;
  }

  const auto map_path = directory / "pgo_map.pcd";
  const auto poses_path = directory / "optimized_poses.txt";
  const auto patches_path = directory / "patches";
  if (std::filesystem::exists(map_path) ||
    std::filesystem::exists(poses_path) ||
    (save_patches && std::filesystem::exists(patches_path)))
  {
    throw std::runtime_error(
            "Refusing to overwrite existing PGO results in: " + directory.string());
  }
  std::filesystem::create_directories(directory);
  if (save_patches) {
    std::filesystem::create_directories(patches_path);
  }

  std::ofstream poses_file(poses_path);
  if (!poses_file) {
    throw std::runtime_error("Failed to open " + poses_path.string());
  }
  poses_file << std::setprecision(15);
  for (size_t i = 0; i < pgo.keyPoses().size(); ++i) {
    const auto & key_pose = pgo.keyPoses()[i];
    const Eigen::Quaterniond q(key_pose.r_global);
    poses_file << i << ' ' << key_pose.time << ' '
               << key_pose.t_global.x() << ' ' << key_pose.t_global.y() << ' '
               << key_pose.t_global.z() << ' ' << q.w() << ' ' << q.x() << ' '
               << q.y() << ' ' << q.z() << '\n';
    if (save_patches &&
      pcl::io::savePCDFileBinary(
        (patches_path / (std::to_string(i) + ".pcd")).string(),
        *key_pose.body_cloud) != 0)
    {
      throw std::runtime_error("Failed to save PGO patch " + std::to_string(i));
    }
  }
  poses_file.close();

  const auto map = buildOptimizedMap(pgo, map_resolution);
  if (map->empty() || pcl::io::savePCDFileBinary(map_path.string(), *map) != 0) {
    return false;
  }

  std::cout << "Saved optimized map to " << map_path
            << " points=" << map->size() << '\n';
  return true;
}
}  // namespace

int main(int argc, char ** argv)
{
  std::vector<char *> ros_arguments;
  int result = 0;
  try {
    const Options options = parseArguments(argc, argv, ros_arguments);
    if (std::filesystem::exists(options.output_directory)) {
      throw std::runtime_error(
              "Refusing to overwrite existing output directory: " +
              options.output_directory);
    }
    int ros_argc = static_cast<int>(ros_arguments.size());
    rclcpp::init(ros_argc, ros_arguments.data());

    const YAML::Node config = YAML::LoadFile(options.config_path);
    auto pgo = std::make_shared<SimplePGO>(loadPgoConfig(config, options));
    auto wrapper = std::make_shared<LI2Sup::ROSWrapper>(
      rclcpp::NodeOptions(), false);
    auto lio = std::make_shared<OfflineSuperLIO>(pgo);
    lio->setROSWrapper(wrapper);
    lio->init();

    rosbag2_cpp::Reader reader;
    reader.open(options.bag_path);
    rosbag2_storage::StorageFilter filter;
    filter.topics = {options.imu_topic, options.lidar_topic};
    reader.set_filter(filter);

    size_t imu_count = 0;
    size_t lidar_count = 0;
    size_t processed_count = 0;
    while (rclcpp::ok() && reader.has_next()) {
      auto bag_message = reader.read_next();
      if (bag_message->topic_name == options.imu_topic) {
        wrapper->pushImu(
          deserialize<sensor_msgs::msg::Imu>(bag_message));
        ++imu_count;
      } else if (bag_message->topic_name == options.lidar_topic) {
        wrapper->pushLidar(
          deserialize<sensor_msgs::msg::PointCloud2>(bag_message));
        ++lidar_count;
      }
      while (rclcpp::ok() && lio->processOnce()) {
        ++processed_count;
      }
      if (lidar_count > 0 && lidar_count % 1000 == 0 &&
        bag_message->topic_name == options.lidar_topic)
      {
        const auto & stats = pgo->loopStats();
        std::cout << "offline progress lidar=" << lidar_count
                  << " processed=" << processed_count
                  << " keyframes=" << lio->keyframeCount()
                  << " loops=" << pgo->historyPairs().size()
                  << " sc_queries=" << stats.scan_context_queries
                  << " sc_confirmed=" << stats.scan_context_confirmed
                  << " bbs_attempts=" << stats.bbs_attempts
                  << " bbs_localized=" << stats.bbs_localized
                  << " icp_attempts=" << stats.icp_attempts
                  << " accepted=" << stats.accepted << '\n';
      }
    }
    while (rclcpp::ok() && lio->processOnce()) {
      ++processed_count;
    }
    if (!rclcpp::ok()) {
      std::cout << "offline interrupted imu=" << imu_count
                << " lidar=" << lidar_count
                << " processed=" << processed_count << '\n';
      result = 130;
    } else {

      std::cout << "offline complete imu=" << imu_count
                << " lidar=" << lidar_count
                << " processed=" << processed_count
                << " outputs=" << lio->outputCount()
                << " keyframes=" << pgo->keyPoses().size()
                << " loops=" << pgo->historyPairs().size() << '\n';
      const auto & stats = pgo->loopStats();
      std::cout << "LOOP STATS searches=" << stats.search_calls
                << " radius_candidates=" << stats.radius_candidates
                << " time_candidates=" << stats.time_candidates
                << " forced_candidates=" << stats.forced_candidates
                << " scan_context_queries=" << stats.scan_context_queries
                << " scan_context_candidates=" << stats.scan_context_candidates
                << " scan_context_confirmed=" << stats.scan_context_confirmed
                << " scan_context_cooldown_rejected="
                << stats.scan_context_cooldown_rejected
                << " bbs_attempts=" << stats.bbs_attempts
                << " bbs_localized=" << stats.bbs_localized
                << " bbs_rejected=" << stats.bbs_rejected
                << " icp_attempts=" << stats.icp_attempts
                << " icp_converged=" << stats.icp_converged
                << " fitness_rejected=" << stats.fitness_rejected
                << " overlap_rejected=" << stats.overlap_rejected
                << " refinement_rejected=" << stats.refinement_rejected
                << " accepted=" << stats.accepted << '\n';

      const double map_resolution = config["map_resolution"].as<double>();
      if (!saveResults(
          *pgo, std::filesystem::path(options.output_directory) / "first_pass",
          map_resolution, false))
      {
        throw std::runtime_error("Failed to save first-pass PGO results");
      }
      const size_t first_pass_loops = pgo->historyPairs().size();
      const size_t second_pass_loops = pgo->runSecondPass();
      std::cout << "PGO PASSES first_pass_loops=" << first_pass_loops
                << " second_pass_loops=" << second_pass_loops
                << " total_loops=" << pgo->historyPairs().size() << '\n';
      result = saveResults(
        *pgo, options.output_directory, map_resolution,
        config["save_patches"].as<bool>()) ? 0 : 1;
      lio->printTimeRecord();
    }
  } catch (const std::exception & error) {
    std::cerr << "pgo_offline_bag: " << error.what() << '\n';
    result = 1;
  }
  if (rclcpp::ok()) {
    rclcpp::shutdown();
  }
  return result;
}
