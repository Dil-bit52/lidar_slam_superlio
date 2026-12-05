#include <builtin_interfaces/msg/time.hpp>
#include <cmath>
#include <fcntl.h>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <memory>
#include <mutex>
#include <new>
#include <queue>
#include <string>
#include <type_traits>
#include <unistd.h>

#include <geometry_msgs/msg/point.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/exact_time.h>
#include <message_filters/synchronizer.h>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <yaml-cpp/yaml.h>

#include "pgos/commons.h"
#include "pgos/simple_pgo.h"

using namespace std::chrono_literals;

namespace
{
builtin_interfaces::msg::Time toRosTime(double seconds)
{
    builtin_interfaces::msg::Time stamp;
    stamp.sec = static_cast<int32_t>(std::floor(seconds));
    stamp.nanosec = static_cast<uint32_t>((seconds - stamp.sec) * 1e9);
    return stamp;
}

bool syncFile(const std::filesystem::path &path)
{
    const int file = open(path.c_str(), O_RDONLY);
    if (file < 0)
        return false;
    const bool success = fsync(file) == 0;
    close(file);
    return success;
}

bool syncDirectory(const std::filesystem::path &path)
{
    const int directory = open(path.c_str(), O_RDONLY | O_DIRECTORY);
    if (directory < 0)
        return false;
    const bool success = fsync(directory) == 0;
    close(directory);
    return success;
}
}

struct NodeConfig
{
    std::string cloud_topic = "/lio/body_cloud";
    std::string odom_topic = "/lio/odom_lidar";
    std::string map_frame = "map";
    std::string odom_frame = "odom";
    std::string body_frame = "base_link_dog";
    std::string save_directory = "/tmp/super_lio_pgo";
    bool save_patches = true;
    double map_resolution = 0.2;
    int map_publish_keyframe_interval = 20;
};

struct NodeState
{
    std::mutex message_mutex;
    std::queue<CloudWithPose> cloud_buffer;
    double last_message_time = -1.0;
};

class PGONode : public rclcpp::Node
{
public:
    using SyncPolicy = message_filters::sync_policies::ExactTime<
        sensor_msgs::msg::PointCloud2, nav_msgs::msg::Odometry>;

    PGONode() : Node("pgo_node")
    {
        loadParameters();
        m_pgo = std::make_shared<SimplePGO>(m_pgo_config);

        m_input_group = this->create_callback_group(
            rclcpp::CallbackGroupType::MutuallyExclusive);
        m_processing_group = this->create_callback_group(
            rclcpp::CallbackGroupType::MutuallyExclusive);
        rclcpp::SubscriptionOptions input_options;
        input_options.callback_group = m_input_group;

        const auto qos = rclcpp::QoS(20).reliable().durability_volatile();
        m_cloud_sub.subscribe(
            this, m_node_config.cloud_topic, qos.get_rmw_qos_profile(), input_options);
        m_odom_sub.subscribe(
            this, m_node_config.odom_topic, qos.get_rmw_qos_profile(), input_options);
        m_sync = std::make_shared<message_filters::Synchronizer<SyncPolicy>>(
            SyncPolicy(20), m_cloud_sub, m_odom_sub);
        m_sync->registerCallback(
            std::bind(&PGONode::syncCB, this, std::placeholders::_1, std::placeholders::_2));

        m_loop_marker_pub = this->create_publisher<visualization_msgs::msg::MarkerArray>(
            "/pgo/loop_markers", 10);
        m_path_pub = this->create_publisher<nav_msgs::msg::Path>("/pgo/optimized_path", 10);
        m_global_map_pub = this->create_publisher<sensor_msgs::msg::PointCloud2>(
            "/pgo/global_map", rclcpp::QoS(1).transient_local().reliable());
        m_tf_broadcaster = std::make_shared<tf2_ros::TransformBroadcaster>(*this);
        m_timer = this->create_wall_timer(
            50ms, std::bind(&PGONode::timerCB, this), m_processing_group);
        m_save_map_srv = this->create_service<std_srvs::srv::Trigger>(
            "/pgo/save_map",
            std::bind(&PGONode::saveMapCB, this, std::placeholders::_1, std::placeholders::_2),
            rmw_qos_profile_services_default, m_processing_group);

        const std::filesystem::path directory(m_node_config.save_directory);
        std::filesystem::create_directories(directory / "patches");

        RCLCPP_INFO(
            this->get_logger(),
            "PGO input: cloud=%s (%s), odom=%s (%s -> %s)",
            m_node_config.cloud_topic.c_str(), m_node_config.body_frame.c_str(),
            m_node_config.odom_topic.c_str(), m_node_config.odom_frame.c_str(),
            m_node_config.body_frame.c_str());
    }

private:
    void loadParameters()
    {
        this->declare_parameter<std::string>("config_path", "");
        this->declare_parameter<std::string>("save_directory", "");
        const std::string config_path = this->get_parameter("config_path").as_string();
        if (config_path.empty())
            throw std::runtime_error("config_path parameter is required");

        const YAML::Node config = YAML::LoadFile(config_path);
        m_node_config.cloud_topic = config["cloud_topic"].as<std::string>();
        m_node_config.odom_topic = config["odom_topic"].as<std::string>();
        m_node_config.map_frame = config["map_frame"].as<std::string>();
        m_node_config.odom_frame = config["odom_frame"].as<std::string>();
        m_node_config.body_frame = config["body_frame"].as<std::string>();
        m_node_config.save_directory = config["save_directory"].as<std::string>();
        const std::string save_directory =
            this->get_parameter("save_directory").as_string();
        if (!save_directory.empty())
            m_node_config.save_directory = save_directory;
        m_node_config.save_patches = config["save_patches"].as<bool>();
        m_node_config.map_resolution = config["map_resolution"].as<double>();
        m_node_config.map_publish_keyframe_interval =
            config["map_publish_keyframe_interval"].as<int>();

        m_pgo_config.key_pose_delta_deg = config["key_pose_delta_deg"].as<double>();
        m_pgo_config.key_pose_delta_trans = config["key_pose_delta_trans"].as<double>();
        m_pgo_config.loop_search_radius = config["loop_search_radius"].as<double>();
        m_pgo_config.loop_time_tresh = config["loop_time_tresh"].as<double>();
        m_pgo_config.loop_score_tresh = config["loop_score_tresh"].as<double>();
        m_pgo_config.loop_submap_half_range = config["loop_submap_half_range"].as<int>();
        m_pgo_config.submap_resolution = config["submap_resolution"].as<double>();
        m_pgo_config.min_loop_detect_duration = config["min_loop_detect_duration"].as<double>();
        const auto read_or = [&config](const char *key, const auto &fallback) {
            return config[key] ? config[key].as<std::decay_t<decltype(fallback)>>() : fallback;
        };
        m_pgo_config.scan_context_enabled = read_or(
            "scan_context_enabled", m_pgo_config.scan_context_enabled);
        m_pgo_config.scan_context_num_rings = read_or(
            "scan_context_num_rings", m_pgo_config.scan_context_num_rings);
        m_pgo_config.scan_context_num_sectors = read_or(
            "scan_context_num_sectors", m_pgo_config.scan_context_num_sectors);
        m_pgo_config.scan_context_max_radius = read_or(
            "scan_context_max_radius", m_pgo_config.scan_context_max_radius);
        m_pgo_config.scan_context_lidar_height = read_or(
            "scan_context_lidar_height", m_pgo_config.scan_context_lidar_height);
        m_pgo_config.scan_context_history_frames = read_or(
            "scan_context_history_frames", m_pgo_config.scan_context_history_frames);
        m_pgo_config.scan_context_distance_threshold = read_or(
            "scan_context_distance_threshold", m_pgo_config.scan_context_distance_threshold);
        m_pgo_config.scan_context_query_interval = read_or(
            "scan_context_query_interval", m_pgo_config.scan_context_query_interval);
        m_pgo_config.scan_context_ring_key_candidates = read_or(
            "scan_context_ring_key_candidates", m_pgo_config.scan_context_ring_key_candidates);
        m_pgo_config.scan_context_num_candidates = read_or(
            "scan_context_num_candidates", m_pgo_config.scan_context_num_candidates);
        m_pgo_config.scan_context_candidate_separation = read_or(
            "scan_context_candidate_separation", m_pgo_config.scan_context_candidate_separation);
        m_pgo_config.scan_context_min_confirmations = read_or(
            "scan_context_min_confirmations", m_pgo_config.scan_context_min_confirmations);
        m_pgo_config.scan_context_target_consistency = read_or(
            "scan_context_target_consistency", m_pgo_config.scan_context_target_consistency);
        m_pgo_config.scan_context_yaw_consistency_deg = read_or(
            "scan_context_yaw_consistency_deg", m_pgo_config.scan_context_yaw_consistency_deg);
        m_pgo_config.scan_context_bbs_cooldown_keyframes = read_or(
            "scan_context_bbs_cooldown_keyframes", m_pgo_config.scan_context_bbs_cooldown_keyframes);
        m_pgo_config.bbs_source_resolution = read_or(
            "bbs_source_resolution", m_pgo_config.bbs_source_resolution);
        m_pgo_config.bbs_min_level_resolution = read_or(
            "bbs_min_level_resolution", m_pgo_config.bbs_min_level_resolution);
        m_pgo_config.bbs_max_level = read_or(
            "bbs_max_level", m_pgo_config.bbs_max_level);
        m_pgo_config.bbs_xy_search_range = read_or(
            "bbs_xy_search_range", m_pgo_config.bbs_xy_search_range);
        m_pgo_config.bbs_z_search_range = read_or(
            "bbs_z_search_range", m_pgo_config.bbs_z_search_range);
        m_pgo_config.bbs_roll_pitch_search_deg = read_or(
            "bbs_roll_pitch_search_deg", m_pgo_config.bbs_roll_pitch_search_deg);
        m_pgo_config.bbs_yaw_search_deg = read_or(
            "bbs_yaw_search_deg", m_pgo_config.bbs_yaw_search_deg);
        m_pgo_config.bbs_score_threshold_percentage = read_or(
            "bbs_score_threshold_percentage", m_pgo_config.bbs_score_threshold_percentage);
        m_pgo_config.bbs_backend = read_or(
            "bbs_backend", m_pgo_config.bbs_backend);
        m_pgo_config.bbs_num_threads = read_or(
            "bbs_num_threads", m_pgo_config.bbs_num_threads);
        m_pgo_config.bbs_timeout_ms = read_or(
            "bbs_timeout_ms", m_pgo_config.bbs_timeout_ms);
        m_pgo_config.loop_debug = read_or(
            "loop_debug", m_pgo_config.loop_debug);
        m_pgo_config.loop_overlap_distance = read_or(
            "loop_overlap_distance", m_pgo_config.loop_overlap_distance);
        m_pgo_config.loop_min_source_overlap = read_or(
            "loop_min_source_overlap", m_pgo_config.loop_min_source_overlap);
        m_pgo_config.loop_max_icp_refinement_translation = read_or(
            "loop_max_icp_refinement_translation",
            m_pgo_config.loop_max_icp_refinement_translation);
        m_pgo_config.loop_max_icp_refinement_rotation_deg = read_or(
            "loop_max_icp_refinement_rotation_deg",
            m_pgo_config.loop_max_icp_refinement_rotation_deg);
        m_pgo_config.loop_rotation_sigma_deg = read_or(
            "loop_rotation_sigma_deg", m_pgo_config.loop_rotation_sigma_deg);
        m_pgo_config.loop_translation_sigma = read_or(
            "loop_translation_sigma", m_pgo_config.loop_translation_sigma);
        m_pgo_config.loop_huber_threshold = read_or(
            "loop_huber_threshold", m_pgo_config.loop_huber_threshold);
        m_pgo_config.second_pass_enabled = read_or(
            "second_pass_enabled", m_pgo_config.second_pass_enabled);
        m_pgo_config.second_pass_search_radius = read_or(
            "second_pass_search_radius", m_pgo_config.second_pass_search_radius);
        m_pgo_config.second_pass_top_k = read_or(
            "second_pass_top_k", m_pgo_config.second_pass_top_k);
        m_pgo_config.second_pass_cluster_radius = read_or(
            "second_pass_cluster_radius", m_pgo_config.second_pass_cluster_radius);
        m_pgo_config.second_pass_nms_separation = read_or(
            "second_pass_nms_separation", m_pgo_config.second_pass_nms_separation);
        m_pgo_config.second_pass_max_loops_per_region = read_or(
            "second_pass_max_loops_per_region", m_pgo_config.second_pass_max_loops_per_region);
    }

    void syncCB(
        const sensor_msgs::msg::PointCloud2::ConstSharedPtr &cloud_msg,
        const nav_msgs::msg::Odometry::ConstSharedPtr &odom_msg)
    {
        if (cloud_msg->header.frame_id != m_node_config.body_frame ||
            odom_msg->header.frame_id != m_node_config.odom_frame ||
            odom_msg->child_frame_id != m_node_config.body_frame)
        {
            RCLCPP_ERROR_THROTTLE(
                this->get_logger(), *this->get_clock(), 5000,
                "PGO frame mismatch: cloud=%s, odom=%s -> %s; expected %s, %s -> %s",
                cloud_msg->header.frame_id.c_str(), odom_msg->header.frame_id.c_str(),
                odom_msg->child_frame_id.c_str(), m_node_config.body_frame.c_str(),
                m_node_config.odom_frame.c_str(), m_node_config.body_frame.c_str());
            return;
        }

        CloudWithPose cp;
        cp.pose.setTime(cloud_msg->header.stamp.sec, cloud_msg->header.stamp.nanosec);
        const Eigen::Quaterniond quaternion(
            odom_msg->pose.pose.orientation.w, odom_msg->pose.pose.orientation.x,
            odom_msg->pose.pose.orientation.y, odom_msg->pose.pose.orientation.z);
        if (quaternion.norm() < 1e-6)
        {
            RCLCPP_ERROR(this->get_logger(), "PGO received an invalid odometry quaternion");
            return;
        }
        cp.pose.r = quaternion.normalized().toRotationMatrix();
        cp.pose.t = V3D(
            odom_msg->pose.pose.position.x, odom_msg->pose.pose.position.y,
            odom_msg->pose.pose.position.z);
        cp.cloud = CloudType::Ptr(new CloudType);
        pcl::fromROSMsg(*cloud_msg, *cp.cloud);
        if (cp.cloud->empty())
        {
            RCLCPP_WARN(this->get_logger(), "PGO rejected an empty body cloud");
            return;
        }

        std::lock_guard<std::mutex> lock(m_state.message_mutex);
        if (cp.pose.second <= m_state.last_message_time)
        {
            RCLCPP_WARN(this->get_logger(), "PGO rejected duplicate or out-of-order input");
            return;
        }
        m_state.last_message_time = cp.pose.second;
        m_state.cloud_buffer.push(std::move(cp));
    }

    void sendMapToOdom(const builtin_interfaces::msg::Time &stamp)
    {
        geometry_msgs::msg::TransformStamped transform;
        transform.header.frame_id = m_node_config.map_frame;
        transform.child_frame_id = m_node_config.odom_frame;
        transform.header.stamp = stamp;
        const Eigen::Quaterniond q(m_pgo->offsetR());
        const V3D t = m_pgo->offsetT();
        transform.transform.translation.x = t.x();
        transform.transform.translation.y = t.y();
        transform.transform.translation.z = t.z();
        transform.transform.rotation.x = q.x();
        transform.transform.rotation.y = q.y();
        transform.transform.rotation.z = q.z();
        transform.transform.rotation.w = q.w();
        m_tf_broadcaster->sendTransform(transform);
    }

    void publishOptimizedPath(const builtin_interfaces::msg::Time &stamp)
    {
        nav_msgs::msg::Path path;
        path.header.frame_id = m_node_config.map_frame;
        path.header.stamp = stamp;
        for (const auto &key_pose : m_pgo->keyPoses())
        {
            geometry_msgs::msg::PoseStamped pose;
            pose.header.frame_id = m_node_config.map_frame;
            pose.header.stamp = toRosTime(key_pose.time);
            pose.pose.position.x = key_pose.t_global.x();
            pose.pose.position.y = key_pose.t_global.y();
            pose.pose.position.z = key_pose.t_global.z();
            const Eigen::Quaterniond q(key_pose.r_global);
            pose.pose.orientation.x = q.x();
            pose.pose.orientation.y = q.y();
            pose.pose.orientation.z = q.z();
            pose.pose.orientation.w = q.w();
            path.poses.push_back(pose);
        }
        m_path_pub->publish(path);
    }

    void publishLoopMarkers(const builtin_interfaces::msg::Time &stamp)
    {
        visualization_msgs::msg::Marker nodes;
        visualization_msgs::msg::Marker edges;
        nodes.header.frame_id = m_node_config.map_frame;
        nodes.header.stamp = stamp;
        nodes.ns = "pgo_nodes";
        nodes.id = 0;
        nodes.type = visualization_msgs::msg::Marker::SPHERE_LIST;
        nodes.action = visualization_msgs::msg::Marker::ADD;
        nodes.pose.orientation.w = 1.0;
        nodes.scale.x = 0.3;
        nodes.scale.y = 0.3;
        nodes.scale.z = 0.3;
        nodes.color.r = 1.0;
        nodes.color.g = 0.8;
        nodes.color.a = 1.0;

        edges.header = nodes.header;
        edges.ns = "pgo_edges";
        edges.id = 1;
        edges.type = visualization_msgs::msg::Marker::LINE_LIST;
        edges.action = visualization_msgs::msg::Marker::ADD;
        edges.pose.orientation.w = 1.0;
        edges.scale.x = 0.1;
        edges.color.g = 0.8;
        edges.color.a = 1.0;

        const auto &poses = m_pgo->keyPoses();
        for (const auto &pair : m_pgo->historyPairs())
        {
            geometry_msgs::msg::Point target;
            geometry_msgs::msg::Point source;
            target.x = poses[pair.first].t_global.x();
            target.y = poses[pair.first].t_global.y();
            target.z = poses[pair.first].t_global.z();
            source.x = poses[pair.second].t_global.x();
            source.y = poses[pair.second].t_global.y();
            source.z = poses[pair.second].t_global.z();
            nodes.points.push_back(target);
            nodes.points.push_back(source);
            edges.points.push_back(target);
            edges.points.push_back(source);
        }

        visualization_msgs::msg::MarkerArray markers;
        markers.markers.push_back(nodes);
        markers.markers.push_back(edges);
        m_loop_marker_pub->publish(markers);
    }

    CloudType::Ptr buildOptimizedMap(double resolution)
    {
        CloudType::Ptr map(new CloudType);
        for (const auto &key_pose : m_pgo->keyPoses())
        {
            CloudType transformed;
            pcl::transformPointCloud(
                *key_pose.body_cloud, transformed, key_pose.t_global,
                Eigen::Quaterniond(key_pose.r_global));
            *map += transformed;
        }
        if (resolution > 0.0 && !map->empty())
        {
            pcl::VoxelGrid<PointType> voxel_grid;
            voxel_grid.setLeafSize(resolution, resolution, resolution);
            voxel_grid.setInputCloud(map);
            CloudType::Ptr filtered(new CloudType);
            voxel_grid.filter(*filtered);
            return filtered;
        }
        return map;
    }

    void publishGlobalMap(const builtin_interfaces::msg::Time &stamp)
    {
        sensor_msgs::msg::PointCloud2 map_msg;
        pcl::toROSMsg(*buildOptimizedMap(m_node_config.map_resolution), map_msg);
        map_msg.header.frame_id = m_node_config.map_frame;
        map_msg.header.stamp = stamp;
        m_global_map_pub->publish(map_msg);
    }

    bool writePosesAtomically(const std::filesystem::path &poses_path)
    {
        const auto temporary = poses_path.string() + ".tmp";
        std::ofstream poses_file(temporary, std::ios::trunc);
        if (!poses_file)
            return false;
        poses_file << std::setprecision(15);

        for (size_t i = 0; i < m_pgo->keyPoses().size(); ++i)
        {
            const auto &key_pose = m_pgo->keyPoses()[i];
            const Eigen::Quaterniond q(key_pose.r_global);
            poses_file << i << ' ' << key_pose.time << ' '
                       << key_pose.t_global.x() << ' ' << key_pose.t_global.y() << ' '
                       << key_pose.t_global.z() << ' ' << q.w() << ' ' << q.x() << ' '
                       << q.y() << ' ' << q.z() << '\n';
        }
        poses_file.flush();
        if (!poses_file)
            return false;
        poses_file.close();
        if (!syncFile(temporary))
            return false;

        std::error_code error;
        std::filesystem::rename(temporary, poses_path, error);
        if (error)
        {
            std::filesystem::remove(temporary);
            return false;
        }
        return syncDirectory(poses_path.parent_path());
    }

    bool persistKeyframe(size_t index)
    {
        const auto &key_pose = m_pgo->keyPoses().at(index);
        const std::filesystem::path directory(m_node_config.save_directory);
        const auto patches_path = directory / "patches";
        std::filesystem::create_directories(patches_path);

        const auto patch_path = patches_path / (std::to_string(index) + ".pcd");
        const auto temporary_patch = patches_path / (std::to_string(index) + ".tmp.pcd");
        if (pcl::io::savePCDFileBinary(temporary_patch.string(), *key_pose.body_cloud) != 0 ||
            !syncFile(temporary_patch))
            return false;

        std::error_code error;
        std::filesystem::rename(temporary_patch, patch_path, error);
        if (error)
        {
            std::filesystem::remove(temporary_patch);
            return false;
        }
        if (!syncDirectory(patches_path))
            return false;

        const Eigen::Quaterniond q(key_pose.r_local);
        std::ofstream journal(directory / "keyframes.txt", std::ios::app);
        if (!journal)
            return false;
        journal << std::setprecision(15);
        journal << index << ' ' << key_pose.time << ' '
                << key_pose.t_local.x() << ' ' << key_pose.t_local.y() << ' '
                << key_pose.t_local.z() << ' ' << q.w() << ' ' << q.x() << ' '
                << q.y() << ' ' << q.z() << '\n';
        journal.flush();
        if (!journal)
            return false;
        journal.close();
        return syncFile(directory / "keyframes.txt");
    }

    void timerCB()
    {
        const builtin_interfaces::msg::Time current_time = this->now();
        sendMapToOdom(current_time);

        CloudWithPose cp;
        {
            std::lock_guard<std::mutex> lock(m_state.message_mutex);
            if (m_state.cloud_buffer.empty())
                return;
            cp = std::move(m_state.cloud_buffer.front());
            m_state.cloud_buffer.pop();
        }

        const auto stamp = toRosTime(cp.pose.second);
        if (!m_pgo->addKeyPose(cp))
        {
            sendMapToOdom(stamp);
            return;
        }

        const size_t keyframe_index = m_pgo->keyPoses().size() - 1;
        if (!persistKeyframe(keyframe_index))
        {
            RCLCPP_FATAL(
                this->get_logger(),
                "Failed to persist PGO keyframe %zu; stopping to protect recoverability",
                keyframe_index);
            rclcpp::shutdown();
            return;
        }

        const bool loop_detected = m_pgo->searchForLoopPairs();
        m_pgo->smoothAndUpdate();

        const auto keyframe_count = static_cast<int>(m_pgo->keyPoses().size());
        if (loop_detected || keyframe_count % 20 == 0)
        {
            const auto directory = std::filesystem::path(m_node_config.save_directory);
            if (!writePosesAtomically(directory / "checkpoint_poses.txt"))
            {
                RCLCPP_FATAL(
                    this->get_logger(),
                    "Failed to save PGO pose checkpoint; stopping to protect recoverability");
                rclcpp::shutdown();
                return;
            }
        }
        sendMapToOdom(stamp);
        publishOptimizedPath(stamp);
        publishLoopMarkers(stamp);

        if (loop_detected)
        {
            const auto &pair = m_pgo->historyPairs().back();
            RCLCPP_INFO(
                this->get_logger(),
                "LOOP ACCEPTED: target=%zu source=%zu ICP score=%.6f, loops=%zu",
                pair.first, pair.second, m_pgo->lastLoopScore(),
                m_pgo->historyPairs().size());
        }
        if (m_node_config.map_publish_keyframe_interval > 0 &&
            (loop_detected ||
             keyframe_count % m_node_config.map_publish_keyframe_interval == 0))
        {
            publishGlobalMap(stamp);
        }
    }

    void saveMapCB(
        const std::shared_ptr<std_srvs::srv::Trigger::Request>,
        std::shared_ptr<std_srvs::srv::Trigger::Response> response)
    {
        if (m_pgo->keyPoses().empty())
        {
            response->success = false;
            response->message = "No PGO keyframes are available";
            return;
        }

        const std::filesystem::path directory(m_node_config.save_directory);
        const size_t second_pass_loops = m_pgo->runSecondPass();
        const auto &second_pass_stats = m_pgo->secondPassStats();
        RCLCPP_INFO(
            this->get_logger(),
            "Second-pass PGO candidates=%lu icp_attempts=%lu gate_passed=%lu loops_added=%zu",
            second_pass_stats.candidates, second_pass_stats.icp_attempts,
            second_pass_stats.gate_passed, second_pass_loops);

        const auto map_path = directory / "pgo_map.pcd";
        const auto poses_path = directory / "optimized_poses.txt";
        const auto patches_path = directory / "patches";
        if (!writePosesAtomically(poses_path))
        {
            response->success = false;
            response->message = "Second-pass PGO finished, but optimized poses could not be saved";
            return;
        }

        if (m_node_config.save_patches)
        {
            for (size_t i = 0; i < m_pgo->keyPoses().size(); ++i)
            {
                const auto patch_path = patches_path / (std::to_string(i) + ".pcd");
                if (!std::filesystem::exists(patch_path) && !persistKeyframe(i))
                {
                    response->success = false;
                    response->message = "Optimized poses saved, but one or more patches are missing";
                    return;
                }
            }
        }

        try
        {
            const auto map = buildOptimizedMap(m_node_config.map_resolution);
            const auto temporary_map = directory / "pgo_map.tmp.pcd";
            if (pcl::io::savePCDFileBinary(temporary_map.string(), *map) != 0 ||
                !syncFile(temporary_map))
                throw std::runtime_error("failed to write temporary PGO map");
            std::error_code error;
            std::filesystem::rename(temporary_map, map_path, error);
            if (error || !syncDirectory(directory))
                throw std::runtime_error(
                    error ? "failed to publish completed PGO map: " + error.message() :
                    "failed to synchronize completed PGO map directory");
            response->success = true;
            response->message = "Saved optimized poses, patches, and map to " + directory.string();
            std::filesystem::remove(directory / "checkpoint_poses.txt");
            syncDirectory(directory);
        }
        catch (const std::bad_alloc &)
        {
            response->success = false;
            response->message =
                "Optimized poses and patches are safe, but map assembly ran out of memory";
        }
        catch (const std::exception &error)
        {
            response->success = false;
            response->message =
                "Optimized poses and patches are safe, but map save failed: " +
                std::string(error.what());
        }
        RCLCPP_INFO(this->get_logger(), "%s", response->message.c_str());
    }

    NodeConfig m_node_config;
    Config m_pgo_config;
    NodeState m_state;
    rclcpp::CallbackGroup::SharedPtr m_input_group;
    rclcpp::CallbackGroup::SharedPtr m_processing_group;
    std::shared_ptr<SimplePGO> m_pgo;
    rclcpp::TimerBase::SharedPtr m_timer;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr m_loop_marker_pub;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr m_path_pub;
    rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr m_global_map_pub;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr m_save_map_srv;
    message_filters::Subscriber<sensor_msgs::msg::PointCloud2> m_cloud_sub;
    message_filters::Subscriber<nav_msgs::msg::Odometry> m_odom_sub;
    std::shared_ptr<tf2_ros::TransformBroadcaster> m_tf_broadcaster;
    std::shared_ptr<message_filters::Synchronizer<SyncPolicy>> m_sync;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::executors::MultiThreadedExecutor executor(
        rclcpp::ExecutorOptions(), 2);
    const auto node = std::make_shared<PGONode>();
    executor.add_node(node);
    executor.spin();
    rclcpp::shutdown();
    return 0;
}
