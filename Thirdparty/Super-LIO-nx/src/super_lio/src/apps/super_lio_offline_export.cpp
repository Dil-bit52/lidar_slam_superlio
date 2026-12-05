#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <nav_msgs/msg/odometry.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <rosbag2_compression/sequential_compression_reader.hpp>
#include <rosbag2_cpp/converter_options.hpp>
#include <rosbag2_cpp/reader.hpp>
#include <rosbag2_cpp/writer.hpp>
#include <rosbag2_storage/metadata_io.hpp>
#include <rosbag2_storage/storage_filter.hpp>
#include <rosbag2_storage/storage_options.hpp>
#include <rosbag2_storage/topic_metadata.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include "lio/params.h"
#include "lio/super_lio.h"
#include "ros/ROSWrapper.h"

namespace {

struct CliOptions {
  std::string bag_path;
  std::string params_file;
  std::string output_bag;
  std::string manifest_path;
  std::string tum_path;
  std::string imu_topic_override;
  std::string lidar_topic_override;
  std::string gnss_topic;
  std::string out_cloud_topic = "/rko_lio/frame";
  std::string out_odom_topic = "/rko_lio/odometry";
  std::string deskewed_source_override;
  int tbb_threads_override = -1;
  int filter_rate_override = -1;
  bool overwrite = false;
  std::vector<std::string> extra_ros_args;
};

void printUsage() {
  std::cerr
      << "Usage: super_lio_offline_export \\\n"
      << "  --bag <input_bag_dir> \\\n"
      << "  --params <super_lio_yaml> \\\n"
      << "  --output-bag <output_mcap_dir> \\\n"
      << "  [--manifest <manifest.json>] \\\n"
      << "  [--tum <odometry_tum.txt>] \\\n"
      << "  [--imu-topic <topic>] [--lidar-topic <topic>] [--gnss-topic <topic>] \\\n"
      << "  [--cloud-topic </rko_lio/frame>] [--odom-topic </rko_lio/odometry>] \\\n"
      << "  [--tbb-threads <N>] [--filter-rate <N>] \\\n"
      << "  [--deskewed-source localization|ds_undistort] [--overwrite]\n";
}

std::string jsonEscape(const std::string& input) {
  std::ostringstream oss;
  for (const char c : input) {
    switch (c) {
      case '"': oss << "\\\""; break;
      case '\\': oss << "\\\\"; break;
      case '\n': oss << "\\n"; break;
      case '\r': oss << "\\r"; break;
      case '\t': oss << "\\t"; break;
      default: oss << c; break;
    }
  }
  return oss.str();
}

CliOptions parseArgs(int argc, char** argv) {
  CliOptions opt;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    auto needValue = [&](const std::string& flag) -> std::string {
      if (i + 1 >= argc) {
        throw std::invalid_argument("Missing value for " + flag);
      }
      return argv[++i];
    };
    if (arg == "--help" || arg == "-h") {
      printUsage();
      std::exit(0);
    } else if (arg == "--bag") {
      opt.bag_path = needValue(arg);
    } else if (arg == "--params") {
      opt.params_file = needValue(arg);
    } else if (arg == "--output-bag") {
      opt.output_bag = needValue(arg);
    } else if (arg == "--manifest") {
      opt.manifest_path = needValue(arg);
    } else if (arg == "--tum") {
      opt.tum_path = needValue(arg);
    } else if (arg == "--imu-topic") {
      opt.imu_topic_override = needValue(arg);
    } else if (arg == "--lidar-topic") {
      opt.lidar_topic_override = needValue(arg);
    } else if (arg == "--gnss-topic") {
      opt.gnss_topic = needValue(arg);
    } else if (arg == "--cloud-topic") {
      opt.out_cloud_topic = needValue(arg);
    } else if (arg == "--odom-topic") {
      opt.out_odom_topic = needValue(arg);
    } else if (arg == "--tbb-threads") {
      opt.tbb_threads_override = std::stoi(needValue(arg));
    } else if (arg == "--filter-rate") {
      opt.filter_rate_override = std::stoi(needValue(arg));
    } else if (arg == "--deskewed-source") {
      opt.deskewed_source_override = needValue(arg);
    } else if (arg == "--overwrite") {
      opt.overwrite = true;
    } else if (arg == "--ros-args") {
      for (int j = i; j < argc; ++j) {
        opt.extra_ros_args.emplace_back(argv[j]);
      }
      break;
    } else {
      throw std::invalid_argument("Unknown option: " + arg);
    }
  }
  if (opt.bag_path.empty() || opt.params_file.empty() || opt.output_bag.empty()) {
    throw std::invalid_argument("--bag, --params, and --output-bag are required");
  }
  return opt;
}

std::unique_ptr<rosbag2_cpp::Reader> openBagReader(const std::string& bag_path) {
  rosbag2_storage::MetadataIo metadata_io;
  const auto metadata = metadata_io.read_metadata(bag_path);
  std::unique_ptr<rosbag2_cpp::Reader> reader;
  if (!metadata.compression_format.empty()) {
    reader = std::make_unique<rosbag2_cpp::Reader>(
        std::make_unique<rosbag2_compression::SequentialCompressionReader>());
  } else {
    reader = std::make_unique<rosbag2_cpp::Reader>();
  }

  rosbag2_storage::StorageOptions storage_options;
  storage_options.uri = bag_path;
  storage_options.storage_id = metadata.storage_identifier;
  rosbag2_cpp::ConverterOptions converter_options;
  converter_options.input_serialization_format = "cdr";
  converter_options.output_serialization_format = "cdr";
  reader->open(storage_options, converter_options);
  return reader;
}

}  // namespace

int main(int argc, char** argv) {
  try {
    const CliOptions opt = parseArgs(argc, argv);
    namespace fs = std::filesystem;

    if (!fs::exists(opt.bag_path)) {
      throw std::runtime_error("Input bag does not exist: " + opt.bag_path);
    }
    if (!fs::is_regular_file(opt.params_file)) {
      throw std::runtime_error("Params YAML does not exist: " + opt.params_file);
    }
    if (fs::exists(opt.output_bag)) {
      if (!opt.overwrite) {
        throw std::runtime_error(
            "Output bag already exists (pass --overwrite to replace): " + opt.output_bag);
      }
      fs::remove_all(opt.output_bag);
    }
    if (fs::path(opt.output_bag).has_parent_path()) {
      fs::create_directories(fs::path(opt.output_bag).parent_path());
    }

    std::vector<std::string> ros_arg_strings;
    ros_arg_strings.emplace_back(argv[0]);
    ros_arg_strings.emplace_back("--ros-args");
    ros_arg_strings.emplace_back("--params-file");
    ros_arg_strings.emplace_back(opt.params_file);
    if (opt.tbb_threads_override >= 0) {
      ros_arg_strings.emplace_back("-p");
      ros_arg_strings.emplace_back(
          "lio.runtime.tbb_threads:=" + std::to_string(opt.tbb_threads_override));
    }
    if (opt.filter_rate_override > 0) {
      ros_arg_strings.emplace_back("-p");
      ros_arg_strings.emplace_back(
          "lio.sensor.filter_rate:=" + std::to_string(opt.filter_rate_override));
    }
    if (!opt.deskewed_source_override.empty()) {
      ros_arg_strings.emplace_back("-p");
      ros_arg_strings.emplace_back(
          "lio.output.deskewed_scan_source:=" + opt.deskewed_source_override);
    }
    if (!opt.imu_topic_override.empty()) {
      ros_arg_strings.emplace_back("-p");
      ros_arg_strings.emplace_back("lio.ros.imu_topic:=" + opt.imu_topic_override);
    }
    if (!opt.lidar_topic_override.empty()) {
      ros_arg_strings.emplace_back("-p");
      ros_arg_strings.emplace_back("lio.ros.lidar_topic:=" + opt.lidar_topic_override);
    }
    for (std::size_t i = 0; i < opt.extra_ros_args.size(); ++i) {
      if (i == 0 && opt.extra_ros_args[i] == "--ros-args") {
        continue;
      }
      ros_arg_strings.push_back(opt.extra_ros_args[i]);
    }

    std::vector<char*> ros_argv;
    ros_argv.reserve(ros_arg_strings.size());
    for (auto& s : ros_arg_strings) {
      ros_argv.push_back(s.data());
    }
    rclcpp::init(static_cast<int>(ros_argv.size()), ros_argv.data());

    auto wrapper = std::make_shared<LI2Sup::ROSWrapper>(rclcpp::NodeOptions(), /*enable_io=*/false);
    auto lio = std::make_shared<LI2Sup::SuperLIO>();
    lio->setROSWrapper(wrapper);
    lio->init();

    const std::string imu_topic = LI2Sup::g_imu_topic;
    const std::string lidar_topic = LI2Sup::g_lidar_topic;

    rosbag2_cpp::Writer writer;
    rosbag2_storage::StorageOptions out_storage;
    out_storage.uri = opt.output_bag;
    out_storage.storage_id = "mcap";
    rosbag2_cpp::ConverterOptions out_converter;
    out_converter.input_serialization_format = "cdr";
    out_converter.output_serialization_format = "cdr";
    writer.open(out_storage, out_converter);

    writer.create_topic({opt.out_cloud_topic, "sensor_msgs/msg/PointCloud2", "cdr", ""});
    writer.create_topic({opt.out_odom_topic, "nav_msgs/msg/Odometry", "cdr", ""});
    bool gnss_topic_created = false;

    rclcpp::Serialization<sensor_msgs::msg::PointCloud2> cloud_ser;
    rclcpp::Serialization<nav_msgs::msg::Odometry> odom_ser;
    rclcpp::Serialization<sensor_msgs::msg::Imu> imu_ser;

    std::ofstream tum_stream;
    if (!opt.tum_path.empty()) {
      if (fs::path(opt.tum_path).has_parent_path()) {
        fs::create_directories(fs::path(opt.tum_path).parent_path());
      }
      tum_stream.open(opt.tum_path, std::ios::out | std::ios::trunc);
      if (!tum_stream.is_open()) {
        throw std::runtime_error("Failed to open TUM output: " + opt.tum_path);
      }
      tum_stream << std::fixed << std::setprecision(9);
    }

    // Derived T_B_L = T_B_I * T_I_L for online rigid-body identity self-check.
    const Eigen::Matrix3d R_B_I = LI2Sup::g_odom_robo_R_d.transpose();
    const Eigen::Vector3d& t_B_I = LI2Sup::g_odom_robo_t_d;
    const Eigen::Matrix3d R_B_L = R_B_I * LI2Sup::g_lidar_imu_R_d;
    const Eigen::Vector3d t_B_L = R_B_I * LI2Sup::g_lidar_imu_t_d + t_B_I;
    const Eigen::Quaterniond q_B_L(R_B_L);

    std::size_t written_pairs = 0;
    std::size_t empty_output_clouds = 0;
    std::size_t total_raw_points = 0;
    std::size_t total_filtered_points = 0;
    std::size_t total_registration_points = 0;
    std::size_t total_output_points = 0;
    std::size_t max_registration_points = 0;
    int64_t first_output_stamp_ns = 0;
    int64_t last_output_stamp_ns = 0;
    double max_rigid_identity_err_m = 0.0;
    std::string recorded_lidar_frame;

    lio->setFrameCallback([&](const LI2Sup::FrameOutput& frame) {
      if (frame.lidar_frame == frame.body_frame) {
        throw std::runtime_error(
            "Invalid frame contract: lidar_frame equals body_frame (" + frame.lidar_frame + ")");
      }
      if (!frame.robo_position.allFinite() || !std::isfinite(frame.robo_quat.w()) ||
          !std::isfinite(frame.robo_quat.x()) || !std::isfinite(frame.robo_quat.y()) ||
          !std::isfinite(frame.robo_quat.z())) {
        throw std::runtime_error("Non-finite odometry pose at stamp_ns=" +
                                 std::to_string(frame.stamp_ns));
      }
      if (!frame.lidar_cloud || frame.lidar_cloud->empty()) {
        ++empty_output_clouds;
        return;
      }

      if (recorded_lidar_frame.empty()) {
        recorded_lidar_frame = frame.lidar_frame;
      }

      // Check rigid-body identity on sampled points: T_O_B * T_B_L * p_L == T_O_I * T_I_L * p_L.
      const Eigen::Matrix3d R_O_B = frame.robo_quat.toRotationMatrix();
      const Eigen::Vector3d& t_O_B = frame.robo_position;
      const Eigen::Matrix3d R_O_I = frame.imu_pose.R_.cast<double>();
      const Eigen::Vector3d t_O_I = frame.imu_pose.t_.cast<double>();
      const std::size_t n_pts = frame.lidar_cloud->size();
      const std::size_t sample_indices[3] = {0, n_pts / 2, n_pts - 1};
      for (const std::size_t idx : sample_indices) {
        const auto& pt = frame.lidar_cloud->points[idx];
        const Eigen::Vector3d p_L(pt.x, pt.y, pt.z);
        const Eigen::Vector3d p_O_via_base = R_O_B * (R_B_L * p_L + t_B_L) + t_O_B;
        const Eigen::Vector3d p_I = LI2Sup::g_lidar_imu_R_d * p_L + LI2Sup::g_lidar_imu_t_d;
        const Eigen::Vector3d p_O_via_imu = R_O_I * p_I + t_O_I;
        const double err = (p_O_via_base - p_O_via_imu).norm();
        if (err > max_rigid_identity_err_m) {
          max_rigid_identity_err_m = err;
        }
      }

      const auto ros_stamp = LI2Sup::ROSWrapper::nsToRosTime(frame.stamp_ns);
      const rclcpp::Time bag_time(frame.stamp_ns);

      sensor_msgs::msg::PointCloud2 cloud_msg;
      pcl::toROSMsg(*frame.lidar_cloud, cloud_msg);
      cloud_msg.header.frame_id = frame.lidar_frame;
      cloud_msg.header.stamp = ros_stamp;

      nav_msgs::msg::Odometry odom_msg;
      odom_msg.header.frame_id = frame.odom_frame;
      odom_msg.child_frame_id = frame.body_frame;
      odom_msg.header.stamp = ros_stamp;
      odom_msg.pose.pose.position.x = frame.robo_position.x();
      odom_msg.pose.pose.position.y = frame.robo_position.y();
      odom_msg.pose.pose.position.z = frame.robo_position.z();
      odom_msg.pose.pose.orientation.x = frame.robo_quat.x();
      odom_msg.pose.pose.orientation.y = frame.robo_quat.y();
      odom_msg.pose.pose.orientation.z = frame.robo_quat.z();
      odom_msg.pose.pose.orientation.w = frame.robo_quat.w();
      odom_msg.twist.twist.linear.x = frame.imu_velocity_odom.x();
      odom_msg.twist.twist.linear.y = frame.imu_velocity_odom.y();
      odom_msg.twist.twist.linear.z = frame.imu_velocity_odom.z();

      const std::size_t cloud_cap = cloud_msg.data.size() + 4096;
      auto ser_cloud = std::make_shared<rclcpp::SerializedMessage>(cloud_cap);
      if (ser_cloud->get_rcl_serialized_message().buffer != nullptr && ser_cloud->capacity() > 0) {
        std::memset(ser_cloud->get_rcl_serialized_message().buffer, 0, ser_cloud->capacity());
      }
      cloud_ser.serialize_message(&cloud_msg, ser_cloud.get());
      writer.write(ser_cloud, opt.out_cloud_topic, "sensor_msgs/msg/PointCloud2", bag_time);

      auto ser_odom = std::make_shared<rclcpp::SerializedMessage>(2048);
      if (ser_odom->get_rcl_serialized_message().buffer != nullptr && ser_odom->capacity() > 0) {
        std::memset(ser_odom->get_rcl_serialized_message().buffer, 0, ser_odom->capacity());
      }
      odom_ser.serialize_message(&odom_msg, ser_odom.get());
      writer.write(ser_odom, opt.out_odom_topic, "nav_msgs/msg/Odometry", bag_time);

      if (tum_stream.is_open()) {
        const double stamp_sec = static_cast<double>(ros_stamp.sec) +
                                 static_cast<double>(ros_stamp.nanosec) * 1e-9;
        tum_stream << stamp_sec << ' '
                   << frame.robo_position.x() << ' '
                   << frame.robo_position.y() << ' '
                   << frame.robo_position.z() << ' '
                   << frame.robo_quat.x() << ' '
                   << frame.robo_quat.y() << ' '
                   << frame.robo_quat.z() << ' '
                   << frame.robo_quat.w() << '\n';
      }

      if (written_pairs == 0) {
        first_output_stamp_ns = frame.stamp_ns;
      }
      last_output_stamp_ns = frame.stamp_ns;
      ++written_pairs;
      total_raw_points += frame.raw_points;
      total_filtered_points += frame.filtered_points;
      total_registration_points += frame.registration_points;
      total_output_points += n_pts;
      if (frame.registration_points > max_registration_points) {
        max_registration_points = frame.registration_points;
      }
    });

    auto reader = openBagReader(opt.bag_path);
    rosbag2_storage::StorageFilter filter;
    filter.topics = {imu_topic, lidar_topic};
    if (!opt.gnss_topic.empty()) {
      filter.topics.push_back(opt.gnss_topic);
    }
    reader->set_filter(filter);

    std::size_t gnss_passthrough_count = 0;
    while (reader->has_next()) {
      auto bag_msg = reader->read_next();
      if (bag_msg->topic_name == imu_topic) {
        rclcpp::SerializedMessage serialized(*bag_msg->serialized_data);
        auto imu_msg = std::make_shared<sensor_msgs::msg::Imu>();
        imu_ser.deserialize_message(&serialized, imu_msg.get());
        wrapper->pushImu(imu_msg);
      } else if (bag_msg->topic_name == lidar_topic) {
        rclcpp::SerializedMessage serialized(*bag_msg->serialized_data);
        auto lidar_msg = std::make_shared<sensor_msgs::msg::PointCloud2>();
        cloud_ser.deserialize_message(&serialized, lidar_msg.get());
        wrapper->pushLidar(lidar_msg);
      } else if (!opt.gnss_topic.empty() && bag_msg->topic_name == opt.gnss_topic) {
        if (!gnss_topic_created) {
          writer.create_topic({opt.gnss_topic, "sensor_msgs/msg/NavSatFix", "cdr", ""});
          gnss_topic_created = true;
        }
        writer.write(bag_msg);
        ++gnss_passthrough_count;
      }
      while (lio->processOnce()) {
      }
    }

    // Drain any remaining scans that have full IMU coverage at EOF.
    while (lio->processOnce()) {
    }

    const std::size_t dropped_trailing = wrapper->pendingLidarCount();

    if (tum_stream.is_open()) {
      tum_stream.flush();
      tum_stream.close();
    }
    writer.close();

    const std::string manifest_file =
        opt.manifest_path.empty()
            ? (fs::path(opt.output_bag) / "frontend_manifest.json").string()
            : opt.manifest_path;
    if (fs::path(manifest_file).has_parent_path()) {
      fs::create_directories(fs::path(manifest_file).parent_path());
    }
    std::ofstream mf(manifest_file, std::ios::out | std::ios::trunc);
    if (!mf.is_open()) {
      throw std::runtime_error("Failed to open manifest path: " + manifest_file);
    }
    mf << std::fixed << std::setprecision(9);
    mf << "{\n"
       << "  \"frontend\": \"super_lio\",\n"
       << "  \"raw_bag_path\": \"" << jsonEscape(fs::absolute(opt.bag_path).string()) << "\",\n"
       << "  \"params_file\": \"" << jsonEscape(fs::absolute(opt.params_file).string()) << "\",\n"
       << "  \"output_bag_path\": \"" << jsonEscape(fs::absolute(opt.output_bag).string()) << "\",\n"
       << "  \"input_imu_topic\": \"" << jsonEscape(imu_topic) << "\",\n"
       << "  \"input_lidar_topic\": \"" << jsonEscape(lidar_topic) << "\",\n"
       << "  \"output_cloud_topic\": \"" << jsonEscape(opt.out_cloud_topic) << "\",\n"
       << "  \"output_odom_topic\": \"" << jsonEscape(opt.out_odom_topic) << "\",\n"
       << "  \"odom_frame\": \"" << jsonEscape(LI2Sup::g_odom_frame) << "\",\n"
       << "  \"body_frame\": \"" << jsonEscape(LI2Sup::g_body_frame) << "\",\n"
       << "  \"lidar_frame\": \"" << jsonEscape(recorded_lidar_frame) << "\",\n"
       << "  \"tbb_threads\": " << LI2Sup::g_tbb_threads << ",\n"
       << "  \"filter_rate\": " << LI2Sup::g_filter_rate << ",\n"
       << "  \"base_blind_m\": " << std::sqrt(static_cast<double>(LI2Sup::g_base_blind2)) << ",\n"
       << "  \"imu_blind_m\": " << std::sqrt(static_cast<double>(LI2Sup::g_blind2)) << ",\n"
       << "  \"lidar_output_blind_m\": " << std::sqrt(static_cast<double>(LI2Sup::g_output_blind2)) << ",\n"
       << "  \"deskewed_scan_source\": \"" << jsonEscape(LI2Sup::g_output_deskewed_source) << "\",\n"
       << "  \"extrinsic_lidar2base_quat_xyzw_xyz\": ["
       << q_B_L.x() << ", " << q_B_L.y() << ", " << q_B_L.z() << ", " << q_B_L.w() << ", "
       << t_B_L.x() << ", " << t_B_L.y() << ", " << t_B_L.z() << "],\n"
       << "  \"counts\": {\n"
       << "    \"raw_imu_messages\": " << wrapper->rawImuCount() << ",\n"
       << "    \"raw_lidar_messages\": " << wrapper->rawLidarCount() << ",\n"
       << "    \"empty_input_lidar_frames\": " << wrapper->emptyLidarCount() << ",\n"
       << "    \"dropped_out_of_order_frames\": " << wrapper->droppedOutOfOrderLidarCount() << ",\n"
       << "    \"dropped_unbracketed_frames\": " << wrapper->droppedUnbracketedLidarCount() << ",\n"
       << "    \"kf_init_frames_consumed\": " << lio->kfInitFramesConsumed() << ",\n"
       << "    \"map_init_frames_consumed\": " << lio->mapInitFramesConsumed() << ",\n"
       << "    \"output_frames_emitted\": " << lio->outputFramesEmitted() << ",\n"
       << "    \"written_pairs\": " << written_pairs << ",\n"
       << "    \"empty_output_clouds\": " << empty_output_clouds << ",\n"
       << "    \"dropped_trailing_frames\": " << dropped_trailing << ",\n"
       << "    \"gnss_passthrough_messages\": " << gnss_passthrough_count << "\n"
       << "  },\n"
       << "  \"points\": {\n"
       << "    \"mean_raw_points\": "
       << (written_pairs ? static_cast<double>(total_raw_points) / written_pairs : 0.0) << ",\n"
       << "    \"mean_filtered_points\": "
       << (written_pairs ? static_cast<double>(total_filtered_points) / written_pairs : 0.0) << ",\n"
       << "    \"mean_registration_points\": "
       << (written_pairs ? static_cast<double>(total_registration_points) / written_pairs : 0.0) << ",\n"
       << "    \"max_registration_points\": " << max_registration_points << ",\n"
       << "    \"mean_output_points\": "
       << (written_pairs ? static_cast<double>(total_output_points) / written_pairs : 0.0) << "\n"
       << "  },\n"
       << "  \"stamps\": {\n"
       << "    \"first_output_stamp_ns\": " << first_output_stamp_ns << ",\n"
       << "    \"last_output_stamp_ns\": " << last_output_stamp_ns << "\n"
       << "  },\n"
       << "  \"diagnostics\": {\n"
       << "    \"max_rigid_identity_err_m\": " << max_rigid_identity_err_m << ",\n"
       << "    \"moving_start_detected\": " << (lio->movingStartDetected() ? "true" : "false") << "\n"
       << "  }\n"
       << "}\n";
    mf.close();

    std::cout << "super_lio_offline_export OK: written_pairs=" << written_pairs
              << " kf_init=" << lio->kfInitFramesConsumed()
              << " map_init=" << lio->mapInitFramesConsumed()
              << " moving_start=" << (lio->movingStartDetected() ? "true" : "false")
              << " trailing=" << dropped_trailing
              << " max_reg_pts=" << max_registration_points
              << " max_rigid_err_m=" << std::scientific << max_rigid_identity_err_m
              << " manifest=" << manifest_file << std::endl;

    rclcpp::shutdown();
    return 0;
  } catch (const std::exception& ex) {
    std::cerr << "super_lio_offline_export FAILED: " << ex.what() << std::endl;
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
    return 1;
  }
}
