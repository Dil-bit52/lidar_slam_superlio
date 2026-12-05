// The graph_based_slam backend for the browser demo: GraphSlamApplication (loop search over the
// submaps, loop-edge set, g2o pose-graph optimization) behind a small C API, single-threaded.
//
// The page feeds it every RKO-LIO odometry output (pose and deskewed scan, web/slam_web.cpp). As
// graph_slam_offline_runner does (offline_pipeline.cpp), a submap is made each time the odometry
// has moved submap_distance_threshold from the last one, holding that output's scan in the body
// frame; every new submap runs the loop search of GraphSlamApplication::processSubmaps, and the
// pose graph is optimized whenever a loop edge is added. The page then moves each submap's points
// by its correction (optimized pose x odometry pose^-1).
//
// web/slam_pipeline_main.cpp replays a clip through odometry and this backend natively, so a
// WebAssembly run can be compared with a native one (web/README.md).
#include <pcl/filters/voxel_grid.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <iostream>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

#include "graph_based_slam/graph_slam_application.hpp"
#include "graph_based_slam/submap_creation.hpp"
#include "graph_based_slam/target_cloud_cache.hpp"

#ifdef __EMSCRIPTEN__
#include <emscripten/emscripten.h>
#define API extern "C" EMSCRIPTEN_KEEPALIVE
#else
#define API extern "C"
#endif

namespace {

using Cloud = pcl::PointCloud<pcl::PointXYZI>;

template <typename T>
T value(const nlohmann::json& j, const char* name, const T& fallback) {
  return j.contains(name) && !j.at(name).is_null() ? j.at(name).get<T>() : fallback;
}

// graph_based_slam's defaults (graph_slam_config.hpp, param/graphbasedslam.yaml) for the
// parameters the page can set; graph_slam_composition.cpp maps them the same way.
struct BackendParams {
  double submap_distance_threshold = 1.5;
  double submap_voxel_leaf_size = 0.2;  // the stored scan; the loop search filters again
  graphslam::GraphSlamApplicationConfig app;
  graphslam::pose_graph::AdjacentEdgeConfig adjacent;
  graphslam::pose_graph::LoopEdgeConfig loop;
  int iterations = 10;

  explicit BackendParams(const nlohmann::json& j) {
    submap_distance_threshold = value(j, "submap_distance_threshold", submap_distance_threshold);
    submap_voxel_leaf_size = value(j, "submap_voxel_leaf_size", submap_voxel_leaf_size);
    app.registration_method = value<std::string>(j, "registration_method", "GICP");
    app.ndt_resolution = value(j, "ndt_resolution", 1.5);
    app.gicp_max_correspondence_distance = value(j, "gicp_max_correspondence_distance", 30.0);
    app.gicp_transformation_epsilon = value(j, "gicp_transformation_epsilon", 1e-8);
    app.voxel_leaf_size = value(j, "voxel_leaf_size", 0.2);
    app.loop_search_query_stride = value(j, "loop_search_query_stride", 1);
    app.loop_edge_dedup_index_window = value(j, "loop_edge_dedup_index_window", 8);
    auto& search = app.loop_search;
    search.search_submap_num = value(j, "search_submap_num", 3);
    search.target_voxel_leaf_size = app.voxel_leaf_size;
    auto& aggregator = search.aggregator;
    aggregator.max_loop_candidate_count = value(j, "max_loop_candidate_count", 3);
    aggregator.distance_loop_closure = value(j, "distance_loop_closure", 30.0);
    aggregator.range_of_searching_loop_closure = value(j, "range_of_searching_loop_closure", 20.0);
    aggregator.scan_context_query_stride = 1;
    aggregator.scan_context_exclude_recent = 50;
    auto& gates = search.gates;
    gates.generic_score_threshold = value(j, "threshold_loop_closure_score", 1.5);
    gates.scan_context_score_threshold = -1.0;
    gates.max_translation_m = value(j, "loop_max_translation_delta", 15.0);
    gates.max_rotation_deg = value(j, "loop_max_rotation_delta_deg", 45.0);
    gates.overlap_max_distance_m = 0.5;
    gates.max_drift_offset_m = 0.5;
    gates.max_translation_descriptor_m = -1.0;
    gates.max_rotation_descriptor_deg = -1.0;
    adjacent.num_adjacent_pose_constraints = value(j, "num_adjacent_pose_constraints", 5);
    adjacent.info_weight = value(j, "adjacent_edge_info_weight", 1000.0);
    loop.info_weight = value(j, "loop_edge_info_weight", 100.0);
    loop.robust_kernel_type = value<std::string>(j, "loop_edge_robust_kernel_type", "huber");
    loop.robust_kernel_delta = value(j, "loop_edge_robust_kernel_delta", 1.0);
    iterations = value(j, "pose_graph_iterations", iterations);
    debug = value(j, "debug", false);
    aggregator.debug = debug;
  }
  bool debug = false;
};

void toPose7(const Eigen::Isometry3d& pose, double* out) {
  const Eigen::Vector3d t = pose.translation();
  const Eigen::Quaterniond q(pose.rotation());
  const double values[7] = {t.x(), t.y(), t.z(), q.x(), q.y(), q.z(), q.w()};
  for (int i = 0; i < 7; ++i) out[i] = values[i];
}

Eigen::Isometry3d fromPose7(const double* p) {
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.linear() = Eigen::Quaterniond(p[6], p[3], p[4], p[5]).normalized().toRotationMatrix();
  pose.translation() = Eigen::Vector3d(p[0], p[1], p[2]);
  return pose;
}

class Backend {
public:
  explicit Backend(const nlohmann::json& params)
      : params_(params), app_(new graphslam::GraphSlamApplication(params_.app)) {}

  // Returns 0 (no submap), 1 (new submap) or 2 (new submap that added a loop edge; the pose graph
  // was optimized).
  int addFrame(double time_s, const double* pose7, int n, const float* world_xyz) {
    const Eigen::Isometry3d pose = fromPose7(pose7);
    const auto decision = graphslam::submap_creation::evaluate(
        pose.translation(), !submaps_.empty(), last_position_, params_.submap_distance_threshold);
    if (!decision.create) return 0;
    travel_ += decision.distance;
    last_position_ = pose.translation();

    // The scan in the body frame, voxel-filtered.
    Cloud::Ptr body(new Cloud);
    body->reserve(std::size_t(n));
    const Eigen::Isometry3f inverse = pose.inverse().cast<float>();
    for (int i = 0; i < n; ++i) {
      const Eigen::Vector3f p = inverse * Eigen::Vector3f(world_xyz[3 * i], world_xyz[3 * i + 1],
                                                          world_xyz[3 * i + 2]);
      pcl::PointXYZI point;
      point.x = p.x();
      point.y = p.y();
      point.z = p.z();
      point.intensity = 0.0f;
      body->push_back(point);
    }
    Cloud::Ptr stored(new Cloud);
    if (params_.submap_voxel_leaf_size > 0.0 && !body->empty()) {
      pcl::VoxelGrid<pcl::PointXYZI> voxel;
      const float leaf = float(params_.submap_voxel_leaf_size);
      voxel.setLeafSize(leaf, leaf, leaf);
      voxel.setInputCloud(body);
      voxel.filter(*stored);
    } else {
      stored = body;
    }

    // A new submap starts at its odometry pose moved by the latest correction.
    const Eigen::Isometry3d initial = correction() * pose;
    graphslam::backend_core::SubmapMeta meta;
    meta.pose = Eigen::Affine3d(pose.matrix());
    meta.travel_distance = travel_;
    meta.content_revision = graphslam::backend_core::targetCloudContentRevision(*stored);
    submaps_.push_back(meta);
    clouds_.push_back(stored);
    times_.push_back(time_s);
    optimized_.push_back(initial);

    const auto events = app_->processSubmaps(
        submaps_, [this](int index) { return clouds_[std::size_t(index)]; });
    bool changed = false;
    for (const auto& event : events) {
      changed = changed || event.graph_changed;
      if (params_.debug) {
        for (const auto& line : event.search_output.logs) std::cerr << line.text << "\n";
      }
    }
    if (!changed) return 1;
    optimize();
    return 2;
  }

  // The latest submap's optimized pose x its odometry pose^-1: maps odometry to the map frame.
  Eigen::Isometry3d correction() const {
    if (submaps_.empty()) return Eigen::Isometry3d::Identity();
    return optimized_.back() * Eigen::Isometry3d(submaps_.back().pose.matrix()).inverse();
  }

  std::size_t submapCount() const { return submaps_.size(); }
  Eigen::Isometry3d odometryPose(std::size_t i) const {
    return Eigen::Isometry3d(submaps_[i].pose.matrix());
  }
  const Eigen::Isometry3d& optimizedPose(std::size_t i) const { return optimized_[i]; }
  double time(std::size_t i) const { return times_[i]; }
  std::vector<graphslam::GraphSlamApplication::LoopEdge> loopEdges() const {
    return app_->stateSnapshot().loop_edges;
  }
  int optimizations() const { return optimizations_; }

private:
  void optimize() {
    graphslam::PoseGraphRequest request;
    request.submaps.resize(submaps_.size());
    for (std::size_t i = 0; i < submaps_.size(); ++i) {
      request.submaps[i].pose = Eigen::Isometry3d(submaps_[i].pose.matrix());
    }
    request.adjacent_config = params_.adjacent;
    request.loop_config = params_.loop;
    request.iterations = params_.iterations;
    const auto result = app_->optimize(request);
    if (result.poses.size() == submaps_.size()) {
      optimized_ = result.poses;
      ++optimizations_;
    }
  }

  BackendParams params_;
  std::unique_ptr<graphslam::GraphSlamApplication> app_;
  std::vector<graphslam::backend_core::SubmapMeta> submaps_;
  std::vector<Cloud::Ptr> clouds_;
  std::vector<double> times_;
  std::vector<Eigen::Isometry3d> optimized_;
  Eigen::Vector3d last_position_ = Eigen::Vector3d::Zero();
  double travel_ = 0.0;
  int optimizations_ = 0;
};

std::unique_ptr<Backend> g_backend;
double g_pose_buffer[7];
int g_pair_buffer[2];
std::string g_text;

}  // namespace

API int backend_create(const char* params_json) {
  try {
    g_backend.reset(new Backend(nlohmann::json::parse(params_json)));
    return 1;
  } catch (const std::exception& e) {
    std::cerr << "backend_create: " << e.what() << "\n";
    return 0;
  }
}
API int backend_add_frame(double time_s, const double* pose7, int n, const float* world_xyz) {
  try {
    return g_backend->addFrame(time_s, pose7, n, world_xyz);
  } catch (const std::exception& e) {
    std::cerr << "backend_add_frame: " << e.what() << "\n";
    return -1;
  }
}
API int backend_submap_count() { return int(g_backend->submapCount()); }
API const double* backend_submap_odometry_pose(int i) {
  toPose7(g_backend->odometryPose(std::size_t(i)), g_pose_buffer);
  return g_pose_buffer;
}
API const double* backend_submap_optimized_pose(int i) {
  toPose7(g_backend->optimizedPose(std::size_t(i)), g_pose_buffer);
  return g_pose_buffer;
}
API const double* backend_correction() {
  toPose7(g_backend->correction(), g_pose_buffer);
  return g_pose_buffer;
}
API int backend_loop_count() { return int(g_backend->loopEdges().size()); }
API const int* backend_loop_pair(int i) {
  const auto edges = g_backend->loopEdges();
  g_pair_buffer[0] = edges[std::size_t(i)].pair_id.first;
  g_pair_buffer[1] = edges[std::size_t(i)].pair_id.second;
  return g_pair_buffer;
}
API int backend_optimization_count() { return g_backend->optimizations(); }
// The optimized submap poses as TUM lines (time x y z qx qy qz qw).
API const char* backend_trajectory_tum() {
  std::ostringstream out;
  char line[256];
  for (std::size_t i = 0; i < g_backend->submapCount(); ++i) {
    double p[7];
    toPose7(g_backend->optimizedPose(i), p);
    std::snprintf(line, sizeof(line), "%.9f %.9f %.9f %.9f %.9f %.9f %.9f %.9f\n",
                  g_backend->time(i), p[0], p[1], p[2], p[3], p[4], p[5], p[6]);
    out << line;
  }
  g_text = out.str();
  return g_text.c_str();
}
