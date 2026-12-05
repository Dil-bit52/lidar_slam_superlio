

#ifndef SUPER_LIO_H_
#define SUPER_LIO_H_

#include <cassert>
#include <cstdint>
#include <filesystem>
#include <functional>
#include <iostream>
#include <memory>
#include <queue>
#include <vector>

#include <tbb/global_control.h>

#include <pcl/io/pcd_io.h>
#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>

#include "basic/alias.h"
#include "common/ds.h"
#include "common/timer.h"
#include "params.h"
#include "ESKF.h"
#include "OctVoxMap/OctVoxMap.hpp"
#include "OctVoxMap/VoxelGridFilter.h"
#include "ros/ROSWrapper.h"

namespace LI2Sup{

class SuperLIO{
public:
  using FrameCallback = std::function<void(const FrameOutput&)>;

  SuperLIO(){};
  virtual ~SuperLIO() = default;

  void setROSWrapper(const ROSWrapper::Ptr& wrapper){
    data_wrapper_ = wrapper;
  }
  void setFrameCallback(FrameCallback callback){
    frame_callback_ = std::move(callback);
  }
  std::size_t kfInitFramesConsumed() const { return kf_init_frames_consumed_; }
  std::size_t mapInitFramesConsumed() const { return map_init_frames_consumed_; }
  std::size_t outputFramesEmitted() const { return output_frames_emitted_; }
  bool movingStartDetected() const { return moving_start_detected_; }
  ESKF::Ptr getESKF() const { return kf_; }

  virtual void init();
  void process();
  bool processOnce();
  void saveMap();
  bool savePendingFragment();
  bool saveMapSnapshot(const std::string& snapshot_dir);
  void printTimeRecord();

protected:
  void stateWaitKFInit();
  void stateWaitMapInit();
  void stateProcess();
  virtual bool kf_init();
  virtual bool map_init();
  void Propagation_Undistort();
  void DownSample();
  void Observe();
  virtual void UpdateMap();
  virtual void Output();
  FrameOutput buildFrameOutput() const;
  virtual BASIC::CloudPtr mapCloudForSaving();
  void caceData();
  void ProcessCaceMap();
  bool mergeFragments(const std::string& pcd_folder, const std::string& output_map_name);

  using StateFn = void (SuperLIO::*)();
  using OctVoxMapType = OctVoxMap<BASIC::V3, BASIC::scalar>;
  using KNNHeapType = KNNHeap<5, BASIC::V3>;
  StateFn state_fn_;
  ESKF::Ptr kf_;
  OctVoxMapType::Ptr ivox_;
  VoxelGridClosest<BASIC::PointType> voxel_grid_fliter_;
  ROSWrapper::Ptr data_wrapper_;
  MeasureGroup measures_;
  
  bool flg_init_ = false;
  bool flg_first_scan_ = true;
  std::vector<DynamicState> propagate_states_;
  BASIC::CloudPtr scan_undistort_full_;
  BASIC::CloudPtr localization_cloud_;
  BASIC::CloudPtr ds_undistort_;
  BASIC::CloudPtr point_map_, world_pc_, ds_world_;
  int frame_num_ = 0;
  BASIC::SE3 sys_init_pose_;
  BASIC::SE3 last_pose_;

  std::size_t effect_knn_num_ = 0;
  BASIC::VV3 points_world_v3_, points_body_v3_;
  std::vector<uint8_t> effect_mask_;
  std::vector<uint8_t> effect_knn_mask_;
  std::vector<float> observe_lengths_;
  std::vector<int> effect_knn_idxs_;
  std::vector<std::pair<BASIC::M6, BASIC::V6>> H_R_;
  std::vector<std::array<double, 4>> abcd_vec_;
  int pcd_index_ = -1;

  int kf_init_imu_count_ = 0;
  BASIC::V3 kf_init_mean_gyro_ = BASIC::V3::Zero();
  BASIC::V3 kf_init_mean_acce_ = BASIC::V3::Zero();
  Eigen::Vector3d kf_init_mean_gyro_d_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d kf_init_mean_acce_d_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d kf_init_m2_gyro_d_ = Eigen::Vector3d::Zero();
  Eigen::Vector3d kf_init_m2_acce_d_ = Eigen::Vector3d::Zero();
  bool moving_start_detected_ = false;
  int target_map_init_frames_ = 4;
  int scan_wait_num_ = 0;
  bool rm_pcd_dir_done_ = false;
  int visual_pub_count_ = -1;
  std::size_t kf_init_frames_consumed_ = 0;
  std::size_t map_init_frames_consumed_ = 0;
  std::size_t output_frames_emitted_ = 0;
  FrameCallback frame_callback_;
  std::unique_ptr<tbb::global_control> tbb_control_;

  Timer time_record_;
};

} // namespace END.

#endif


