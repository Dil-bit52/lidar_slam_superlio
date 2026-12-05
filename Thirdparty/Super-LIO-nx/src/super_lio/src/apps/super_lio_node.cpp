

#include <memory>

#include <rclcpp/rclcpp.hpp>

#include "ros/ROSWrapper.h"
#include "lio/super_lio_reloc.h"


using namespace LI2Sup;

int main(int argc, char** argv){
  rclcpp::init(argc, argv);

  ROSWrapper::Ptr data_wrapper = std::make_shared<ROSWrapper>();
  
  auto lio = std::make_shared<SuperLIO>();
  lio->setROSWrapper(data_wrapper);
  lio->init();

  auto timer = data_wrapper->create_wall_timer(
    std::chrono::milliseconds(2),
    [lio]() {
      for (int i = 0; i < 4 && rclcpp::ok() && lio->processOnce(); ++i) {
      }
    },
    data_wrapper->getProcessCallbackGroup()
  );

  rclcpp::executors::MultiThreadedExecutor executor(
    rclcpp::ExecutorOptions(), 3);
  executor.add_node(data_wrapper);
  executor.spin();
  executor.remove_node(data_wrapper);

  LOG(INFO) << GREEN << " ---> [SuperLIO Node Summary] raw_imu=" << data_wrapper->rawImuCount()
            << " raw_lidar=" << data_wrapper->rawLidarCount()
            << " empty_lidar=" << data_wrapper->emptyLidarCount()
            << " out_of_order=" << data_wrapper->droppedOutOfOrderLidarCount()
            << " unbracketed=" << data_wrapper->droppedUnbracketedLidarCount()
            << " kf_init=" << lio->kfInitFramesConsumed()
            << " map_init=" << lio->mapInitFramesConsumed()
            << " emitted=" << lio->outputFramesEmitted()
            << " pending_lidar=" << data_wrapper->pendingLidarCount() << RESET;

  lio->saveMap();
  lio->printTimeRecord();

  rclcpp::shutdown();
  return 0;
}
