cmake_minimum_required(VERSION 3.8)
project(pgo)

set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED True)
set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -fexceptions")
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -pthread -fexceptions")

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-O3)
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
set(CMAKE_DISABLE_FIND_PACKAGE_VTK TRUE)
find_package(PCL 1.12.1 EXACT REQUIRED COMPONENTS
  common
  io
  filters
  kdtree
  registration
)
unset(CMAKE_DISABLE_FIND_PACKAGE_VTK)
find_package(pcl_conversions REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(rosbag2_cpp REQUIRED)
find_package(super_lio REQUIRED)

find_package(GTSAM REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(CUDA REQUIRED)

set(BBS3D_DEFAULT_ROOTS
  ${CMAKE_CURRENT_SOURCE_DIR}/../../../3d_bbs/.local-install
)
find_path(CPU_BBS3D_INCLUDE_DIR cpu_bbs3d/bbs3d.hpp
  HINTS
    ${CPU_BBS3D_ROOT}
    $ENV{CPU_BBS3D_ROOT}
    ${BBS3D_DEFAULT_ROOTS}
  PATH_SUFFIXES include
  REQUIRED
)
find_library(CPU_BBS3D_LIBRARY cpu_bbs3d
  HINTS
    ${CPU_BBS3D_ROOT}
    $ENV{CPU_BBS3D_ROOT}
    ${BBS3D_DEFAULT_ROOTS}
  PATH_SUFFIXES lib
  REQUIRED
)
find_library(GPU_BBS3D_LIBRARY gpu_bbs3d
  HINTS
    ${GPU_BBS3D_ROOT}
    $ENV{GPU_BBS3D_ROOT}
    ${BBS3D_DEFAULT_ROOTS}
  PATH_SUFFIXES lib
  REQUIRED
)

include_directories(
  ${EIGEN3_INCLUDE_DIR}
  ${PCL_INCLUDE_DIRS}
  ${CPU_BBS3D_INCLUDE_DIR}
  ${CUDA_INCLUDE_DIRS}
)

set(SRC_LIST
  src/pgos/commons.cpp
  src/pgos/simple_pgo.cpp
)

add_executable(pgo_node src/pgo_node.cpp ${SRC_LIST})
ament_target_dependencies(
  pgo_node
  rclcpp std_msgs sensor_msgs nav_msgs message_filters pcl_conversions
  tf2_ros geometry_msgs visualization_msgs std_srvs
)
target_link_libraries(
  pgo_node
  pcl_common
  pcl_io
  pcl_filters
  pcl_kdtree
  pcl_registration
  ${CPU_BBS3D_LIBRARY}
  ${GPU_BBS3D_LIBRARY}
  ${CUDA_LIBRARIES}
  gtsam
  yaml-cpp
)

add_executable(pgo_offline_bag src/pgo_offline_bag.cpp ${SRC_LIST})
set_property(TARGET pgo_offline_bag PROPERTY CXX_STANDARD 20)
ament_target_dependencies(
  pgo_offline_bag
  rclcpp sensor_msgs rosbag2_cpp super_lio
)
target_link_libraries(
  pgo_offline_bag
  super_lio::lio
  pcl_common
  pcl_io
  pcl_filters
  pcl_kdtree
  pcl_registration
  ${CPU_BBS3D_LIBRARY}
  ${GPU_BBS3D_LIBRARY}
  ${CUDA_LIBRARIES}
  gtsam
  yaml-cpp
)

get_filename_component(CPU_BBS3D_LIBRARY_DIR "${CPU_BBS3D_LIBRARY}" DIRECTORY)
get_filename_component(GPU_BBS3D_LIBRARY_DIR "${GPU_BBS3D_LIBRARY}" DIRECTORY)
set_target_properties(pgo_node pgo_offline_bag PROPERTIES
  INSTALL_RPATH "${CPU_BBS3D_LIBRARY_DIR};${GPU_BBS3D_LIBRARY_DIR}"
)


install(TARGETS pgo_node pgo_offline_bag DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(DIRECTORY rviz DESTINATION share/${PROJECT_NAME})


if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
