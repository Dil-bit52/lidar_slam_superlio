cmake_minimum_required(VERSION 3.16)
project(super_lio VERSION 2.0 LANGUAGES CXX C)

set(CMAKE_SUPPRESS_DEVELOPER_WARNINGS 1 CACHE STRING "Suppress developer warnings" FORCE)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -pthread -fexceptions -flto=auto")
set(CMAKE_C_FLAGS_RELEASE "-O3 -Wall -fPIC")
set(SUPER_LIO_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/")


find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rosidl_default_runtime REQUIRED)

find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(rosbag2_cpp REQUIRED)
find_package(rosbag2_storage REQUIRED)
find_package(rosbag2_compression REQUIRED)


find_package(Eigen3 REQUIRED NO_MODULE)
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
find_package(glog CONFIG REQUIRED)
find_package(TBB REQUIRED)
find_package(basic REQUIRED)


rosidl_generate_interfaces(${PROJECT_NAME}
  msg/CloudPose.msg
  msg/CloudPose2.msg
  DEPENDENCIES std_msgs sensor_msgs geometry_msgs
)

rosidl_get_typesupport_target(
  cpp_typesupport_target
  ${PROJECT_NAME}
  "rosidl_typesupport_cpp"
)

include_directories(
  include
  3rdparty
  ${EIGEN3_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
)

file(GLOB_RECURSE LIO_LIB_SRC "src/lio/*.cpp" "src/ros/*.cpp")
file(GLOB_RECURSE LIO_LIB_HEADERS "include/lio/*.hpp" "include/lio/*.h")

add_library(lio ${LIO_LIB_SRC} ${LIO_LIB_HEADERS})
target_compile_definitions(lio PUBLIC ROOT="${SUPER_LIO_ROOT}")

ament_target_dependencies(lio PUBLIC
  rclcpp
  std_msgs
  geometry_msgs
  sensor_msgs
  visualization_msgs
  nav_msgs
  tf2_ros
  pcl_conversions
  basic
  rosidl_default_runtime
)

target_link_libraries(lio PUBLIC
  Eigen3::Eigen
  pcl_common
  pcl_io
  pcl_filters
  pcl_kdtree
  pcl_registration
  glog::glog
  TBB::tbb
  pthread
  ${cpp_typesupport_target}
)

add_executable(super_lio_node src/apps/super_lio_node.cpp)
target_link_libraries(super_lio_node
  lio
  ${cpp_typesupport_target}
)

add_executable(relocation_node src/apps/relocation_node.cpp)
target_link_libraries(relocation_node
  lio
  ${cpp_typesupport_target}
)

add_executable(super_lio_offline_export src/apps/super_lio_offline_export.cpp)
target_link_libraries(super_lio_offline_export
  lio
  ${cpp_typesupport_target}
)
ament_target_dependencies(super_lio_offline_export
  rclcpp
  sensor_msgs
  nav_msgs
  pcl_conversions
  rosbag2_cpp
  rosbag2_storage
  rosbag2_compression
)

add_executable(super_lio_unit_tests src/apps/super_lio_unit_tests.cpp)
target_link_libraries(super_lio_unit_tests
  lio
  ${cpp_typesupport_target}
)
ament_target_dependencies(super_lio_unit_tests
  rclcpp
  sensor_msgs
  nav_msgs
  pcl_conversions
)

install(TARGETS
  lio
  EXPORT export_lio
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
)

install(TARGETS
  super_lio_node
  relocation_node
  super_lio_offline_export
  super_lio_unit_tests
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  include/
  3rdparty/
  DESTINATION include/${PROJECT_NAME}
)

install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

install(PROGRAMS
  scripts/static_map_publisher.py
  scripts/save_2d_map.py
  scripts/generate_pgo_2d_map.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config/
  DESTINATION share/${PROJECT_NAME}/config
)

install(DIRECTORY rviz/
  DESTINATION share/${PROJECT_NAME}/rviz
)

ament_export_targets(export_lio HAS_LIBRARY_TARGET)
ament_export_dependencies(
  rclcpp std_msgs geometry_msgs sensor_msgs visualization_msgs nav_msgs tf2_ros pcl_conversions basic
  Eigen3 glog TBB rosidl_default_runtime
)
ament_export_include_directories(include/${PROJECT_NAME})
ament_export_libraries(lio)

ament_package(CONFIG_EXTRAS cmake/super_lio_pcl_dependencies.cmake)
