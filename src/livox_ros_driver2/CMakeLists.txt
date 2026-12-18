# ROS 2 workspace build of the vendored Livox driver and SDK2 (MIT).
cmake_minimum_required(VERSION 3.14)
project(livox_ros_driver2 LANGUAGES C CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_POSITION_INDEPENDENT_CODE ON)
add_compile_definitions(BUILDING_ROS2)
include(cmake/version.cmake)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(PCL REQUIRED COMPONENTS common)
find_package(Threads REQUIRED)

# Build the bundled SDK directly; no /usr/local installation or root step.
add_subdirectory(Livox-SDK2/sdk_core)
target_link_libraries(livox_lidar_sdk_shared PRIVATE Threads::Threads)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/CustomPoint.msg" "msg/CustomMsg.msg"
  DEPENDENCIES std_msgs)
rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} rosidl_typesupport_cpp)

add_library(livox_driver SHARED
  src/livox_ros_driver2.cpp src/lddc.cpp src/driver_node.cpp
  src/lds.cpp src/lds_lidar.cpp
  src/comm/comm.cpp src/comm/ldq.cpp src/comm/semaphore.cpp
  src/comm/lidar_imu_data_queue.cpp src/comm/cache_index.cpp src/comm/pub_handler.cpp
  src/parse_cfg_file/parse_cfg_file.cpp src/parse_cfg_file/parse_livox_lidar_cfg.cpp
  src/call_back/lidar_common_callback.cpp src/call_back/livox_lidar_callback.cpp)
target_include_directories(livox_driver PRIVATE
  src 3rdparty ${PCL_INCLUDE_DIRS} Livox-SDK2/include)
ament_target_dependencies(livox_driver
  rclcpp rclcpp_components sensor_msgs std_msgs std_srvs pcl_conversions)
target_link_libraries(livox_driver
  livox_lidar_sdk_shared ${cpp_typesupport_target} ${PCL_LIBRARIES} Threads::Threads)
rclcpp_components_register_node(livox_driver
  PLUGIN "livox_ros::DriverNode" EXECUTABLE livox_ros_driver2_node)
install(TARGETS livox_driver LIBRARY DESTINATION lib)
install(DIRECTORY config launch_ROS2 DESTINATION share/${PROJECT_NAME})
ament_export_dependencies(rosidl_default_runtime)
ament_package()
