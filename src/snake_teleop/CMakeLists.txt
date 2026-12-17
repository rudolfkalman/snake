cmake_minimum_required(VERSION 3.8)
project(snake_teleop)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(Eigen3 REQUIRED NO_MODULE)
find_package(orocos_kdl_vendor REQUIRED)
find_package(kdl_parser REQUIRED)
find_package(urdf REQUIRED)
find_package(snake_interfaces REQUIRED)

add_library(stair_gait STATIC src/stair_gait.cpp)
target_compile_features(stair_gait PUBLIC cxx_std_17)
target_include_directories(stair_gait PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

add_library(c2e_transport STATIC
  src/c2e_transport.cpp
  src/c2e_watchdog.cpp
)
target_compile_features(c2e_transport PUBLIC cxx_std_17)
target_include_directories(c2e_transport PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

add_executable(c2e_sender_node src/c2e_sender_node.cpp)
ament_target_dependencies(c2e_sender_node
  rclcpp
  sensor_msgs
  std_msgs
)

install(TARGETS
  c2e_sender_node
  DESTINATION lib/${PROJECT_NAME}
)

add_executable(snake_controller src/snake_controller.cpp)
target_compile_features(snake_controller PUBLIC cxx_std_17)
target_include_directories(snake_controller PRIVATE include)

ament_target_dependencies(snake_controller
  rclcpp
  std_msgs
  std_srvs
  sensor_msgs
  geometry_msgs
  tf2_ros
  tf2_eigen
  kdl_parser
  urdf
  snake_interfaces
)
target_link_libraries(snake_controller Eigen3::Eigen stair_gait)

install(TARGETS
  snake_controller
  DESTINATION lib/${PROJECT_NAME}
)

install(TARGETS c2e_transport
  ARCHIVE DESTINATION lib
)
install(DIRECTORY include/
  DESTINATION include
)

install(FILES
  STAIRS.md
  C2E_TRANSPORT.md
  src/controller_mapping.txt
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  enable_testing()
  add_executable(test_stair_gait test/test_stair_gait.cpp)
  target_compile_features(test_stair_gait PUBLIC cxx_std_17)
  target_include_directories(test_stair_gait PRIVATE include)
  target_link_libraries(test_stair_gait stair_gait)
  add_test(NAME stair_gait COMMAND test_stair_gait)

  find_package(Threads REQUIRED)
  add_executable(test_c2e_transport test/test_c2e_transport.cpp)
  target_compile_features(test_c2e_transport PUBLIC cxx_std_17)
  target_include_directories(test_c2e_transport PRIVATE include)
  target_link_libraries(test_c2e_transport c2e_transport Threads::Threads)
  add_test(NAME c2e_transport COMMAND test_c2e_transport)

  add_executable(test_c2e_watchdog test/test_c2e_watchdog.cpp)
  target_compile_features(test_c2e_watchdog PUBLIC cxx_std_17)
  target_include_directories(test_c2e_watchdog PRIVATE include)
  target_link_libraries(test_c2e_watchdog c2e_transport)
  add_test(NAME c2e_watchdog COMMAND test_c2e_watchdog)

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
