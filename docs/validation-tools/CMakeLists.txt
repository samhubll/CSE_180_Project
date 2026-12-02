cmake_minimum_required(VERSION 3.16)
project(cse180_validation_tools LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(action_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(rosgraph_msgs REQUIRED)
find_package(navigation REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(tf2_msgs REQUIRED)

file(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/stop_action_collector.cpp" collector_source_sha)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
  "${CMAKE_CURRENT_SOURCE_DIR}/stop_action_collector.cpp")
add_executable(stop_action_collector stop_action_collector.cpp)
target_compile_definitions(stop_action_collector PRIVATE
  COLLECTOR_SOURCE_SHA="${collector_source_sha}")
target_link_libraries(stop_action_collector nlohmann_json::nlohmann_json)
ament_target_dependencies(stop_action_collector
  rclcpp nav_msgs action_msgs geometry_msgs std_msgs)
install(TARGETS stop_action_collector DESTINATION bin)

file(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/cancel_mission.cpp" cancel_client_source_sha)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
  "${CMAKE_CURRENT_SOURCE_DIR}/cancel_mission.cpp")
add_executable(cancel_mission cancel_mission.cpp)
target_compile_definitions(cancel_mission PRIVATE
  CANCEL_CLIENT_SOURCE_SHA="${cancel_client_source_sha}")
target_link_libraries(cancel_mission nlohmann_json::nlohmann_json)
ament_target_dependencies(cancel_mission rclcpp std_srvs)
install(TARGETS cancel_mission DESTINATION bin)

file(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/clock_startup_probe.cpp" clock_probe_source_sha)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
  "${CMAKE_CURRENT_SOURCE_DIR}/clock_startup_probe.cpp")
add_executable(clock_startup_probe clock_startup_probe.cpp)
target_compile_definitions(clock_startup_probe PRIVATE PROBE_SOURCE_SHA="${clock_probe_source_sha}")
target_link_libraries(clock_startup_probe nlohmann_json::nlohmann_json)
ament_target_dependencies(clock_startup_probe rclcpp rosgraph_msgs navigation)
install(TARGETS clock_startup_probe DESTINATION bin)

add_executable(navigator_first_clock_probe navigator_first_clock_probe.cpp)
file(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/navigator_first_clock_probe.cpp" first_clock_probe_sha)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
  "${CMAKE_CURRENT_SOURCE_DIR}/navigator_first_clock_probe.cpp")
target_compile_definitions(navigator_first_clock_probe PRIVATE
  PROBE_SOURCE_SHA="${first_clock_probe_sha}"
  PRODUCTION_WORKER_SOURCE_SHA="34fdc27b0bbe12392600e9c7856aabf3506059d3881aca3b49bb844824cd7daf")
target_link_libraries(navigator_first_clock_probe nlohmann_json::nlohmann_json)
ament_target_dependencies(navigator_first_clock_probe navigation rclcpp rclcpp_action geometry_msgs)
install(TARGETS navigator_first_clock_probe DESTINATION bin)

add_executable(ros_fork_clock_launcher ros_fork_clock_launcher.cpp)
file(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/ros_fork_clock_launcher.cpp" fork_clock_launcher_sha)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
  "${CMAKE_CURRENT_SOURCE_DIR}/ros_fork_clock_launcher.cpp")
target_compile_definitions(ros_fork_clock_launcher PRIVATE
  FORK_LAUNCHER_SOURCE_SHA="${fork_clock_launcher_sha}")
target_link_libraries(ros_fork_clock_launcher nlohmann_json::nlohmann_json)
ament_target_dependencies(ros_fork_clock_launcher rclcpp rosgraph_msgs)
install(TARGETS ros_fork_clock_launcher DESTINATION bin)

# Diagnostic collector only; compile the existing perception implementation
# directly so this standalone tool needs no project build/install artifacts.
set(history_project_root "${CMAKE_CURRENT_SOURCE_DIR}/../..")
set(history_perception_source "${history_project_root}/search/src/perception.cpp")
set(history_perception_header "${history_project_root}/search/include/search/perception.hpp")
file(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/environment_history_probe.cpp" history_collector_sha)
file(SHA256 "${history_perception_source}" history_perception_sha)
file(SHA256 "${history_perception_header}" history_perception_header_sha)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
  "${CMAKE_CURRENT_SOURCE_DIR}/environment_history_probe.cpp"
  "${history_perception_source}" "${history_perception_header}")
add_library(history_probe_perception STATIC "${history_perception_source}")
target_include_directories(history_probe_perception PUBLIC
  "${history_project_root}/search/include")
ament_target_dependencies(history_probe_perception sensor_msgs vision_msgs geometry_msgs)
add_executable(environment_history_probe environment_history_probe.cpp)
target_compile_definitions(environment_history_probe PRIVATE
  HISTORY_COLLECTOR_SOURCE_SHA="${history_collector_sha}"
  HISTORY_PERCEPTION_SOURCE_SHA="${history_perception_sha}"
  HISTORY_PERCEPTION_HEADER_SHA="${history_perception_header_sha}")
target_link_libraries(environment_history_probe history_probe_perception nlohmann_json::nlohmann_json)
ament_target_dependencies(environment_history_probe
  rclcpp nav_msgs geometry_msgs sensor_msgs vision_msgs visualization_msgs
  tf2 tf2_ros tf2_geometry_msgs rcl_interfaces)
install(TARGETS environment_history_probe DESTINATION bin)

file(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/tf_epoch_fault.cpp" tf_epoch_fault_sha)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
  "${CMAKE_CURRENT_SOURCE_DIR}/tf_epoch_fault.cpp")
add_executable(tf_epoch_fault tf_epoch_fault.cpp)
target_compile_definitions(tf_epoch_fault PRIVATE TF_EPOCH_FAULT_SOURCE_SHA="${tf_epoch_fault_sha}")
target_link_libraries(tf_epoch_fault nlohmann_json::nlohmann_json)
ament_target_dependencies(tf_epoch_fault rclcpp std_msgs tf2_msgs)
install(TARGETS tf_epoch_fault DESTINATION bin)

file(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/odom_capture.cpp" odom_capture_sha)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
  "${CMAKE_CURRENT_SOURCE_DIR}/odom_capture.cpp")
add_executable(odom_capture odom_capture.cpp)
target_compile_definitions(odom_capture PRIVATE ODOM_CAPTURE_SOURCE_SHA="${odom_capture_sha}")
target_link_libraries(odom_capture nlohmann_json::nlohmann_json)
ament_target_dependencies(odom_capture rclcpp nav_msgs)
install(TARGETS odom_capture DESTINATION bin)

# Offline JSON/math analysis only: deliberately no ROS target dependencies.
file(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/odometry_analysis.cpp" odometry_analysis_sha)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
  "${CMAKE_CURRENT_SOURCE_DIR}/odometry_analysis.cpp")
add_executable(odometry_analysis odometry_analysis.cpp)
target_compile_definitions(odometry_analysis PRIVATE
  ODOMETRY_ANALYSIS_SOURCE_SHA="${odometry_analysis_sha}")
target_link_libraries(odometry_analysis nlohmann_json::nlohmann_json)
install(TARGETS odometry_analysis DESTINATION bin)

# Native validation truth is recorded only to files, never published into ROS.
find_package(gz_transport_vendor REQUIRED)
find_package(gz_msgs_vendor REQUIRED)
find_package(gz-transport13 REQUIRED)
find_package(gz-msgs10 REQUIRED)
find_package(OpenSSL REQUIRED)
file(SHA256 "${CMAKE_CURRENT_SOURCE_DIR}/native_pose_capture.cpp" native_pose_capture_sha)
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
  "${CMAKE_CURRENT_SOURCE_DIR}/native_pose_capture.cpp")
add_executable(native_pose_capture native_pose_capture.cpp)
target_compile_definitions(native_pose_capture PRIVATE
  NATIVE_POSE_CAPTURE_SOURCE_SHA="${native_pose_capture_sha}")
target_link_libraries(native_pose_capture nlohmann_json::nlohmann_json
  gz-transport13::core gz-msgs10::gz-msgs10 OpenSSL::Crypto)
ament_target_dependencies(native_pose_capture rclcpp)
install(TARGETS native_pose_capture DESTINATION bin)
