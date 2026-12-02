cmake_minimum_required(VERSION 3.8)
project(search)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(navigation REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(action_msgs REQUIRED)
find_package(nav2_controller REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(pluginlib REQUIRED)
find_package(lifecycle_msgs REQUIRED)
find_package(nav2_minimal_tb4_description REQUIRED)
find_program(CSE180_RUBY_EXECUTABLE ruby REQUIRED)
find_program(CSE180_XACRO_EXECUTABLE xacro REQUIRED)

# Expand the stock robot, then verify exactly one effective kinematic field
# changes. Physical joints, collisions, sensors and wheel radius stay stock.
get_filename_component(description_upstream_share
  "${nav2_minimal_tb4_description_DIR}" DIRECTORY)
file(GLOB_RECURSE description_upstream_inputs CONFIGURE_DEPENDS
  "${description_upstream_share}/urdf/*.xacro")
set(description_directory "${CMAKE_CURRENT_BINARY_DIR}/description")
set(description_stock "${description_directory}/turtlebot4-stock.urdf")
set(description_calibrated "${description_directory}/turtlebot4-calibrated.urdf")
set(description_provenance "${description_directory}/provenance.json")
add_custom_command(
  OUTPUT "${description_stock}" "${description_calibrated}" "${description_provenance}"
  COMMAND "${CSE180_RUBY_EXECUTABLE}"
    "${CMAKE_CURRENT_SOURCE_DIR}/../scripts/newcalibrated-description.rb"
    --upstream-share "${description_upstream_share}"
    --spec "${CMAKE_CURRENT_SOURCE_DIR}/description/calibration.json"
    --xacro "${CSE180_XACRO_EXECUTABLE}"
    --stock-output "${description_stock}" --output "${description_calibrated}"
    --manifest "${description_provenance}"
  DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/../scripts/newcalibrated-description.rb"
    "${CMAKE_CURRENT_SOURCE_DIR}/description/calibration.json"
    ${description_upstream_inputs}
  VERBATIM)
add_custom_target(calibrated_robot_description ALL
  DEPENDS "${description_stock}" "${description_calibrated}" "${description_provenance}")
install(FILES "${description_stock}" "${description_calibrated}" "${description_provenance}"
  "${CMAKE_CURRENT_SOURCE_DIR}/description/calibration.json"
  "${CMAKE_CURRENT_SOURCE_DIR}/description/README.md"
  DESTINATION share/${PROJECT_NAME}/description)

# Embed the same identity used by the acceptance collector. Changing source,
# tests, dependencies or run scripts reconfigures this build and its identity.
file(GLOB_RECURSE identity_inputs CONFIGURE_DEPENDS
  "${CMAKE_CURRENT_SOURCE_DIR}/*"
  "${CMAKE_CURRENT_SOURCE_DIR}/../detector/*"
  "${CMAKE_CURRENT_SOURCE_DIR}/../scripts/*")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${identity_inputs})
execute_process(
  COMMAND ruby "${CMAKE_CURRENT_SOURCE_DIR}/../scripts/acceptance-results.rb" --identity
  OUTPUT_VARIABLE CSE180_SOURCE_IDENTITY OUTPUT_STRIP_TRAILING_WHITESPACE
  COMMAND_ERROR_IS_FATAL ANY)

add_library(mission_core src/mission.cpp)
target_include_directories(mission_core PUBLIC include)
add_library(localization_quality src/localization_quality.cpp)
target_include_directories(localization_quality PUBLIC include)
add_library(stable_goal_checker SHARED src/stable_goal_checker.cpp)
target_include_directories(stable_goal_checker PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(stable_goal_checker
  rclcpp rclcpp_lifecycle geometry_msgs rcl_interfaces
  nav2_controller nav2_core nav2_costmap_2d pluginlib)
pluginlib_export_plugin_description_file(nav2_core stable_goal_checker_plugin.xml)
install(TARGETS stable_goal_checker LIBRARY DESTINATION lib)
install(FILES include/search/stable_goal_checker.hpp include/search/goal_stability.hpp
  DESTINATION include/search)
add_executable(navigator_worker src/navigator_worker.cpp)
target_link_libraries(navigator_worker nlohmann_json::nlohmann_json)
ament_target_dependencies(navigator_worker navigation rclcpp rclcpp_action geometry_msgs)
install(TARGETS navigator_worker DESTINATION lib/${PROJECT_NAME})

add_executable(localization_initializer src/localization_initializer.cpp)
target_include_directories(localization_initializer PRIVATE include)
ament_target_dependencies(localization_initializer
  rclcpp geometry_msgs rcl_interfaces lifecycle_msgs)
install(TARGETS localization_initializer DESTINATION lib/${PROJECT_NAME})

add_library(perception src/perception.cpp)
target_include_directories(perception PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
ament_target_dependencies(perception geometry_msgs sensor_msgs vision_msgs)

# Keep changing build metadata in a tiny translation unit. This preserves the
# runtime identity guard without recompiling the ROS-heavy controller whenever
# another source/test/script changes, especially on the host-mounted workspace.
set(identity_source "${CMAKE_CURRENT_BINARY_DIR}/source_identity.cpp")
file(WRITE "${identity_source}"
  "// Generated from the acceptance source/configuration identity.\n"
  "namespace search_mission {\n"
  "const char * compiled_source_identity()\n"
  "{return \"${CSE180_SOURCE_IDENTITY}\";}\n"
  "}\n")
add_executable(search src/search.cpp src/mission_controller.cpp "${identity_source}")
target_link_libraries(search perception mission_core localization_quality nlohmann_json::nlohmann_json)
ament_target_dependencies(search
  rclcpp rclcpp_action geometry_msgs sensor_msgs vision_msgs visualization_msgs
  tf2 tf2_ros tf2_geometry_msgs nav_msgs nav2_msgs std_msgs std_srvs rcl_interfaces
  action_msgs)
install(TARGETS search DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_test REQUIRED)
  ament_add_test(test_calibrated_description
    COMMAND "${CSE180_RUBY_EXECUTABLE}"
      "${CMAKE_CURRENT_SOURCE_DIR}/test/test_calibrated_description.rb"
      "${description_stock}" "${description_calibrated}"
      "${CMAKE_CURRENT_SOURCE_DIR}/description/calibration.json"
      "${AMENT_TEST_RESULTS_DIR}/${PROJECT_NAME}/test_calibrated_description.xml"
    TIMEOUT 30)
  ament_add_gtest(test_mission test/test_mission.cpp)
  ament_add_gtest(test_heading_feedback test/test_heading_feedback.cpp)
  target_include_directories(test_heading_feedback PRIVATE include)
  target_link_libraries(test_mission mission_core)
  ament_add_gtest(test_localization_quality test/test_localization_quality.cpp)
  target_link_libraries(test_localization_quality localization_quality)
  ament_add_gtest(test_goal_stability test/test_goal_stability.cpp)
  target_include_directories(test_goal_stability PRIVATE include)
  ament_add_gtest(test_localization_startup test/test_localization_startup.cpp)
  target_include_directories(test_localization_startup PRIVATE include)
  add_executable(score_mission test/score_mission.cpp)
  target_link_libraries(score_mission nlohmann_json::nlohmann_json)
  install(TARGETS score_mission DESTINATION lib/${PROJECT_NAME})
  add_test(NAME score_mission_self_test COMMAND score_mission --self-test)
  add_executable(environment_probe test/environment_probe.cpp)
  target_link_libraries(environment_probe perception nlohmann_json::nlohmann_json)
  ament_target_dependencies(environment_probe
    rclcpp nav_msgs geometry_msgs sensor_msgs vision_msgs visualization_msgs
    tf2 tf2_ros tf2_geometry_msgs rcl_interfaces)
  install(TARGETS environment_probe DESTINATION lib/${PROJECT_NAME})
  add_executable(validation_fault test/validation_fault.cpp)
  target_link_libraries(validation_fault perception nlohmann_json::nlohmann_json)
  ament_target_dependencies(validation_fault rclcpp geometry_msgs)
  install(TARGETS validation_fault DESTINATION lib/${PROJECT_NAME})
  ament_add_gtest(test_perception test/test_perception.cpp)
  target_link_libraries(test_perception perception)
  ament_target_dependencies(test_perception tf2 tf2_ros tf2_geometry_msgs)
  add_executable(search_live_probe test/live_probe.cpp)
  ament_target_dependencies(search_live_probe
    rclcpp sensor_msgs vision_msgs visualization_msgs geometry_msgs
    tf2 tf2_ros tf2_geometry_msgs)
  install(TARGETS search_live_probe DESTINATION lib/${PROJECT_NAME})
  add_executable(validation_motion test/validation_motion.cpp)
  ament_target_dependencies(validation_motion rclcpp rclcpp_action geometry_msgs navigation)
  install(TARGETS validation_motion DESTINATION lib/${PROJECT_NAME})
  add_executable(range_probe test/range_probe.cpp)
  target_link_libraries(range_probe perception nlohmann_json::nlohmann_json)
  ament_target_dependencies(range_probe
    rclcpp geometry_msgs sensor_msgs vision_msgs tf2 tf2_ros tf2_geometry_msgs)
  install(TARGETS range_probe DESTINATION lib/${PROJECT_NAME})
  ament_add_gtest(test_coverage_plan test/test_coverage_plan.cpp)
  target_include_directories(test_coverage_plan PRIVATE include)
  add_executable(coverage_map test/coverage_map.cpp)
  target_include_directories(coverage_map PRIVATE include)
  install(TARGETS coverage_map DESTINATION lib/${PROJECT_NAME})
  add_executable(check_coverage_paths test/check_coverage_paths.cpp)
  target_include_directories(check_coverage_paths PRIVATE include)
  target_link_libraries(check_coverage_paths nlohmann_json::nlohmann_json)
  ament_target_dependencies(check_coverage_paths rclcpp rclcpp_action nav2_msgs geometry_msgs)
  install(TARGETS check_coverage_paths DESTINATION lib/${PROJECT_NAME})
  add_executable(validation_initial_pose test/validation_initial_pose.cpp)
  ament_target_dependencies(validation_initial_pose rclcpp geometry_msgs)
  install(TARGETS validation_initial_pose DESTINATION lib/${PROJECT_NAME})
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
