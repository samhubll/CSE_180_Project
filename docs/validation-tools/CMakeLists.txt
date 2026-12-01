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
find_package(nlohmann_json REQUIRED)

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
