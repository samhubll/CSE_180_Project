// Copyright 2026 CSE180 student
// SPDX-License-Identifier: Apache-2.0
// Fresh-launch AMCL prior only. No robot motion, truth input or recovery reset.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>

#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "lifecycle_msgs/msg/state.hpp"
#include "lifecycle_msgs/srv/get_state.hpp"
#include "rcl_interfaces/msg/parameter_type.hpp"
#include "rcl_interfaces/srv/get_parameters.hpp"
#include "rclcpp/rclcpp.hpp"
#include "search/localization_startup.hpp"

using namespace std::chrono_literals;
using Pose = geometry_msgs::msg::PoseWithCovarianceStamped;
using Parameters = rcl_interfaces::srv::GetParameters;
using State = lifecycle_msgs::srv::GetState;

template<class Service>
typename Service::Response::SharedPtr request(
  const std::shared_ptr<rclcpp::Node> & node,
  const typename rclcpp::Client<Service>::SharedPtr & client,
  const typename Service::Request::SharedPtr & message)
{
  if (!client->service_is_ready()) {return {};}
  auto future = client->async_send_request(message);
  if (rclcpp::spin_until_future_complete(node, future, 250ms) ==
    rclcpp::FutureReturnCode::SUCCESS) {return future.get();}
  client->remove_pending_request(future);
  return {};
}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int result = 1;
  try {
    auto node = std::make_shared<rclcpp::Node>("localization_initializer");
    const bool startup = node->declare_parameter<bool>("startup_initialization", false);
    const double timeout = node->declare_parameter<double>("startup_timeout_wall_sec", 180.0);
    if (!startup || !node->get_parameter("use_sim_time").as_bool() ||
      !std::isfinite(timeout) || timeout < 5 || timeout > 180)
    {
      throw std::runtime_error(
        "Fresh launch requires startup_initialization/use_sim_time and timeout [5,180]");
    }
    const auto begun = std::chrono::steady_clock::now();
    const auto wall = [&]() {
        return std::chrono::duration<double>(std::chrono::steady_clock::now() - begun).count();
      };
    auto states = node->create_client<State>("amcl/get_state");
    auto parameters = node->create_client<Parameters>("amcl/get_parameters");
    auto publisher = node->create_publisher<Pose>("initialpose", rclcpp::QoS(1).reliable());
    bool published = false, observed = false, preexisting_pose = false;
    int64_t published_ns = 0;
    search::LocalizationPrior prior;
    Pose::SharedPtr candidate;
    auto poses = node->create_subscription<Pose>(
      "amcl_pose", rclcpp::QoS(1).reliable().transient_local(),
      [&](const Pose::SharedPtr pose) {
        if (!published) {preexisting_pose = true; return;}
        // One bounded candidate lets a legal /clock callback lag catch up.
        // Future data never completes initialization before its source time.
        candidate = pose;
      });
    search::LocalizationStartup guard;
    while (rclcpp::ok() && wall() < timeout && !observed) {
      rclcpp::spin_some(node);
      guard.observe_clock(node->now().nanoseconds(), node->get_clock()->ros_time_is_active(),
        wall());
      if (guard.clock_rewound()) {throw std::runtime_error("Clock rewound during startup");}
      if (published && candidate) {
        const auto & p = candidate->pose.pose;
        const auto & q = p.orientation;
        const auto stamp = rclcpp::Time(candidate->header.stamp).nanoseconds();
        if (search::valid_initialization_response(
            stamp, published_ns, node->now().nanoseconds(), candidate->header.frame_id,
            {p.position.x, p.position.y, p.position.z, q.x, q.y, q.z, q.w},
            candidate->pose.covariance))
        {
          observed = true;
          const auto & c = candidate->pose.covariance;
          RCLCPP_INFO(node->get_logger(),
            "STARTUP_PRIOR_OBSERVED source_ns=%ld variance_x=%.9g variance_y=%.9g variance_yaw=%.9g",
            stamp, c[0], c[7], c[35]);
          break;
        }
      }
      if (!published) {
        if (preexisting_pose) {
          throw std::runtime_error("AMCL already published a pose; refusing reinitialization");
        }
        auto active = request<State>(node, states, std::make_shared<State::Request>());
        if (!active ||
          active->current_state.id != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE)
        {
          rclcpp::sleep_for(50ms); continue;
        }
        auto query = std::make_shared<Parameters::Request>();
        query->names = {"initial_pose.x", "initial_pose.y", "initial_pose.yaw",
          "global_frame_id", "use_sim_time", "set_initial_pose"};
        auto response = request<Parameters>(node, parameters, query);
        if (!response) {continue;}
        using Type = rcl_interfaces::msg::ParameterType;
        const auto & v = response->values;
        if (v.size() != 6 || v[0].type != Type::PARAMETER_DOUBLE ||
          v[1].type != Type::PARAMETER_DOUBLE || v[2].type != Type::PARAMETER_DOUBLE ||
          v[3].type != Type::PARAMETER_STRING || v[4].type != Type::PARAMETER_BOOL ||
          v[5].type != Type::PARAMETER_BOOL)
        {throw std::runtime_error("AMCL startup parameter types are invalid");}
        prior = {v[0].double_value, v[1].double_value, v[2].double_value,
          v[3].string_value, v[4].bool_value, v[5].bool_value};
        if (!search::valid_startup_prior(prior)) {
          throw std::runtime_error(
            "Require finite configured map prior, AMCL simulated time and set_initial_pose=false");
        }
        bool subscriber = false;
        for (const auto & endpoint :
          node->get_subscriptions_info_by_topic(publisher->get_topic_name()))
        {
          subscriber = subscriber || (endpoint.node_name() == "amcl" &&
            endpoint.node_namespace() == node->get_namespace());
        }
        active = request<State>(node, states, std::make_shared<State::Request>());
        if (!active ||
          active->current_state.id != lifecycle_msgs::msg::State::PRIMARY_STATE_ACTIVE)
        {
          continue;
        }
        rclcpp::spin_some(node);
        guard.observe_clock(node->now().nanoseconds(), node->get_clock()->ros_time_is_active(),
          wall());
        if (wall() >= timeout || !guard.claim_publish(prior, true, subscriber, preexisting_pose,
          wall()))
        {
          rclcpp::sleep_for(50ms); continue;
        }
        Pose pose;
        pose.header.frame_id = prior.frame;
        pose.header.stamp = node->now();
        pose.pose.pose.position.x = prior.x;
        pose.pose.pose.position.y = prior.y;
        pose.pose.pose.orientation.z = std::sin(prior.yaw / 2);
        pose.pose.pose.orientation.w = std::cos(prior.yaw / 2);
        pose.pose.covariance[0] = pose.pose.covariance[7] = search::kInitialPositionVariance;
        pose.pose.covariance[35] = search::kInitialYawVariance;
        published_ns = rclcpp::Time(pose.header.stamp).nanoseconds();
        published = true;
        publisher->publish(pose);
        RCLCPP_INFO(node->get_logger(),
          "STARTUP_PRIOR_PUBLISHED source_ns=%ld frame=%s x=%.9g y=%.9g yaw=%.9g variance_xy=%.9g variance_yaw=%.9g count=1",
          published_ns, prior.frame.c_str(), prior.x, prior.y, prior.yaw,
          search::kInitialPositionVariance, search::kInitialYawVariance);
      }
      rclcpp::sleep_for(20ms);
    }
    if (!rclcpp::ok() || !observed) {
      throw std::runtime_error(
        "Startup interrupted/timed out before a fresh nonzero-covariance AMCL pose");
    }
    RCLCPP_INFO(node->get_logger(),
      "STARTUP_INITIALIZATION_COMPLETE one publication; no accuracy claim");
    result = 0;
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("localization_initializer"), "%s", error.what());
  }
  rclcpp::shutdown();
  return result;
}
