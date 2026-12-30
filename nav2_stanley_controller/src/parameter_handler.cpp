// Copyright (c) 2026 Joshua Wallace
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include "nav2_stanley_controller/parameter_handler.hpp"

namespace nav2_stanley_controller
{

using rcl_interfaces::msg::ParameterType;

ParameterHandler::ParameterHandler(
  const nav2::LifecycleNode::SharedPtr & node, const std::string & plugin_name,
  const rclcpp::Logger & logger)
: nav2_util::ParameterHandler<Parameters>(node, logger), plugin_name_(plugin_name)
{
  params_.crosstrack_gain = node->declare_or_get_parameter(
    plugin_name_ + ".crosstrack_gain", 1.0);
  params_.softening_constant = node->declare_or_get_parameter(
    plugin_name_ + ".softening_constant", 1.0);
  params_.heading_gain = node->declare_or_get_parameter(
    plugin_name_ + ".heading_gain", 1.0);
  params_.crosstrack_gain_reverse = node->declare_or_get_parameter(
    plugin_name_ + ".crosstrack_gain_reverse", 0.5);
  params_.heading_gain_reverse = node->declare_or_get_parameter(
    plugin_name_ + ".heading_gain_reverse", 1.0);
  params_.curvature_gain_reverse = node->declare_or_get_parameter(
    plugin_name_ + ".curvature_gain_reverse", 1.0);
  params_.curvature_preview_time = node->declare_or_get_parameter(
    plugin_name_ + ".curvature_preview_time", 0.0);
  params_.curvature_window = node->declare_or_get_parameter(
    plugin_name_ + ".curvature_window", 0.5);
  params_.use_curvature_speed_scaling = node->declare_or_get_parameter(
    plugin_name_ + ".use_curvature_speed_scaling", true);
  const auto obstacle_distances = node->declare_or_get_parameter(
    plugin_name_ + ".obstacle_distances", std::vector<double>{});
  const auto obstacle_speeds = node->declare_or_get_parameter(
    plugin_name_ + ".obstacle_speeds", std::vector<double>{});
  if (obstacle_distances.size() != obstacle_speeds.size() ||
    !std::is_sorted(obstacle_distances.begin(), obstacle_distances.end()))
  {
    throw std::runtime_error(
            "obstacle_distances must be increasing, with one of obstacle_speeds for each");
  }
  params_.obstacle_table.distances.assign(obstacle_distances.begin(), obstacle_distances.end());
  params_.obstacle_table.speeds.assign(obstacle_speeds.begin(), obstacle_speeds.end());
  params_.max_lateral_accel = node->declare_or_get_parameter(
    plugin_name_ + ".max_lateral_accel", 1.0);
  params_.steering_error_slowdown_start = node->declare_or_get_parameter(
    plugin_name_ + ".steering_error_slowdown_start", 0.2);
  params_.steering_error_slowdown_end = node->declare_or_get_parameter(
    plugin_name_ + ".steering_error_slowdown_end", 0.5);
  params_.max_speed = node->declare_or_get_parameter(
    plugin_name_ + ".max_speed", 0.5);
  params_.base_max_speed = params_.max_speed;
  params_.min_speed = node->declare_or_get_parameter(
    plugin_name_ + ".min_speed", 0.1);
  params_.max_accel = node->declare_or_get_parameter(
    plugin_name_ + ".max_accel", 1.0);
  params_.max_decel = node->declare_or_get_parameter(
    plugin_name_ + ".max_decel", 1.5);
  params_.planned_decel = node->declare_or_get_parameter(
    plugin_name_ + ".planned_decel", 1.0);
  params_.max_total_accel = node->declare_or_get_parameter(
    plugin_name_ + ".max_total_accel", 1.5);
  params_.max_steering_angle = node->declare_or_get_parameter(
    plugin_name_ + ".max_steering_angle", 0.9);
  params_.max_angle_rate = node->declare_or_get_parameter(
    plugin_name_ + ".max_angle_rate", 0.5);
  params_.max_steering_lead = node->declare_or_get_parameter(
    plugin_name_ + ".max_steering_lead", 0.2);
  params_.period = node->declare_or_get_parameter(
    plugin_name_ + ".period", 0.05);
  params_.max_cross_track_error = node->declare_or_get_parameter(
    plugin_name_ + ".max_cross_track_error", 0.5);
  params_.max_dist_past_end = node->declare_or_get_parameter(
    plugin_name_ + ".max_dist_past_end", 0.25);
  params_.lookahead_time = node->declare_or_get_parameter(
    plugin_name_ + ".lookahead_time", 1.0);
  params_.wheelbase = node->declare_or_get_parameter(
    plugin_name_ + ".wheelbase", 1.1);
  params_.base_frame = node->declare_or_get_parameter(
    plugin_name_ + ".base_frame", std::string("base_link"));
  params_.left_steering_frame = node->declare_or_get_parameter(
    plugin_name_ + ".left_steering_frame", std::string("front_left_steering_link"));
  params_.right_steering_frame = node->declare_or_get_parameter(
    plugin_name_ + ".right_steering_frame", std::string("front_right_steering_link"));
}

rcl_interfaces::msg::SetParametersResult ParameterHandler::validateParameterUpdatesCallback(
  const std::vector<rclcpp::Parameter> & parameters)
{
  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  for (const auto & parameter : parameters) {
    const auto & param_type = parameter.get_type();
    const auto & param_name = parameter.get_name();
    if (param_name.find(plugin_name_ + ".") != 0) {
      continue;
    }
    if (param_type == ParameterType::PARAMETER_DOUBLE) {
      const double value = parameter.as_double();
      const bool must_be_positive =
        param_name == plugin_name_ + ".wheelbase" || param_name == plugin_name_ + ".period" ||
        param_name == plugin_name_ + ".max_decel" ||
        param_name == plugin_name_ + ".planned_decel" ||
        param_name == plugin_name_ + ".max_lateral_accel" ||
        param_name == plugin_name_ + ".max_cross_track_error";
      if (!std::isfinite(value) || value < 0.0) {
        result.reason = param_name + " must be finite and >= 0";
      } else if (value == 0.0 && must_be_positive) {
        result.reason = param_name + " must be > 0";
      } else if (value >= M_PI_2 && param_name == plugin_name_ + ".max_steering_angle") {
        result.reason = param_name + " must be less than pi/2";
      }
    } else if (param_type == ParameterType::PARAMETER_STRING) {
      if (parameter.as_string().empty()) {
        result.reason = param_name + " must not be empty";
      }
    }
    if (!result.reason.empty()) {
      RCLCPP_WARN(logger_, "Rejecting parameter update: %s", result.reason.c_str());
      result.successful = false;
      break;
    }
  }
  return result;
}

void ParameterHandler::updateParametersCallback(
  const std::vector<rclcpp::Parameter> & parameters)
{
  std::lock_guard<std::mutex> lock_reinit(mutex_);

  for (const auto & parameter : parameters) {
    const auto & param_type = parameter.get_type();
    const auto & param_name = parameter.get_name();
    if (param_name.find(plugin_name_ + ".") != 0) {
      continue;
    }
    if (param_type == ParameterType::PARAMETER_DOUBLE) {
      if (param_name == plugin_name_ + ".crosstrack_gain") {
        params_.crosstrack_gain = parameter.as_double();
      } else if (param_name == plugin_name_ + ".softening_constant") {
        params_.softening_constant = parameter.as_double();
      } else if (param_name == plugin_name_ + ".heading_gain") {
        params_.heading_gain = parameter.as_double();
      } else if (param_name == plugin_name_ + ".crosstrack_gain_reverse") {
        params_.crosstrack_gain_reverse = parameter.as_double();
      } else if (param_name == plugin_name_ + ".heading_gain_reverse") {
        params_.heading_gain_reverse = parameter.as_double();
      } else if (param_name == plugin_name_ + ".curvature_gain_reverse") {
        params_.curvature_gain_reverse = parameter.as_double();
      } else if (param_name == plugin_name_ + ".curvature_preview_time") {
        params_.curvature_preview_time = parameter.as_double();
      } else if (param_name == plugin_name_ + ".curvature_window") {
        params_.curvature_window = parameter.as_double();
      } else if (param_name == plugin_name_ + ".max_lateral_accel") {
        params_.max_lateral_accel = parameter.as_double();
      } else if (param_name == plugin_name_ + ".steering_error_slowdown_start") {
        params_.steering_error_slowdown_start = parameter.as_double();
      } else if (param_name == plugin_name_ + ".steering_error_slowdown_end") {
        params_.steering_error_slowdown_end = parameter.as_double();
      } else if (param_name == plugin_name_ + ".max_speed") {
        params_.max_speed = parameter.as_double();
        params_.base_max_speed = params_.max_speed;
      } else if (param_name == plugin_name_ + ".min_speed") {
        params_.min_speed = parameter.as_double();
      } else if (param_name == plugin_name_ + ".max_accel") {
        params_.max_accel = parameter.as_double();
      } else if (param_name == plugin_name_ + ".max_total_accel") {
        params_.max_total_accel = parameter.as_double();
      } else if (param_name == plugin_name_ + ".planned_decel") {
        params_.planned_decel = parameter.as_double();
      } else if (param_name == plugin_name_ + ".max_decel") {
        params_.max_decel = parameter.as_double();
      } else if (param_name == plugin_name_ + ".max_steering_angle") {
        params_.max_steering_angle = parameter.as_double();
      } else if (param_name == plugin_name_ + ".max_angle_rate") {
        params_.max_angle_rate = parameter.as_double();
      } else if (param_name == plugin_name_ + ".max_steering_lead") {
        params_.max_steering_lead = parameter.as_double();
      } else if (param_name == plugin_name_ + ".period") {
        params_.period = parameter.as_double();
      } else if (param_name == plugin_name_ + ".max_cross_track_error") {
        params_.max_cross_track_error = parameter.as_double();
      } else if (param_name == plugin_name_ + ".max_dist_past_end") {
        params_.max_dist_past_end = parameter.as_double();
      } else if (param_name == plugin_name_ + ".lookahead_time") {
        params_.lookahead_time = parameter.as_double();
      } else if (param_name == plugin_name_ + ".wheelbase") {
        params_.wheelbase = parameter.as_double();
      }
    } else if (param_type == ParameterType::PARAMETER_BOOL) {
      if (param_name == plugin_name_ + ".use_curvature_speed_scaling") {
        params_.use_curvature_speed_scaling = parameter.as_bool();
      }
    } else if (param_type == ParameterType::PARAMETER_STRING) {
      if (param_name == plugin_name_ + ".base_frame") {
        params_.base_frame = parameter.as_string();
      } else if (param_name == plugin_name_ + ".left_steering_frame") {
        params_.left_steering_frame = parameter.as_string();
      } else if (param_name == plugin_name_ + ".right_steering_frame") {
        params_.right_steering_frame = parameter.as_string();
      }
    }
  }
}

}  // namespace nav2_stanley_controller
