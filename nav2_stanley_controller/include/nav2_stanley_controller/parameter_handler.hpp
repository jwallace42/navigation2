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

#ifndef NAV2_STANLEY_CONTROLLER__PARAMETER_HANDLER_HPP_
#define NAV2_STANLEY_CONTROLLER__PARAMETER_HANDLER_HPP_

#include <string>
#include <vector>

#include "nav2_ros_common/lifecycle_node.hpp"
#include "nav2_stanley_controller/types.hpp"
#include "nav2_util/parameter_handler.hpp"

namespace nav2_stanley_controller
{

struct Parameters
{
  double crosstrack_gain;            // cross track gain, 1/s
  double softening_constant;       // m/s, keeps the correction gentle at low speed
  double heading_gain;    // heading error gain
  double crosstrack_gain_reverse;    // cross track gain when driving backwards, 1/s
  double heading_gain_reverse;    // heading error gain when driving backwards
  double curvature_gain_reverse;    // weight of the curvature feedforward when reversing
  double curvature_preview_time;    // s, how far ahead the feedforward reads the curvature
  double curvature_window;    // m of path over which the curvature is measured
  bool use_curvature_speed_scaling;    // slow down for the curves ahead
  double max_lateral_accel;    // m/s^2, limits the speed in curves
  SpeedProfile obstacle_table;     // speed allowed by distance from the center, empty is off
  double steering_error_slowdown_start;    // rad of steering error where slowing down begins
  double steering_error_slowdown_end;    // rad of steering error where min_speed is reached
  double max_speed;    // m/s
  double base_max_speed;    // m/s, max_speed when there is no speed limit
  double min_speed;    // m/s, floor for the slowdown on approach to the goal
  double max_accel;    // m/s^2, how fast the controller lets the speed command rise
  double max_decel;    // m/s^2, how fast it lets it fall
  double max_total_accel;    // m/s^2, braking and cornering together, 0 is no limit
  double planned_decel;    // m/s^2, the braking assumed when slowing down ahead of time
  double max_steering_angle;    // rad
  double max_angle_rate;    // rad/s, how fast the controller lets the steering angle move
  double max_steering_lead;    // rad, how far the command may run ahead of the wheels
  double period;    // s between runs, so how far the angle may move per run
  double max_cross_track_error;    // m, from the front axle to the path, before failing
  double max_dist_past_end;    // m, how far the robot may overshoot the path before failing
  double lookahead_time;    // s, how far ahead to simulate the trajectory
  double wheelbase;    // rear axle to front axle, m
  std::string base_frame;
  std::string left_steering_frame;
  std::string right_steering_frame;
};

/**
 * @class nav2_stanley_controller::ParameterHandler
 * @brief Handles parameters and dynamic parameters for StanleyController
 */
class ParameterHandler : public nav2_util::ParameterHandler<Parameters>
{
public:
  /**
   * @brief Constructor, declares the parameters and reads their initial values
   */
  ParameterHandler(
    const nav2::LifecycleNode::SharedPtr & node,
    const std::string & plugin_name,
    const rclcpp::Logger & logger);

protected:
  /**
   * @brief Reject parameter updates with invalid values
   * @param parameters List of parameters that are being updated.
   * @return Whether the update is accepted.
   */
  rcl_interfaces::msg::SetParametersResult validateParameterUpdatesCallback(
    const std::vector<rclcpp::Parameter> & parameters) override;

  /**
   * @brief Apply parameter updates after validation
   * @param parameters List of parameters that have been updated.
   */
  void updateParametersCallback(const std::vector<rclcpp::Parameter> & parameters) override;

  std::string plugin_name_;
};

}  // namespace nav2_stanley_controller

#endif  // NAV2_STANLEY_CONTROLLER__PARAMETER_HANDLER_HPP_
