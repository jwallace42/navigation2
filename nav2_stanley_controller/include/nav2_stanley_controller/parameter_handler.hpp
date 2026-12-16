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
#include "nav2_util/parameter_handler.hpp"

namespace nav2_stanley_controller
{

struct Parameters
{
  double k;            // cross track gain, 1/s
  double k_soft;       // m/s, keeps the correction gentle at low speed
  double k_heading;    // heading error gain
  double max_speed;    // m/s
  double min_speed;    // m/s, floor for the slowdown on approach to the goal
  double max_accel;    // m/s^2, how fast the controller lets the speed command rise
  double max_decel;    // m/s^2, how fast it lets it fall
  double max_steering_angle;    // rad
  double max_angle_rate;    // rad/s, how fast the controller lets the steering angle move
  double period;    // s between runs, so how far the angle may move per run
  double max_cross_track_error;    // m, from the front axle to the path, before failing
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
