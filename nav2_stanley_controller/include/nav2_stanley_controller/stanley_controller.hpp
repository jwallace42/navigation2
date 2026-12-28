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

#ifndef NAV2_STANLEY_CONTROLLER__STANLEY_CONTROLLER_HPP_
#define NAV2_STANLEY_CONTROLLER__STANLEY_CONTROLLER_HPP_

#include <cstddef>
#include <optional>
#include <vector>

#include "nav2_costmap_2d/footprint_collision_checker.hpp"
#include "nav2_stanley_controller/parameter_handler.hpp"
#include "nav2_stanley_controller/types.hpp"

namespace nav2_stanley_controller
{

using CollisionChecker =
  nav2_costmap_2d::FootprintCollisionChecker<nav2_costmap_2d::Costmap2D *>;

// Where to ramp from: the last command sent, or what the vehicle is doing after a pause
Command startingCommand(
  const std::optional<SentCommand> & last_sent, const rclcpp::Time & stamp,
  const VehicleState & state, const Parameters & params);

// The Stanley law, without any limits
float computeSteeringAngle(
  const Pose & pose, const Velocity & vel, const Nearest & nearest, float curvature,
  bool going_forward, const Parameters & params);

float applySteeringAngleConstraints(
  float desired_steering_angle, float last_command, const Parameters & params);

// Slow down for the end of the path, within min_speed and max_speed, negative in reverse
float applyGoalSlowdown(
  float remaining, float speed_limit, bool going_forward, const Parameters & params);

// The speed to command: within the limit, slowing for the end of the path, ramped from the last
float applySpeedConstraints(
  float speed_limit, float remaining, float last_speed, bool going_forward,
  const Parameters & params);

// The highest speed to drive with the wheels this far from where they should be
float steeringErrorSpeedLimit(float steering_error, const Parameters & params);

// Lower the speeds of a profile so that each is reached by braking in time
void planBraking(
  SpeedProfile & profile, const std::vector<float> & curvatures, const Parameters & params);

// Path curvature where the vehicle will be by the time the wheels respond
float previewCurvature(
  const Path & path, const Nearest & nearest, float speed, const Parameters & params);

// The angle to command, held to what the wheels can do, and how far off they are now
Steering limitSteering(
  float desired_angle, float measured_angle, float last_angle, const Parameters & params);

// The command for one control period, empty if past the end of the path by max_dist_past_end
std::optional<VelocityCommand> computeCommand(
  const VehicleState & state, const Command & last, const Path & path,
  const SpeedProfile & path_profile, bool going_forward, const Parameters & params,
  std::optional<float> speed_cap = std::nullopt);

// Roll the commands forward over lookahead_time, empty if there is no first command
std::optional<Trajectory> computeTrajectory(
  VehicleState state, Command last, const Path & path, const SpeedProfile & path_profile,
  bool going_forward, const Parameters & params, const std::optional<SpeedProfile> & prediction_profile);

// The speeds a trajectory shows are needed, early enough to brake for them
SpeedProfile computeSpeedProfile(const Trajectory & trajectory, const Parameters & params);

// The trajectory to drive, with the slowdown planned ahead if that is enabled
std::optional<Trajectory> predict(
  const VehicleState & state, const Command & last, const Path & path, bool going_forward,
  const Parameters & params);

// Index of the first pose at which the robot would collide, or empty
std::optional<std::size_t> findCollision(
  const std::vector<Pose> & poses, CollisionChecker & checker,
  const std::vector<geometry_msgs::msg::Point> & footprint);

}  // namespace nav2_stanley_controller

#endif  // NAV2_STANLEY_CONTROLLER__STANLEY_CONTROLLER_HPP_
