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

// Determine the prevous command to use as a reference
Command startingCommand(
  const std::optional<SentCommand> & last_sent, const rclcpp::Time & stamp,
  const VehicleState & state, const Parameters & params);

// Applies the Stanley control law to compute the desired steering angle
float computeSteeringAngle(
  const Pose & pose, const Velocity & vel, const Nearest & nearest, float curvature,
  bool going_forward, const Parameters & params);

// Applies constraints to the steering angle
float applySteeringAngleConstraints(
  float desired_steering_angle, float last_command, const Parameters & params);

// Slow down when approaching the goal
float applyGoalSlowdown(
  float remaining, float speed_limit, bool going_forward, const Parameters & params);

// Applies a collection of speed constraints
float applySpeedConstraints(
  float speed_limit, float remaining, float last_speed, bool going_forward,
  const Parameters & params);

// Limit the speed as function of the steering error
float steeringErrorSpeedLimit(float steering_error, const Parameters & params);

// Lower the speeds of a profile so that each is reached by braking in time
void planBraking(
  SpeedProfile & profile, const std::vector<float> & curvatures, const Parameters & params);

// Path curvature where the vehicle will be by the time the wheels respond
float previewCurvature(
  const Path & path, const Nearest & nearest, float speed, const Parameters & params);

// Compute the steering angle error
float steeringError(float desired_angle, float measured_angle, const Parameters & params);

// Limit the steering angle
float limitSteering(
  float desired_angle, float measured_angle, float last_angle, const Parameters & params);

// Compute the next state of the vehicle
std::optional<VehicleState> computeNextState(
  const VehicleState & state, const Command & last, const Path & path,
  const SpeedProfile & path_profile, bool going_forward, const Parameters & params,
  float speed_cap);

// Roll the commands forward over a lookahead_time
std::optional<Trajectory> rollout(
  VehicleState state, Command last, const Path & path, const SpeedProfile & path_profile,
  bool going_forward, const Parameters & params,
  const SpeedProfile & trajectory_profile);

// The speeds profile for a trajectory
SpeedProfile trajectorySpeedProfile(const Trajectory & trajectory, const Parameters & params);

// The trajectory to execute
std::optional<Trajectory> planTrajectory(
  const VehicleState & state, const Command & last, const Path & path, bool going_forward,
  const Parameters & params, const ObstacleMap & obstacles);

// Index of the first state in collision
std::optional<std::size_t> findCollision(
  const Trajectory & trajectory, CollisionChecker & checker,
  const std::vector<geometry_msgs::msg::Point> & footprint);

}  // namespace nav2_stanley_controller

#endif  // NAV2_STANLEY_CONTROLLER__STANLEY_CONTROLLER_HPP_
