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

#include "angles/angles.h"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_stanley_controller/stanley_controller.hpp"
#include "nav2_stanley_controller/utils.hpp"

namespace nav2_stanley_controller
{

Command startingCommand(
  const std::optional<SentCommand> & last_sent, const rclcpp::Time & stamp,
  const VehicleState & state, const Parameters & params)
{
  const bool recent = last_sent &&
    std::abs((stamp - last_sent->stamp).seconds()) < 4.0 * params.period;
  return recent ? last_sent->command : Command{state.steering_angle, state.velocity.vx};
}

float computeSteeringAngle(
  const Pose & pose, const Velocity & vel,
  const Nearest & nearest, float curvature, bool going_forward,
  const Parameters & params)
{
  // the rear axle does not steer, so reversing needs its own gains
  const double crosstrack_gain =
    going_forward ? params.crosstrack_gain : params.crosstrack_gain_reverse;
  const double heading_gain = going_forward ? params.heading_gain : params.heading_gain_reverse;

  const double heading_term =
    heading_gain * angles::shortest_angular_distance(pose.yaw, nearest.yaw);
  const double cross_track_term =
    std::atan2(crosstrack_gain * nearest.cross_track, params.softening_constant + std::abs(vel.vx));
  // Going forward the front axle moves along the steered wheels, so on a curve the heading error
  // already is the steering angle needed. Backwards the rear axle moves along the body, the
  // heading error settles at zero, and the angle that holds the curve has to be added.
  const double feedforward_term = going_forward ?
    0.0 :
    params.curvature_gain_reverse * std::atan(params.wheelbase * curvature);
  const double steering_angle = heading_term + cross_track_term + feedforward_term;
  return going_forward ? steering_angle : -steering_angle;
}

float applySteeringAngleConstraints(
  float desired_steering_angle,
  float last_command, const Parameters & params)
{
  desired_steering_angle =
    std::clamp(desired_steering_angle, static_cast<float>(-params.max_steering_angle),
      static_cast<float>(params.max_steering_angle));
  const float max_change = params.max_angle_rate * params.period;
  desired_steering_angle = last_command +
    std::clamp(desired_steering_angle - last_command, -max_change, max_change);
  return desired_steering_angle;
}

float applyGoalSlowdown(
  float remaining, float speed_limit, bool going_forward, const Parameters & params)
{
  // slow down to stop at the end of the path
  const double slowdown_speed = std::sqrt(2.0 * params.planned_decel * remaining);
  const double target = std::min(slowdown_speed, static_cast<double>(speed_limit));
  // todo: swap all the parameters to floats
  float vx = static_cast<float>(
    std::min(params.max_speed, std::max(params.min_speed, target)));
  return going_forward ? vx : -vx;
}

float applySpeedConstraints(
  float speed_limit, float remaining, float last_speed, bool going_forward,
  const Parameters & params)
{
  const float desired_speed = applyGoalSlowdown(remaining, speed_limit, going_forward, params);
  const float min_speed = params.min_speed;
  // after a change of direction the vehicle starts over from a stop
  const float last = last_speed * desired_speed > 0.0f ? std::abs(last_speed) : 0.0f;
  const float max_rise = params.max_accel * params.period;
  const float max_fall = params.max_decel * params.period;
  // never slower than min_speed on account of the ramp
  const float speed = std::clamp(
    std::abs(desired_speed), std::max(last - max_fall, 0.0f),
    std::max(last + max_rise, min_speed));
  return std::copysign(speed, desired_speed);
}

float steeringErrorSpeedLimit(float steering_error, const Parameters & params)
{
  const float start = params.steering_error_slowdown_start;
  const float range = std::max(
    static_cast<float>(params.steering_error_slowdown_end) - start, 1e-3f);
  const float slowdown = std::clamp((steering_error - start) / range, 0.0f, 1.0f);
  return params.max_speed - slowdown * (params.max_speed - params.min_speed);
}

void planBraking(
  SpeedProfile & profile, const std::vector<float> & curvatures, const Parameters & params)
{
  const float max_total = params.max_total_accel;
  for (std::size_t i = profile.speeds.size(); i-- > 1; ) {
    const float speed = profile.speeds[i];
    float decel = params.planned_decel;
    if (max_total > 0.0f) {
      // cornering and braking share the grip, so braking gets what the turn leaves over
      const float lateral = speed * speed * curvatures[i];
      const float left_over = std::sqrt(std::max(max_total * max_total - lateral * lateral, 0.0f));
      decel = std::min(decel, std::max(left_over, 0.3f));
    }
    const float ds = profile.distances[i] - profile.distances[i - 1];
    profile.speeds[i - 1] = std::min(
      profile.speeds[i - 1], std::sqrt(speed * speed + 2.0f * decel * ds));
  }
}

float previewCurvature(
  const Path & path, const Nearest & nearest, float speed, const Parameters & params)
{
  // read ahead by the distance covered while the wheels respond, so they start turning in time
  const float path_length = nearest.along + nearest.remaining;
  const float preview = std::abs(speed) * static_cast<float>(params.curvature_preview_time);
  return pathCurvature(
    path, std::min(nearest.along + preview, path_length), path_length, params.curvature_window);
}

float steeringError(float desired_angle, float measured_angle, const Parameters & params)
{
  // Measured before the rate limit, which would hide the error, and within the angle the wheels
  // can reach, so that it can close.
  const float max_angle = params.max_steering_angle;
  return std::abs(std::clamp(desired_angle, -max_angle, max_angle) - measured_angle);
}

float limitSteering(
  float desired_angle, float measured_angle, float last_angle, const Parameters & params)
{
  const float limited = applySteeringAngleConstraints(desired_angle, last_angle, params);
  // but never far ahead of the wheels, in case they are slow or stuck
  const float max_lead = params.max_steering_lead;
  return std::clamp(limited, measured_angle - max_lead, measured_angle + max_lead);
}

std::optional<VehicleState> computeNextState(
  const VehicleState & state, const Command & last, const Path & cur_path,
  const SpeedProfile & path_profile, bool going_forward, const Parameters & params,
  float speed_cap)
{
  const Pose & cur_pose = state.pose;
  const Velocity & vel = state.velocity;

  // We are making some assumptions here
  // 1. back axle has base link on it.
  // 2. front axle has the steering angle

  Pose ref;
  if (going_forward) {
    ref.x = static_cast<float>(cur_pose.x + std::cos(cur_pose.yaw) * params.wheelbase);
    ref.y = static_cast<float>(cur_pose.y + std::sin(cur_pose.yaw) * params.wheelbase);
    ref.yaw = cur_pose.yaw;
  } else {
    ref = cur_pose;
    // swap the direction of the angle
    ref.yaw = angles::normalize_angle(ref.yaw + M_PIf);
  }

  Nearest nearest = nearestOnPath(ref, cur_path, going_forward);

  // only the reverse feedforward uses the curvature
  const float curvature = going_forward ?
    0.0f : previewCurvature(cur_path, nearest, vel.vx, params);
  const float desired_angle =
    computeSteeringAngle(ref, vel, nearest, curvature, going_forward, params);

  VehicleState next = state;
  next.steering_error = steeringError(desired_angle, state.steering_angle, params);
  next.steering_angle = limitSteering(
    desired_angle, state.steering_angle, last.steering_angle, params);

  const float speed_limit =
    std::min(speedAt(path_profile, nearest.along, params.max_speed), speed_cap);

  nearest = nearestOnPath(cur_pose, cur_path, going_forward);
  if (nearest.distance_past_end > params.max_dist_past_end) {
    return std::nullopt;
  }

  Velocity & cmd = next.velocity;
  cmd = Velocity{};
  cmd.vx = applySpeedConstraints(
    speed_limit, nearest.remaining, last.speed, going_forward, params);
  cmd.vw = static_cast<float>(cmd.vx * std::tan(next.steering_angle) / params.wheelbase);

  const float dt = params.period;
  Pose & pose = next.pose;
  pose.x += (cmd.vx * std::cos(pose.yaw) - cmd.vy * std::sin(pose.yaw)) * dt;
  pose.y += (cmd.vx * std::sin(pose.yaw) + cmd.vy * std::cos(pose.yaw)) * dt;
  pose.yaw = angles::normalize_angle(pose.yaw + cmd.vw * dt);
  return next;
}

std::optional<Trajectory> rollout(
  VehicleState state, Command last, const Path & path, const SpeedProfile & path_profile,
  bool going_forward, const Parameters & params, const SpeedProfile & trajectory_profile)
{
  const float dt = params.period;
  float distance = 0.0f;
  const int steps = std::max(1L, std::lround(params.lookahead_time / dt));

  Trajectory trajectory;
  trajectory.reserve(steps + 1);
  trajectory.push_back(state);

  for (int i = 0; i < steps; i++) {
    const float t_speed_cap = speedAt(trajectory_profile, distance, params.max_speed);
    const auto next = computeNextState(
      state, last, path, path_profile, going_forward, params, t_speed_cap);
    if (!next) {
      return std::nullopt;
    }
    state = *next;
    last = {state.steering_angle, state.velocity.vx};
    distance += std::abs(state.velocity.vx) * dt;

    trajectory.push_back(state);

    // nothing to predict beyond the end of the path
    if (nearestOnPath(state.pose, path, going_forward).remaining <= 0.0f) {
      break;
    }
  }
  return trajectory;
}

SpeedProfile trajectorySpeedProfile(const Trajectory & trajectory, const Parameters & params)
{
  const float dt = params.period;
  float distance = 0.0f;
  SpeedProfile profile;
  std::vector<float> curvatures;
  // the first state is the present one, the steps predicted follow it
  for (std::size_t i = 1; i < trajectory.size(); i++) {
    // what this step calls for: the steering error, and the lateral acceleration of its turn
    const float curvature = std::abs(std::tan(trajectory[i].steering_angle)) /
      static_cast<float>(params.wheelbase);
    float limit = steeringErrorSpeedLimit(trajectory[i].steering_error, params);
    if (curvature > 0.0f) {
      limit = std::min(
        limit, std::sqrt(static_cast<float>(params.max_lateral_accel) / curvature));
    }
    profile.distances.push_back(distance);
    profile.speeds.push_back(std::max(limit, static_cast<float>(params.min_speed)));
    curvatures.push_back(curvature);
    distance += std::abs(trajectory[i].velocity.vx) * dt;
  }
  planBraking(profile, curvatures, params);
  return profile;
}

std::optional<Trajectory> planTrajectory(
  const VehicleState & state, const Command & last, const Path & path, bool going_forward,
  const Parameters & params, const ObstacleMap & obstacles)
{
  const SpeedProfile path_profile = pathSpeedProfile(path, going_forward, params, obstacles);

  const SpeedProfile unlimited;
  const auto initial_rollout = rollout(
    state, last, path, path_profile, going_forward, params, unlimited);
  if (!initial_rollout) {
    return std::nullopt;
  }
  const SpeedProfile trajectory_profile = trajectorySpeedProfile(*initial_rollout, params);
  return rollout(state, last, path, path_profile, going_forward, params,
      trajectory_profile);
}

std::optional<std::size_t> findCollision(
  const Trajectory & trajectory, CollisionChecker & checker,
  const std::vector<geometry_msgs::msg::Point> & footprint)
{
  for (std::size_t i = 0; i < trajectory.size(); i++) {
    const auto & pose = trajectory[i].pose;
    const double cost = checker.footprintCostAtPose(
        pose.x, pose.y, pose.yaw, footprint);
    if (cost >= static_cast<double>(nav2_costmap_2d::LETHAL_OBSTACLE)) {
      return i;
    }
  }

  return std::nullopt;
}

}  // namespace nav2_stanley_controller
