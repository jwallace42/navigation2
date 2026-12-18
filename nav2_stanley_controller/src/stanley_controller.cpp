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

#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <algorithm>

#include "nav2_core/controller_exceptions.hpp"
#include "nav2_stanley_controller/stanley_controller.hpp"
#include "nav2_stanley_controller/types.hpp"
#include "nav2_util/path_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/utils.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "angles/angles.h"
#include "nav2_costmap_2d/cost_values.hpp"

namespace nav2_stanley_controller
{

Nearest nearestOnPath(const Pose & pose, const Path & path)
{
  // todo: how do we handle a path with one pose??
  // - there are a couple of options
  // 1) don't pass a path of 1 point
  // 2) use the goal orientation
  // 3) fail
  // todo: we probably want to make sure the transformed path is finite?

  Nearest nearest;

  float best = std::numeric_limits<float>::max();
  float length = 0.0f;
  float best_along = 0.0f;
  for (std::size_t i = 0; i + 1 < path.size(); i++) {
    const float sx = path[i + 1].x - path[i].x;
    const float sy = path[i + 1].y - path[i].y;
    const float len_sq = sx * sx + sy * sy;
    if (len_sq <= 0.0) {
      continue;
    }

    // project pose onto path segment
    float t = ((pose.x - path[i].x) * sx + (pose.y - path[i].y) * sy) / len_sq;
    t = std::clamp(t, 0.0f, 1.0f);

    // compute the distance from the pose to the closest path point
    const float dx = path[i].x + t * sx - pose.x;
    const float dy = path[i].y + t * sy - pose.y;
    float distance = std::hypot(dx, dy);

    // note: interpolate angles along the line segment too?
    // probably want to parameterize how we handle yaw in the path pose

    if (distance < best) {
      best = distance;
      nearest.yaw = std::atan2(sy, sx);
      nearest.cross_track = std::copysign(distance, sx * dy - sy * dx);
      best_along = length + t * std::sqrt(len_sq);
    }
    length += std::sqrt(len_sq);
  }

  nearest.remaining = length - best_along;

  // reference point is before or after the path
  const bool before_start = best_along <= 0.0f;
  const bool past_end = best_along >= length;
  if (length > 0.0f && (before_start || past_end)) {
    // cross product of ref vector (unit) by the ref - pos vector
    const Pose & ref = before_start ? path.front() : path.back();

    // vector of the reference point
    float ux = std::cos(nearest.yaw);
    float uy = std::sin(nearest.yaw);

    nearest.cross_track =
      ux * (ref.y - pose.y) - uy * (ref.x - pose.x);
    if (past_end) {
      nearest.distance_past_end = ux * (pose.x - ref.x) + uy * (pose.y - ref.y);
    }
  }
  return nearest;
}

bool determineTravelDirection(const Path cur_path)
{
  // todo: this only works if the path has yaw associated with it

  // dot product to determine direction 
  float sx = cur_path[1].x - cur_path[0].x;
  float sy = cur_path[1].y - cur_path[0].y;

  float d = sx * std::cos(cur_path[0].yaw) + sy * std::sin(cur_path[0].yaw);
  return d >= 0.0f;
}

// ai generated: I am not sure how we are going to get the steering angle for different vechicles...
// Should probably be a interface func

// Angle of the imaginary wheel at the center of an Ackermann front axle,
// from cot(center) = (cot(left) + cot(right)) / 2
double centerSteeringAngle(double left, double right)
{
  const double tan_left = std::tan(left);
  const double tan_right = std::tan(right);
  // Near straight the wheels can read zero or opposite signs from noise
  if (tan_left * tan_right <= 0.0) {
    return 0.5 * (left + right);
  }
  return std::atan(2.0 * tan_left * tan_right / (tan_left + tan_right));
}

void StanleyController::configure(
  const nav2::LifecycleNode::WeakPtr & parent,
  std::string name, nav2::TransformManager::SharedPtr transform_manager,
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros)
{
  auto node = parent.lock();
  if (!node) {
    throw nav2_core::ControllerException("Unable to lock node!");
  }
  transform_manager_ = transform_manager;
  logger_ = node->get_logger();
  param_handler_ = std::make_unique<ParameterHandler>(node, name, logger_);
  params_ = param_handler_->getParams();
  trajectory_pub_ = node->create_publisher<nav_msgs::msg::Path>("predicted_trajectory");
  footprints_pub_ =
    node->create_publisher<visualization_msgs::msg::Marker>("predicted_footprints");
  collision_pub_ =
    node->create_publisher<visualization_msgs::msg::Marker>("predicted_collision");
  costmap_ros_ = costmap_ros;
  footprint_collision_checker_ = std::make_unique<
    nav2_costmap_2d::FootprintCollisionChecker<nav2_costmap_2d::Costmap2D *>>(
    costmap_ros_->getCostmap());
}

void StanleyController::cleanup()
{
  param_handler_.reset();
  params_ = nullptr;
  trajectory_pub_.reset();
  footprints_pub_.reset();
  collision_pub_.reset();
  footprint_collision_checker_.reset();
  costmap_ros_.reset();
}

void StanleyController::activate()
{
  param_handler_->activate();
  trajectory_pub_->on_activate();
  footprints_pub_->on_activate();
  collision_pub_->on_activate();
}

void StanleyController::deactivate()
{
  param_handler_->deactivate();
  trajectory_pub_->on_deactivate();
  footprints_pub_->on_deactivate();
  collision_pub_->on_deactivate();
}

void StanleyController::newPathReceived(const nav_msgs::msg::Path & /*raw_global_path*/)
{
}

geometry_msgs::msg::TwistStamped StanleyController::computeVelocityCommands(
  const geometry_msgs::msg::PoseStamped & pose,
  const geometry_msgs::msg::Twist & velocity,
  nav2_core::GoalChecker * /*goal_checker*/,
  const nav_msgs::msg::Path & path,
  const geometry_msgs::msg::PoseStamped & /*global_goal*/)
{
  std::lock_guard<std::mutex> param_lock(param_handler_->getMutex());
  
  // Note: I need to double check this... we probably shouldn't get paths of 1 :shug
  if (path.poses.size() < 2)
  {
    throw nav2_core::InvalidPath("Path size of 1 is not supported");
  }

  // note this should be moved out.... somewhere
  const auto steeringAngle = [this](const std::string & steering_frame) {
      const auto tf = transform_manager_->getLatestTransform(
        params_->base_frame, steering_frame, 0.1);
      if (!tf) {
        throw nav2_core::ControllerTFError(
          "unable to get the steering angle transform from " + steering_frame +
          " to " + params_->base_frame);
      }
      return tf2::getYaw(tf->transform.rotation);
    };

  float cur_steering_angle = centerSteeringAngle(
    steeringAngle(params_->left_steering_frame), steeringAngle(params_->right_steering_frame));

  Pose cur_pose = toPoseType(pose);
  Path cur_path = toPathType(path);
  Velocity vel = toVelocityType(velocity);
  bool going_forward = determineTravelDirection(cur_path);

  Trajectory trajectory = computeTrajectory(cur_pose, vel, cur_path, cur_steering_angle, going_forward);
  if (trajectory.stop && trajectory.stop->step == 0) {
    throw nav2_core::NoValidControl(
      trajectory.stop->reason == StopReason::EXCEEDED_CROSS_TRACK_ERROR ?
      "cross track error is above max_cross_track_error" :
      "robot is past the end of the path by more than max_dist_past_end");
  }

  const std::optional<std::size_t> collision = findCollision(trajectory.poses);

  std_msgs::msg::Header header = pose.header;
  header.frame_id = path.header.frame_id;
  trajectory_pub_->publish(fromTrajectoryType(trajectory, header));
  footprints_pub_->publish(
    toFootprintMarker(trajectory, costmap_ros_->getRobotFootprint(), header));
  collision_pub_->publish(
    toCollisionMarker(trajectory, costmap_ros_->getRobotFootprint(), header, collision));

  if (collision) {
    throw nav2_core::NoValidControl("collision predicted");
  }

  return fromVelocityType(trajectory.velocities[0]);
}

Trajectory StanleyController::computeTrajectory(
  Pose pose, Velocity vel,
  const Path & path, float steering_angle, bool going_forward)
{
  const float dt = params_->period;
  // at least one step
  const int steps = std::max(1L, std::lround(params_->lookahead_time / dt));

  Trajectory trajectory;
  trajectory.poses.reserve(steps + 1);
  trajectory.velocities.reserve(steps);
  trajectory.poses.push_back(pose);

  for (int i = 0; i < steps; i++) {
    // Compute the new velocity for the next step
    VelocityCommand cmd = computeCommand(pose, vel, path, steering_angle, going_forward);
    if (cmd.stop_reason) {
      trajectory.stop = StopReasonOnStep{*cmd.stop_reason, i};
      break;
    }
    if (cmd.vel.vx != 0.0f) {
      steering_angle = std::atan(cmd.vel.vw * params_->wheelbase / cmd.vel.vx);
    }

    vel = cmd.vel;

    pose.x += (vel.vx * std::cos(pose.yaw) - vel.vy * std::sin(pose.yaw)) * dt;
    pose.y += (vel.vx * std::sin(pose.yaw) + vel.vy * std::cos(pose.yaw)) * dt;
    pose.yaw = angles::normalize_angle(pose.yaw + vel.vw * dt);
    trajectory.poses.push_back(pose);
    trajectory.velocities.push_back(vel);

    // nothing to predict beyond the end of the path
    if (nearestOnPath(pose, path).remaining <= 0.0f) {
      break;
    }
  }
  return trajectory;
}

std::optional<std::size_t> StanleyController::findCollision(const std::vector<Pose> & poses)
{
  for (std::size_t i = 0; i < poses.size(); i++) {
    const auto & pose = poses[i];
    const double cost = footprint_collision_checker_->footprintCostAtPose(
        pose.x, pose.y, pose.yaw, costmap_ros_->getRobotFootprint());
    if (cost >= static_cast<double>(nav2_costmap_2d::LETHAL_OBSTACLE)) {
      return i;
    }
  }

  return std::nullopt;
}

float StanleyController::computeSteeringAngle(
  const Pose & pose, const Velocity & vel,
  const Nearest & nearest, bool going_forward)
{
  // the rear axle does not steer, so reversing needs its own gains
  const double crosstrack_gain = going_forward ? params_->crosstrack_gain : params_->crosstrack_gain_reverse;
  const double heading_gain = going_forward ? params_->heading_gain : params_->heading_gain_reverse;

  const double heading_term =
    heading_gain * angles::shortest_angular_distance(pose.yaw, nearest.yaw);
  const double cross_track_term =
    std::atan2(crosstrack_gain * nearest.cross_track, params_->softening_constant + std::abs(vel.vx));
  const double steering_angle = heading_term + cross_track_term;
  return going_forward ? steering_angle : -steering_angle;
}

float StanleyController::applySteeringAngleConstraints(
  float desired_steering_angle,
  float cur_steering_angle)
{
  desired_steering_angle =
    std::clamp(desired_steering_angle, static_cast<float>(-params_->max_steering_angle),
      static_cast<float>(params_->max_steering_angle));
  const float max_change = params_->max_angle_rate * params_->period;
  desired_steering_angle = cur_steering_angle +
    std::clamp(desired_steering_angle - cur_steering_angle, -max_change, max_change);
  return desired_steering_angle;
}

float StanleyController::computeForwardVelocity(float remaining, bool going_forward)
{
  // slow down to stop at the end of the path
  const double slowdown_speed = std::sqrt(2.0 * params_->max_decel * remaining);
  // max_speed wins if it is set below min_speed
  // todo: swap all the parameters to floats
  float vx = static_cast<float>(
    std::min(params_->max_speed, std::max(params_->min_speed, slowdown_speed)));
  return going_forward ? vx : -vx;
}

VelocityCommand StanleyController::computeCommand(
  const Pose & cur_pose, const Velocity & vel,
  const Path & cur_path, float cur_steering_angle, bool going_forward)
{
  // We are making some assumptions here
  // 1. back axle has base link on it.
  // 2. front axle has the steering angle

  Pose ref;
  if (going_forward)
  {
    ref.x = static_cast<float>(cur_pose.x + std::cos(cur_pose.yaw) * params_->wheelbase);
    ref.y = static_cast<float>(cur_pose.y + std::sin(cur_pose.yaw) * params_->wheelbase);
    ref.yaw = cur_pose.yaw;
  } else 
  {
    ref = cur_pose;
    // swap the direction of the angle
    ref.yaw = angles::normalize_angle(ref.yaw + M_PIf);
  }

  Nearest nearest = nearestOnPath(ref, cur_path);
  // hack for now, ussally this is done in a bt node
  if (std::abs(nearest.cross_track) > params_->max_cross_track_error) {
    return VelocityCommand::failure(StopReason::EXCEEDED_CROSS_TRACK_ERROR);
  }

  float desired_steering_angle = computeSteeringAngle(ref, vel, nearest, going_forward);
  desired_steering_angle = applySteeringAngleConstraints(desired_steering_angle,
      cur_steering_angle);

  Velocity cmd;
  nearest = nearestOnPath(cur_pose, cur_path);
  if (nearest.distance_past_end > params_->max_dist_past_end) {
    return VelocityCommand::failure(StopReason::PAST_PATH_END);
  }

  cmd.vx = computeForwardVelocity(nearest.remaining, going_forward);
  cmd.vw = static_cast<float>(cmd.vx * std::tan(desired_steering_angle) / params_->wheelbase);
  return VelocityCommand::success(cmd);
}

void StanleyController::setSpeedLimit(
  const double & /*speed_limit*/, const bool & /*percentage*/)
{
  // todo: implement
}

}  // namespace nav2_stanley_controller

PLUGINLIB_EXPORT_CLASS(nav2_stanley_controller::StanleyController, nav2_core::Controller)
