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
#include "nav2_util/path_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/utils.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "angles/angles.h"

  // const float max_steering_angle = 15.0f * M_PIf / 180.0f;
  // const float min_steering_angle = -max_steering_angle;
  // const float crosstrack_gain = 1.0f;
  // const float align_heading_gain = 1.0f;
  // const float wheelbase = 1.0f;
  // const double search_length = 10.0f;

namespace nav2_stanley_controller
{

struct Pose
{
  float x;
  float y;
  float yaw;
};

Pose toPoseType(const geometry_msgs::msg::PoseStamped & pose_stamped)
{
  return {
    static_cast<float>(pose_stamped.pose.position.x),
    static_cast<float>(pose_stamped.pose.position.y),
    static_cast<float>(tf2::getYaw(pose_stamped.pose.orientation))
  };
}

using Path = std::vector<Pose>;

Path toPathType(const nav_msgs::msg::Path & path_msg)
{
  Path path;
  path.reserve(path_msg.poses.size());
  for (const auto & pose : path_msg.poses) {
    path.push_back(toPoseType(pose));
  }
  return path;
}

using Path = std::vector<Pose>;

struct Velocity
{
  float vx;
  float vy;
  float vw;
};

Velocity toVelocityType(const geometry_msgs::msg::Twist & velocity)
{
  return {
    static_cast<float>(velocity.linear.x),
    static_cast<float>(velocity.linear.y),
    static_cast<float>(velocity.angular.z)
  };
}

geometry_msgs::msg::TwistStamped fromVelocityType(Velocity & vel)
{
  // todo: what other info need to be send out in the header?
  geometry_msgs::msg::TwistStamped twist;
  twist.twist.linear.x = vel.vx;
  twist.twist.linear.y = vel.vy;
  twist.twist.angular.z = vel.vw;
  return twist;
}

struct Nearest
{
  float yaw{0.0f};
  float cross_track{0.0f};
  float remaining{0.0f};  // distance along the path from the projection to its end
};

Nearest nearestOnPath(const Pose & pose, const Path & path)
{
  // todo: how do we handle a path with one pose??

  Nearest nearest;
  float best = std::numeric_limits<float>::max();
  float length = 0.0f;  // path length up to the current segment
  float best_along = 0.0f;  // path length up to the closest projection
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

    // note: interpolate angles too?

    if (distance < best) {
      best = distance;
      nearest.yaw = std::atan2(sy, sx);
      nearest.cross_track = std::copysign(distance, sx * dy - sy * dx);
      best_along = length + t * std::sqrt(len_sq);
    }
    length += std::sqrt(len_sq);
  }
  nearest.remaining = length - best_along;
  return nearest;
}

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
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS>/*costmap_ros*/)
{
  auto node = parent.lock();
  if (!node) {
    throw nav2_core::ControllerException("Unable to lock node!");
  }
  transform_manager_ = transform_manager;
  logger_ = node->get_logger();
  param_handler_ = std::make_unique<ParameterHandler>(node, name, logger_);
  params_ = param_handler_->getParams();
}

void StanleyController::cleanup()
{
  param_handler_.reset();
  params_ = nullptr;
}

void StanleyController::activate()
{
  param_handler_->activate();
}

void StanleyController::deactivate()
{
  param_handler_->deactivate();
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

  const double cur_steering_angle = centerSteeringAngle(
    steeringAngle(params_->left_steering_frame), steeringAngle(params_->right_steering_frame));

  Pose cur_pose = toPoseType(pose);
  Path cur_path = toPathType(path);
  Velocity prev_vel = toVelocityType(velocity);

  // todo: we need to determine what velocity we should target
  Velocity vel = prev_vel;

  // todo: assume pose is the back axle (need to verify this)
  Pose front_axle = {
    static_cast<float>(cur_pose.x + std::cos(cur_pose.yaw) * params_->wheelbase),
    static_cast<float>(cur_pose.y + std::sin(cur_pose.yaw) * params_->wheelbase),
    cur_pose.yaw
  };
  Nearest nearest = nearestOnPath(front_axle, cur_path);
  if (std::abs(nearest.cross_track) > params_->max_cross_track_error) {
    throw nav2_core::NoValidControl(
      "cross track error of " + std::to_string(std::abs(nearest.cross_track)) +
      " m is above max_cross_track_error");
  }

  const double heading_term =
    params_->k_heading * angles::shortest_angular_distance(front_axle.yaw, nearest.yaw);
  const double cross_track_term =
    std::atan2(params_->k * nearest.cross_track, params_->k_soft + std::abs(vel.vx));
  double steering_angle = heading_term + cross_track_term;
  steering_angle =
    std::clamp(steering_angle, -params_->max_steering_angle, params_->max_steering_angle);

  // apply steering angle constraints
  const double max_change = params_->max_angle_rate * params_->period;
  steering_angle = cur_steering_angle +
    std::clamp(steering_angle - cur_steering_angle, -max_change, max_change);

  Velocity cmd{};
  // slow down to stop at the end of the path, measured from the robot pose rather than the
  // front axle as that is what the goal is checked against
  const double remaining = nearestOnPath(cur_pose, cur_path).remaining;
  const double slowdown_speed = std::sqrt(2.0 * params_->max_decel * remaining);
  // max_speed wins if it is set below min_speed
  cmd.vx = static_cast<float>(
    std::min(params_->max_speed, std::max(params_->min_speed, slowdown_speed)));

  cmd.vw = static_cast<float>(cmd.vx * std::tan(steering_angle) / params_->wheelbase);

  return fromVelocityType(cmd);
}

void StanleyController::setSpeedLimit(
  const double & /*speed_limit*/, const bool & /*percentage*/)
{


}

}  // namespace nav2_stanley_controller

PLUGINLIB_EXPORT_CLASS(nav2_stanley_controller::StanleyController, nav2_core::Controller)
