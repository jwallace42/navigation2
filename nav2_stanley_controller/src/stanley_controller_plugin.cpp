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
#include "nav2_stanley_controller/stanley_controller_plugin.hpp"
#include "nav2_stanley_controller/types.hpp"
#include "nav2_stanley_controller/utils.hpp"
#include "nav2_stanley_controller/stanley_controller.hpp"
#include "nav2_util/path_utils.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/utils.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "angles/angles.h"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_costmap_2d/costmap_filters/filter_values.hpp"

namespace nav2_stanley_controller
{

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
  viz_ = std::make_unique<Visualizer>(node);
  costmap_ros_ = costmap_ros;
  footprint_collision_checker_ = std::make_unique<
    nav2_costmap_2d::FootprintCollisionChecker<nav2_costmap_2d::Costmap2D *>>(
    costmap_ros_->getCostmap());
  inflation_layer_ = nav2_costmap_2d::InflationLayerInterface::getInflationLayer(costmap_ros_);
  if (!inflation_layer_) {
    throw nav2_core::ControllerException("The local costmap needs an inflation layer");
  }
}

void StanleyController::cleanup()
{
  param_handler_.reset();
  params_ = nullptr;
  viz_.reset();
  footprint_collision_checker_.reset();
  inflation_layer_.reset();
  costmap_ros_.reset();
}

void StanleyController::activate()
{
  param_handler_->activate();
  viz_->activate();
}

void StanleyController::deactivate()
{
  param_handler_->deactivate();
  viz_->deactivate();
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

  const VehicleState state{toPoseType(pose), toVelocityType(velocity), cur_steering_angle};
  const Path cur_path = toPathType(path);
  const bool going_forward = determineTravelDirection(state.pose, cur_path);
  const rclcpp::Time stamp(pose.header.stamp);
  const Command start = startingCommand(last_sent_, stamp, state, *params_);

  const auto footprint = costmap_ros_->getRobotFootprint();
  const ObstacleMap obstacles{
    costmap_ros_->getCostmap(), footprintCenter(footprint),
    costmap_ros_->getLayeredCostmap()->getInscribedRadius(),
    inflation_layer_->getCostScalingFactor()};

  const auto trajectory = planTrajectory(
    state, start, cur_path, going_forward, *params_, obstacles);
  if (!trajectory) {
    throw nav2_core::NoValidControl(
      "robot is past the end of the path by more than max_dist_past_end");
  }
  const std::optional<std::size_t> collision = findCollision(
    *trajectory, *footprint_collision_checker_, footprint);

  viz_->display(*trajectory, path.header.frame_id);
  viz_->display(*trajectory, footprint, path.header.frame_id, collision);

  if (collision) {
    throw nav2_core::NoValidControl("collision predicted");
  }

  Velocity command = (*trajectory)[1].velocity;
  if (command.vx != 0.0f) {
    const float steering_angle = std::atan(command.vw * params_->wheelbase / command.vx);
    last_sent_ = SentCommand{{steering_angle, command.vx}, stamp};
  }

  return fromVelocityType(command);
}

void StanleyController::setSpeedLimit(const double & speed_limit, const bool & percentage)
{
  std::lock_guard<std::mutex> param_lock(param_handler_->getMutex());

  if (speed_limit == nav2_costmap_2d::NO_SPEED_LIMIT) {
    params_->max_speed = params_->base_max_speed;
  } else if (percentage) {
    params_->max_speed = params_->base_max_speed * speed_limit / 100.0;
  } else {
    params_->max_speed = speed_limit;
  }

  // speed limit only can reduce the base max speed
  params_->max_speed = std::min(params_->max_speed, params_->base_max_speed);
}

}  // namespace nav2_stanley_controller

PLUGINLIB_EXPORT_CLASS(nav2_stanley_controller::StanleyController, nav2_core::Controller)
