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
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "nav2_core/controller.hpp"
#include "nav2_costmap_2d/footprint_collision_checker.hpp"
#include "nav2_stanley_controller/parameter_handler.hpp"
#include "nav2_stanley_controller/types.hpp"

namespace nav2_stanley_controller
{

/**
 * @class StanleyController
 * @brief Stanley path tracking controller plugin
 */
class StanleyController : public nav2_core::Controller
{
public:
  void configure(
    const nav2::LifecycleNode::WeakPtr & parent,
    std::string name, nav2::TransformManager::SharedPtr transform_manager,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros) override;

  void cleanup() override;

  void activate() override;

  void deactivate() override;

  void newPathReceived(const nav_msgs::msg::Path & raw_global_path) override;

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose,
    const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * goal_checker,
    const nav_msgs::msg::Path & transformed_global_plan,
    const geometry_msgs::msg::PoseStamped & global_goal) override;

  VelocityCommand computeCommand(
    const Pose & pose, const Velocity & vel, const Path & path,
    float cur_steering_angle, bool going_forward);


  float computeSteeringAngle(const Pose & pose, const Velocity & prev_vel, const Nearest & nearest, bool going_forward);

  float applySteeringAngleConstraints(float desired_steering_angle, float cur_steering_angle);
  float computeForwardVelocity(float remaining, bool going_forward);


  Trajectory computeTrajectory(
    Pose pose, Velocity vel,
    const Path & path, float steering_angle, bool going_forward);

  /**
   * @brief Find the first predicted pose at which the robot would collide
   * @param poses The predicted poses
   * @return Index of that pose, or empty if no collision is predicted
   */
  std::optional<std::size_t> findCollision(const std::vector<Pose> & poses);

  void setSpeedLimit(const double & speed_limit, const bool & percentage) override;

protected:
  nav2::TransformManager::SharedPtr transform_manager_;
  rclcpp::Logger logger_{rclcpp::get_logger("StanleyController")};
  std::unique_ptr<ParameterHandler> param_handler_;
  Parameters * params_{nullptr};
  nav2::Publisher<nav_msgs::msg::Path>::SharedPtr trajectory_pub_;
  nav2::Publisher<visualization_msgs::msg::Marker>::SharedPtr footprints_pub_;
  nav2::Publisher<visualization_msgs::msg::Marker>::SharedPtr collision_pub_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  std::unique_ptr<nav2_costmap_2d::FootprintCollisionChecker<nav2_costmap_2d::Costmap2D *>>
  footprint_collision_checker_;
};

}  // namespace nav2_stanley_controller

#endif  // NAV2_STANLEY_CONTROLLER__STANLEY_CONTROLLER_HPP_
