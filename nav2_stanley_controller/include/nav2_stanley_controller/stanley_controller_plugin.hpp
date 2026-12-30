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

#ifndef NAV2_STANLEY_CONTROLLER__STANLEY_CONTROLLER_PLUGIN_HPP_
#define NAV2_STANLEY_CONTROLLER__STANLEY_CONTROLLER_PLUGIN_HPP_

#include <cstddef>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "nav2_core/controller.hpp"
#include "nav2_costmap_2d/footprint_collision_checker.hpp"
#include "nav2_costmap_2d/inflation_layer_interface.hpp"
#include "nav2_stanley_controller/parameter_handler.hpp"
#include "nav2_stanley_controller/stanley_controller.hpp"
#include "nav2_stanley_controller/types.hpp"
#include "nav2_stanley_controller/visualization.hpp"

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

  void setSpeedLimit(const double & speed_limit, const bool & percentage) override;

protected:
  nav2::TransformManager::SharedPtr transform_manager_;
  rclcpp::Logger logger_{rclcpp::get_logger("StanleyController")};
  std::unique_ptr<ParameterHandler> param_handler_;
  Parameters * params_{nullptr};
  std::optional<SentCommand> last_sent_;
  std::unique_ptr<Visualizer> viz_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap_ros_;
  std::unique_ptr<nav2_costmap_2d::FootprintCollisionChecker<nav2_costmap_2d::Costmap2D *>>
  footprint_collision_checker_;
  std::shared_ptr<nav2_costmap_2d::InflationLayerInterface> inflation_layer_;
};

}  // namespace nav2_stanley_controller

#endif  // NAV2_STANLEY_CONTROLLER__STANLEY_CONTROLLER_PLUGIN_HPP_
