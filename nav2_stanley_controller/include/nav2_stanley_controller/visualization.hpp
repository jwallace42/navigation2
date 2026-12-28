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

#ifndef NAV2_STANLEY_CONTROLLER__VISUALIZATION_HPP_
#define NAV2_STANLEY_CONTROLLER__VISUALIZATION_HPP_

#include <cstddef>
#include <optional>
#include <string>
#include <vector>

#include "geometry_msgs/msg/point.hpp"
#include "nav2_ros_common/lifecycle_node.hpp"
#include "nav2_stanley_controller/types.hpp"
#include "nav_msgs/msg/path.hpp"
#include "visualization_msgs/msg/marker_array.hpp"

namespace nav2_stanley_controller
{

/**
 * @class Visualizer
 * @brief Publishes what the controller predicts. A message is only built if it has a subscriber.
 */
class Visualizer
{
public:
  explicit Visualizer(const nav2::LifecycleNode::SharedPtr & node);

  void activate();

  void deactivate();

  /**
   * @brief Publish the predicted path
   */
  void display(const Trajectory & trajectory, const std::string & frame_id);

  /**
   * @brief Publish the footprint at each predicted pose, and at the collision if there is one
   */
  void display(
    const Trajectory & trajectory, const std::vector<geometry_msgs::msg::Point> & footprint,
    const std::string & frame_id, const std::optional<std::size_t> & collision);

protected:
  nav2::Publisher<nav_msgs::msg::Path>::SharedPtr trajectory_pub_;
  nav2::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr footprints_pub_;
};

}  // namespace nav2_stanley_controller

#endif  // NAV2_STANLEY_CONTROLLER__VISUALIZATION_HPP_
