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

#ifndef NAV2_STANLEY_CONTROLLER__TYPES_HPP_
#define NAV2_STANLEY_CONTROLLER__TYPES_HPP_

#include <cmath>
#include <cstddef>
#include <vector>
#include <optional>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "geometry_msgs/msg/twist_stamped.hpp"
#include "nav2_costmap_2d/costmap_2d.hpp"
#include "nav2_util/geometry_utils.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/time.hpp"
#include "tf2/utils.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace nav2_stanley_controller
{

struct Pose
{
  float x{0.0f};
  float y{0.0f};
  float yaw{0.0f};
};

inline Pose toPoseType(const geometry_msgs::msg::PoseStamped & pose_stamped)
{
  return {
    static_cast<float>(pose_stamped.pose.position.x),
    static_cast<float>(pose_stamped.pose.position.y),
    static_cast<float>(tf2::getYaw(pose_stamped.pose.orientation))
  };
}

using Path = std::vector<Pose>;

inline Path toPathType(const nav_msgs::msg::Path & path_msg)
{
  Path path;
  path.reserve(path_msg.poses.size());
  for (const auto & pose : path_msg.poses) {
    path.push_back(toPoseType(pose));
  }
  return path;
}

struct Velocity
{
  float vx{0.0f};
  float vy{0.0f};
  float vw{0.0f};
};

inline Velocity toVelocityType(const geometry_msgs::msg::Twist & velocity)
{
  return {
    static_cast<float>(velocity.linear.x),
    static_cast<float>(velocity.linear.y),
    static_cast<float>(velocity.angular.z)
  };
}

inline geometry_msgs::msg::TwistStamped fromVelocityType(Velocity & vel)
{
  // todo: what other info need to be send out in the header?
  geometry_msgs::msg::TwistStamped twist;
  twist.twist.linear.x = vel.vx;
  twist.twist.linear.y = vel.vy;
  twist.twist.angular.z = vel.vw;
  return twist;
}

struct VehicleState
{
  Pose pose;
  Velocity velocity;
  float steering_angle{0.0f};    // rad
  float steering_error{0.0f};    // rad the wheels were off when this step was commanded
};

struct Command
{
  float steering_angle{0.0f};    // rad
  float speed{0.0f};    // m/s, negative in reverse
};

struct SentCommand
{
  Command command;
  rclcpp::Time stamp;
};

struct Nearest
{
  float yaw{0.0f};
  float cross_track{0.0f};
  float along{0.0f};
  float remaining{0.0f};
  std::optional<float> distance_past_end;
};

// What it takes to read the distance to an obstacle from the costmap
struct ObstacleMap
{
  const nav2_costmap_2d::Costmap2D * costmap;
  float center_offset;    // m from base_link forward to the center of the robot
  double inscribed_radius;    // m, where the inflation starts to fall off
  double cost_scaling_factor;    // of the inflation layer
};

// The highest speed to drive at each distance from the robot, distances increasing
struct SpeedProfile
{
  std::vector<float> distances;
  std::vector<float> speeds;
};

// The state now, followed by one for each period predicted
using Trajectory = std::vector<VehicleState>;

}  // namespace nav2_stanley_controller

#endif  // NAV2_STANLEY_CONTROLLER__TYPES_HPP_
