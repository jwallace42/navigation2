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
#include "nav2_util/geometry_utils.hpp"
#include "nav_msgs/msg/path.hpp"
#include "tf2/utils.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "visualization_msgs/msg/marker.hpp"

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

struct Nearest
{
  float yaw{0.0f};
  float cross_track{0.0f};
  float remaining{0.0f};
  std::optional<float> distance_past_end;
};

enum class StopReason
{
  EXCEEDED_CROSS_TRACK_ERROR,
  PAST_PATH_END
};

struct VelocityCommand
{
  Velocity vel;
  std::optional<StopReason> stop_reason;

  static VelocityCommand failure(StopReason stop_reason)
  {
    VelocityCommand vel_cmd;
    vel_cmd.stop_reason = stop_reason;
    return vel_cmd;
  }

  static VelocityCommand success(Velocity & vel)
  {
    VelocityCommand vel_cmd;
    vel_cmd.vel = vel;
    return vel_cmd;
  }
};

struct StopReasonOnStep
{
  StopReason reason;
  int step;
};

struct Trajectory
{
  std::vector<Pose> poses;
  std::vector<Velocity> velocities;
  std::optional<StopReasonOnStep> stop;
};

inline nav_msgs::msg::Path fromTrajectoryType(
  const Trajectory & trajectory, const std_msgs::msg::Header & header)
{
  nav_msgs::msg::Path path;
  path.header = header;
  path.poses.reserve(trajectory.poses.size());
  for (const auto & pose : trajectory.poses) {
    geometry_msgs::msg::PoseStamped pose_stamped;
    pose_stamped.header = header;
    pose_stamped.pose.position.x = pose.x;
    pose_stamped.pose.position.y = pose.y;
    pose_stamped.pose.orientation = nav2_util::geometry_utils::orientationAroundZAxis(pose.yaw);
    path.poses.push_back(pose_stamped);
  }
  return path;
}

// The footprint outline, given in the robot frame, drawn at every pose of the trajectory
inline visualization_msgs::msg::Marker toFootprintMarker(
  const Trajectory & trajectory, const std::vector<geometry_msgs::msg::Point> & footprint,
  const std_msgs::msg::Header & header)
{
  visualization_msgs::msg::Marker marker;
  marker.header = header;
  marker.ns = "predicted_footprints";
  marker.type = visualization_msgs::msg::Marker::LINE_LIST;
  marker.action = visualization_msgs::msg::Marker::ADD;
  marker.pose.orientation.w = 1.0;
  marker.scale.x = 0.005;  // line width, m
  marker.color.r = 1.0;
  marker.color.g = 0.55;
  marker.color.a = 0.5;
  marker.points.reserve(2 * footprint.size() * trajectory.poses.size());

  for (const auto & pose : trajectory.poses) {
    const double cos_yaw = std::cos(pose.yaw);
    const double sin_yaw = std::sin(pose.yaw);
    const auto toPathFrame = [&](const geometry_msgs::msg::Point & point) {
        geometry_msgs::msg::Point out;
        out.x = pose.x + point.x * cos_yaw - point.y * sin_yaw;
        out.y = pose.y + point.x * sin_yaw + point.y * cos_yaw;
        return out;
      };
    // a line list takes a pair of points for each edge
    for (std::size_t i = 0; i < footprint.size(); i++) {
      marker.points.push_back(toPathFrame(footprint[i]));
      marker.points.push_back(toPathFrame(footprint[(i + 1) % footprint.size()]));
    }
  }
  return marker;
}

// The footprint filled in red at the collision pose. Without a collision, the marker
// removes the one drawn earlier.
inline visualization_msgs::msg::Marker toCollisionMarker(
  const Trajectory & trajectory, const std::vector<geometry_msgs::msg::Point> & footprint,
  const std_msgs::msg::Header & header, const std::optional<std::size_t> & collision)
{
  visualization_msgs::msg::Marker marker;
  marker.header = header;
  marker.ns = "collision_footprint";
  if (!collision) {
    marker.action = visualization_msgs::msg::Marker::DELETE;
    return marker;
  }
  marker.type = visualization_msgs::msg::Marker::TRIANGLE_LIST;
  marker.action = visualization_msgs::msg::Marker::ADD;
  marker.pose.orientation.w = 1.0;
  marker.scale.x = 1.0;
  marker.scale.y = 1.0;
  marker.scale.z = 1.0;
  marker.color.r = 1.0;
  marker.color.a = 0.6;

  const auto & pose = trajectory.poses[*collision];
  const double cos_yaw = std::cos(pose.yaw);
  const double sin_yaw = std::sin(pose.yaw);
  const auto toPathFrame = [&](const geometry_msgs::msg::Point & point) {
      geometry_msgs::msg::Point out;
      out.x = pose.x + point.x * cos_yaw - point.y * sin_yaw;
      out.y = pose.y + point.x * sin_yaw + point.y * cos_yaw;
      return out;
    };
  // a fan of triangles from the first corner fills a convex footprint
  for (std::size_t i = 1; i + 1 < footprint.size(); i++) {
    marker.points.push_back(toPathFrame(footprint[0]));
    marker.points.push_back(toPathFrame(footprint[i]));
    marker.points.push_back(toPathFrame(footprint[i + 1]));
  }
  return marker;
}

}  // namespace nav2_stanley_controller

#endif  // NAV2_STANLEY_CONTROLLER__TYPES_HPP_
