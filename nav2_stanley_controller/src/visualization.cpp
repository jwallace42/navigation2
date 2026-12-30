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

#include "nav2_stanley_controller/visualization.hpp"
#include "nav2_util/geometry_utils.hpp"

namespace nav2_stanley_controller
{

namespace
{

nav_msgs::msg::Path fromTrajectoryType(
  const Trajectory & trajectory, const std_msgs::msg::Header & header)
{
  nav_msgs::msg::Path path;
  path.header = header;
  path.poses.reserve(trajectory.size());
  for (const auto & state : trajectory) {
    const Pose & pose = state.pose;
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
visualization_msgs::msg::Marker toFootprintMarker(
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
  marker.points.reserve(2 * footprint.size() * trajectory.size());

  for (const auto & state : trajectory) {
    const Pose & pose = state.pose;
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
visualization_msgs::msg::Marker toCollisionMarker(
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

  const auto & pose = trajectory[*collision].pose;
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

}  // namespace

Visualizer::Visualizer(const nav2::LifecycleNode::SharedPtr & node)
{
  trajectory_pub_ = node->create_publisher<nav_msgs::msg::Path>("predicted_trajectory");
  footprints_pub_ =
    node->create_publisher<visualization_msgs::msg::MarkerArray>("predicted_footprints");
}

void Visualizer::activate()
{
  trajectory_pub_->on_activate();
  footprints_pub_->on_activate();
}

void Visualizer::deactivate()
{
  trajectory_pub_->on_deactivate();
  footprints_pub_->on_deactivate();
}

void Visualizer::display(const Trajectory & trajectory, const std::string & frame_id)
{
  if (trajectory_pub_->get_subscription_count() == 0) {
    return;
  }
  // the stamp is left at zero, which is drawn with the latest transform
  std_msgs::msg::Header header;
  header.frame_id = frame_id;
  trajectory_pub_->publish(fromTrajectoryType(trajectory, header));
}

void Visualizer::display(
  const Trajectory & trajectory, const std::vector<geometry_msgs::msg::Point> & footprint,
  const std::string & frame_id, const std::optional<std::size_t> & collision)
{
  if (footprints_pub_->get_subscription_count() == 0) {
    return;
  }
  std_msgs::msg::Header header;
  header.frame_id = frame_id;
  visualization_msgs::msg::MarkerArray markers;
  markers.markers.push_back(toFootprintMarker(trajectory, footprint, header));
  markers.markers.push_back(toCollisionMarker(trajectory, footprint, header, collision));
  footprints_pub_->publish(markers);
}

}  // namespace nav2_stanley_controller
