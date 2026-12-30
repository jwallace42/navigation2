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
#include <cstddef>
#include <limits>

#include "angles/angles.h"
#include "nav2_costmap_2d/cost_values.hpp"
#include "nav2_stanley_controller/utils.hpp"

namespace nav2_stanley_controller
{

// The point at the arc length `along`, held to the ends of the path
Pose pointAlongPath(const Path & path, float along)
{
  float length = 0.0f;
  for (std::size_t i = 0; i + 1 < path.size(); i++) {
    const float sx = path[i + 1].x - path[i].x;
    const float sy = path[i + 1].y - path[i].y;
    const float len = std::hypot(sx, sy);
    if (len > 0.0f && along <= length + len) {
      const float t = std::max(0.0f, along - length) / len;
      const float turn = angles::shortest_angular_distance(path[i].yaw, path[i + 1].yaw);
      return {path[i].x + t * sx, path[i].y + t * sy, path[i].yaw + t * turn};
    }
    length += len;
  }
  return path.back();
}

// Signed curvature of the path around the arc length `along`, positive to the left of the travel
// direction. It is the change in heading between the two halves of the window. A chord over each
// half is far less sensitive to noise in the points than the neighboring segments are.
float pathCurvature(const Path & path, float along, float length, float window)
{
  // the window is cut short at the ends of the path
  const float start = std::max(0.0f, along - 0.5f * window);
  const float half = 0.5f * (std::min(length, along + 0.5f * window) - start);
  if (half <= 0.0f) {
    return 0.0f;
  }
  const Pose first = pointAlongPath(path, start);
  const Pose middle = pointAlongPath(path, start + half);
  const Pose last = pointAlongPath(path, start + 2.0f * half);
  const float first_yaw = std::atan2(middle.y - first.y, middle.x - first.x);
  const float last_yaw = std::atan2(last.y - middle.y, last.x - middle.x);
  return static_cast<float>(angles::shortest_angular_distance(first_yaw, last_yaw)) / half;
}

// The highest speed at each distance along the path that still lets the vehicle slow down, at
// planned_decel, to what each part of the path further on allows
SpeedProfile pathSpeedProfile(
  const Path & path, bool going_forward, const Parameters & params,
  const ObstacleMap & obstacles)
{
  const float spacing = 0.1f;  // m between the points checked
  const float window = params.curvature_window;
  const float wheelbase = params.wheelbase;

  float length = 0.0f;
  for (std::size_t i = 0; i + 1 < path.size(); i++) {
    length += std::hypot(path[i + 1].x - path[i].x, path[i + 1].y - path[i].y);
  }

  // the steering angle that holds the curve, see computeSteeringAngle for the two directions
  const auto steeringAt = [&](float s) {
      const float turn = wheelbase * pathCurvature(path, s, length, window);
      return going_forward ? std::asin(std::clamp(turn, -1.0f, 1.0f)) : std::atan(turn);
    };

  SpeedProfile profile;
  for (std::size_t i = 0; i * spacing < length; i++) {
    profile.distances.push_back(i * spacing);
  }
  profile.speeds.resize(profile.distances.size());

  // backwards, so that each point can brake to the one after it
  float next = params.max_speed;
  for (std::size_t i = profile.distances.size(); i-- > 0; ) {
    const float s = profile.distances[i];
    float limit = params.max_speed;

    if (params.use_curvature_speed_scaling) {
      // cornering: v^2 * curvature is the lateral acceleration
      const float curvature = std::abs(pathCurvature(path, s, length, window));
      if (curvature > 0.0f) {
        limit = std::min(
          limit, std::sqrt(static_cast<float>(params.max_lateral_accel) / curvature));
      }

      // steering: the wheels have to turn as fast as the path asks them to
      const float change = std::abs(steeringAt(s + 0.5f * window) - steeringAt(s - 0.5f * window));
      if (change > 0.0f) {
        limit = std::min(limit, static_cast<float>(params.max_angle_rate) * window / change);
      }
    }

    // obstacle slow down: slow down when the robot is near obstacles
    limit = std::min(limit, obstacleSpeedLimit(pointAlongPath(path, s), obstacles, params));

    // braking
    limit = std::min(
      limit,
      std::sqrt(next * next + 2.0f * static_cast<float>(params.planned_decel) * spacing));
    profile.speeds[i] = limit;
    next = limit;
  }
  return profile;
}

float footprintCenter(const std::vector<geometry_msgs::msg::Point> & footprint)
{
  const auto [rear, front] = std::minmax_element(
    footprint.begin(), footprint.end(),
    [](const auto & a, const auto & b) {return a.x < b.x;});
  return 0.5f * static_cast<float>(rear->x + front->x);
}

float obstacleSpeedLimit(
  const Pose & pose, const ObstacleMap & obstacles, const Parameters & params)
{
  const float no_limit = params.max_speed;

  unsigned int mx, my;
  if (params.obstacle_table.distances.empty() ||
    !obstacles.costmap->worldToMap(
      pose.x + obstacles.center_offset * std::cos(pose.yaw),
      pose.y + obstacles.center_offset * std::sin(pose.yaw), mx, my))
  {
    return no_limit;
  }

  const unsigned char cost = obstacles.costmap->getCost(mx, my);
  if (cost == nav2_costmap_2d::FREE_SPACE || cost == nav2_costmap_2d::NO_INFORMATION) {
    return no_limit;
  }

  // inflation inverse
  const double distance = obstacles.inscribed_radius -
    std::log(cost / (nav2_costmap_2d::INSCRIBED_INFLATED_OBSTACLE - 1.0)) /
    obstacles.cost_scaling_factor;
  if (distance >= params.obstacle_table.distances.back()) {
    return no_limit;
  }
  return speedAt(params.obstacle_table, distance, no_limit);
}

// The speed a profile allows at a distance, its last one beyond where it ends
float speedAt(const SpeedProfile & profile, float distance, float otherwise)
{
  const auto & distances = profile.distances;
  if (distances.empty()) {
    return otherwise;
  }
  const auto next = std::upper_bound(distances.begin(), distances.end(), distance);
  if (next == distances.begin()) {
    return profile.speeds.front();
  }
  if (next == distances.end()) {
    return profile.speeds.back();
  }
  const std::size_t i = next - distances.begin();
  const float t = (distance - distances[i - 1]) / (distances[i] - distances[i - 1]);
  return profile.speeds[i - 1] + t * (profile.speeds[i] - profile.speeds[i - 1]);
}

Nearest nearestOnPath(const Pose & pose, const Path & path, bool going_forward)
{
  // todo: we probably want to make sure the transformed path is finite?

  Nearest nearest;

  // one point makes no segment, so its heading gives the direction of travel
  if (path.size() == 1) {
    const Pose & goal = path.front();
    nearest.yaw = going_forward ? goal.yaw : angles::normalize_angle(goal.yaw + M_PIf);
    const float ux = std::cos(nearest.yaw);
    const float uy = std::sin(nearest.yaw);
    const float past = ux * (pose.x - goal.x) + uy * (pose.y - goal.y);
    nearest.cross_track = ux * (goal.y - pose.y) - uy * (goal.x - pose.x);
    nearest.remaining = past < 0.0f ? std::hypot(goal.x - pose.x, goal.y - pose.y) : 0.0f;
    nearest.distance_past_end = past;
    return nearest;
  }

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

    if (distance < best) {
      best = distance;
      nearest.yaw = std::atan2(sy, sx);
      nearest.cross_track = std::copysign(distance, sx * dy - sy * dx);
      best_along = length + t * std::sqrt(len_sq);
    }
    length += std::sqrt(len_sq);
  }

  nearest.along = best_along;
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

bool determineTravelDirection(const Pose & robot, const Path & path)
{
  // todo: this only works if the path has yaw associated with it
  const Pose & from = path.size() > 1 ? path[0] : robot;
  const Pose & to = path.size() > 1 ? path[1] : path[0];

  // dot product to determine direction
  return (to.x - from.x) * std::cos(from.yaw) + (to.y - from.y) * std::sin(from.yaw) >= 0.0f;
}

// ai generated: I am not sure how we are going to get the steering angle for different vechicles...
// Should probably be a interface func??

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

}  // namespace nav2_stanley_controller
