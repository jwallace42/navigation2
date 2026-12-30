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

#ifndef NAV2_STANLEY_CONTROLLER__UTILS_HPP_
#define NAV2_STANLEY_CONTROLLER__UTILS_HPP_

#include "nav2_stanley_controller/parameter_handler.hpp"
#include "nav2_stanley_controller/types.hpp"

namespace nav2_stanley_controller
{

// The point at the arc length `along`, held to the ends of the path
Pose pointAlongPath(const Path & path, float along);

// Signed curvature of the path around the arc length `along`, positive to the left of the travel
// direction. It is the change in heading between the two halves of the window. A chord over each
// half is far less sensitive to noise in the points than the neighboring segments are.
float pathCurvature(const Path & path, float along, float length, float window);

// The highest speed at each distance along the path that still lets the vehicle slow down, at
// planned_decel, to what each part of the path further on allows
SpeedProfile pathSpeedProfile(
  const Path & path, bool going_forward, const Parameters & params,
  const ObstacleMap & obstacles);

// How far the center of the footprint is ahead of base_link
float footprintCenter(const std::vector<geometry_msgs::msg::Point> & footprint);

// The highest speed to drive at a pose, from the cost at the center of the robot
float obstacleSpeedLimit(
  const Pose & pose, const ObstacleMap & obstacles, const Parameters & params);

// The speed a profile allows at a distance, its last one beyond where it ends
float speedAt(const SpeedProfile & profile, float distance, float otherwise);

Nearest nearestOnPath(const Pose & pose, const Path & path, bool going_forward);

// Forward if the path leads ahead. A path of one point is judged from where the robot is
bool determineTravelDirection(const Pose & robot, const Path & path);

// ai generated: I am not sure how we are going to get the steering angle for different vechicles...
// Should probably be a interface func

// Angle of the imaginary wheel at the center of an Ackermann front axle,
// from cot(center) = (cot(left) + cot(right)) / 2
double centerSteeringAngle(double left, double right);

}  // namespace nav2_stanley_controller

#endif  // NAV2_STANLEY_CONTROLLER__UTILS_HPP_
