// Copyright 2026 Kotaro Uetake.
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

#include "awviz_plugin/autoware_perception/object_shapes.hpp"

#include <eigen3/Eigen/Geometry>

#include <string>
#include <utility>
#include <vector>

namespace awviz_plugin
{
void ObjectShapes::add(
  const geometry_msgs::msg::Pose & pose, const autoware_perception_msgs::msg::Shape & shape,
  uint16_t class_id)
{
  using autoware_perception_msgs::msg::Shape;

  if (shape.type == Shape::POLYGON && shape.footprint.points.size() >= 3) {
    add_polygon(pose, shape, class_id);
    return;
  }

  const auto & dimensions = shape.dimensions;
  const rerun::Position3D center(pose.position.x, pose.position.y, pose.position.z);
  const auto quaternion = rerun::Quaternion::from_wxyz(
    pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z);

  if (shape.type == Shape::CYLINDER) {
    cylinders_.centers.emplace_back(center);
    cylinders_.lengths.emplace_back(static_cast<float>(dimensions.z));
    cylinders_.radii.emplace_back(static_cast<float>(0.5 * dimensions.x));  // x is diameter
    cylinders_.quaternions.emplace_back(quaternion);
    cylinders_.class_ids.emplace_back(class_id);
  } else {
    boxes_.centers.emplace_back(center);
    boxes_.half_sizes.emplace_back(0.5 * dimensions.x, 0.5 * dimensions.y, 0.5 * dimensions.z);
    boxes_.quaternions.emplace_back(quaternion);
    boxes_.class_ids.emplace_back(class_id);
  }
}

void ObjectShapes::add_polygon(
  const geometry_msgs::msg::Pose & pose, const autoware_perception_msgs::msg::Shape & shape,
  uint16_t class_id)
{
  const Eigen::Vector3d translation(pose.position.x, pose.position.y, pose.position.z);
  const Eigen::Quaterniond rotation(
    pose.orientation.w, pose.orientation.x, pose.orientation.y, pose.orientation.z);

  // The footprint is relative to the object pose.
  const auto to_position = [&](const auto & point, double z) {
    const Eigen::Vector3d position = rotation * Eigen::Vector3d(point.x, point.y, z) + translation;
    return rerun::Position3D(position.x(), position.y(), position.z());
  };

  const double half_height = 0.5 * shape.dimensions.z;
  std::vector<rerun::Position3D> bottom;
  std::vector<rerun::Position3D> top;
  for (const auto & point : shape.footprint.points) {
    bottom.emplace_back(to_position(point, -half_height));
    top.emplace_back(to_position(point, half_height));
    polygons_.strips.emplace_back(
      rerun::LineStrip3D(std::vector<rerun::Position3D>{bottom.back(), top.back()}));
  }

  // Close outlines
  bottom.emplace_back(bottom.front());
  top.emplace_back(top.front());
  polygons_.strips.emplace_back(rerun::LineStrip3D(std::move(bottom)));
  polygons_.strips.emplace_back(rerun::LineStrip3D(std::move(top)));

  polygons_.class_ids.resize(polygons_.strips.size(), rerun::components::ClassId(class_id));
}

void ObjectShapes::log(const rerun::RecordingStream & stream, const std::string & entity_path) const
{
  // Log all archetypes even if they are empty in order to clear the previous ones.
  stream.log(
    entity_path,
    rerun::Boxes3D::from_centers_and_half_sizes(boxes_.centers, boxes_.half_sizes)
      .with_quaternions(boxes_.quaternions)
      .with_class_ids(boxes_.class_ids),
    rerun::Cylinders3D::from_lengths_and_radii(cylinders_.lengths, cylinders_.radii)
      .with_centers(cylinders_.centers)
      .with_quaternions(cylinders_.quaternions)
      .with_class_ids(cylinders_.class_ids),
    rerun::LineStrips3D(polygons_.strips).with_class_ids(polygons_.class_ids));
}
}  // namespace awviz_plugin
