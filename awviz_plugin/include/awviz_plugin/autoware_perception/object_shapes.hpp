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

#ifndef AWVIZ_PLUGIN__AUTOWARE_PERCEPTION__OBJECT_SHAPES_HPP_
#define AWVIZ_PLUGIN__AUTOWARE_PERCEPTION__OBJECT_SHAPES_HPP_

#include <rerun.hpp>

#include <autoware_perception_msgs/msg/shape.hpp>
#include <geometry_msgs/msg/pose.hpp>

#include <cstdint>
#include <string>
#include <vector>

namespace awviz_plugin
{
/**
 * @brief A class to collect shapes of objects, and convert them to rerun archetypes.
 */
class ObjectShapes
{
public:
  /**
   * @brief Add a shape of an object.
   * @note A polygon whose footprint has less than 3 points is handled as a bounding box.
   *
   * @param pose Pose of the object center.
   * @param shape Shape of the object.
   * @param class_id Class ID of the object.
   */
  void add(
    const geometry_msgs::msg::Pose & pose, const autoware_perception_msgs::msg::Shape & shape,
    uint16_t class_id);

  /**
   * @brief Log all shapes to the entity, which overwrites the shapes logged previously.
   *
   * @param stream Recording stream.
   * @param entity_path Entity path.
   */
  void log(const rerun::RecordingStream & stream, const std::string & entity_path) const;

private:
  struct Boxes
  {
    std::vector<rerun::Position3D> centers;
    std::vector<rerun::HalfSize3D> half_sizes;
    std::vector<rerun::Quaternion> quaternions;
    std::vector<rerun::components::ClassId> class_ids;
  };

  struct Cylinders
  {
    std::vector<rerun::Position3D> centers;
    std::vector<float> lengths;
    std::vector<float> radii;
    std::vector<rerun::Quaternion> quaternions;
    std::vector<rerun::components::ClassId> class_ids;
  };

  struct Polygons
  {
    std::vector<rerun::LineStrip3D> strips;
    std::vector<rerun::components::ClassId> class_ids;
  };

  void add_polygon(
    const geometry_msgs::msg::Pose & pose, const autoware_perception_msgs::msg::Shape & shape,
    uint16_t class_id);

  Boxes boxes_;          //!< Bounding boxes.
  Cylinders cylinders_;  //!< Cylinders.
  Polygons polygons_;    //!< Outlines of polygons.
};
}  // namespace awviz_plugin

#endif  // AWVIZ_PLUGIN__AUTOWARE_PERCEPTION__OBJECT_SHAPES_HPP_
