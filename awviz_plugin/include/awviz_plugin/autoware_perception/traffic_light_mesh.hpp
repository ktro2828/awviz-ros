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

#ifndef AWVIZ_PLUGIN__AUTOWARE_PERCEPTION__TRAFFIC_LIGHT_MESH_HPP_
#define AWVIZ_PLUGIN__AUTOWARE_PERCEPTION__TRAFFIC_LIGHT_MESH_HPP_

#include "awviz_plugin/autoware_map/traffic_light_map.hpp"

#include <rerun.hpp>

#include <array>
#include <cstdint>
#include <vector>

namespace awviz_plugin
{
/**
 * @brief Lamp of a traffic light.
 */
struct TrafficLightLamp
{
  LightBulb bulb;  //!< Position and shape of the lamp.
  bool is_lit;     //!< Whether the lamp is lit.
  uint8_t color;   //!< Color of the signal if the lamp is lit.
};

/**
 * @brief Mesh of traffic lights which look like Japanese ones.
 */
class TrafficLightMesh
{
public:
  /**
   * @brief Construct a new object.
   * @param origin Origin of vertices. Vertices are relative to it to keep the precision, because
   * the coordinates in the map can be large.
   */
  explicit TrafficLightMesh(const lanelet::BasicPoint3d & origin) : origin_(origin) {}

  /**
   * @brief Add a traffic light.
   */
  void add(const TrafficLight & light, const std::vector<TrafficLightLamp> & lamps);

  /**
   * @brief Create a `rerun::Mesh3D` object.
   */
  rerun::Mesh3D as_mesh() const;

private:
  /**
   * @brief Position relative to the left bottom of the housing: x is to the right, y is to the
   * front, and z is to the top.
   */
  using LocalPoint = lanelet::BasicPoint3d;
  using Vector = lanelet::BasicPoint3d;

  /**
   * @brief Circle on the front face of the housing.
   */
  struct Circle
  {
    double x;       //!< Horizontal position of the center [m].
    double z;       //!< Vertical position of the center [m].
    double radius;  //!< Radius [m].

    /**
     * @brief Return the point on the circle.
     * @param angle Counterclockwise angle from the right [rad].
     * @param y Distance from the front face [m].
     */
    LocalPoint at(double angle, double y) const;

    /**
     * @brief Return the point of an arrow or a cross rotated around the center.
     * @param dx Horizontal position before the rotation as a ratio to the radius.
     * @param dz Vertical position before the rotation as a ratio to the radius.
     * @param angle Clockwise angle [rad].
     */
    LocalPoint rotated(double dx, double dz, double angle) const;
  };

  void add_lamp(const TrafficLightLamp & lamp, double radius, bool is_pedestrian);
  void add_box(double left, double right, double bottom, double top);
  void add_disc(const Circle & circle, const rerun::Color & color);
  void add_square(const Circle & circle, const rerun::Color & color);
  void add_hood(const Circle & circle);
  void add_cross(const Circle & circle, const rerun::Color & color);
  void add_arrow(const Circle & circle, double angle, const rerun::Color & color);

  /**
   * @brief Add a quadrangle.
   * @param normal Normal, or a zero vector to disable the shading.
   */
  void add_quad(
    const std::array<LocalPoint, 4> & corners, const Vector & normal, const rerun::Color & color);

  /**
   * @brief Add a vertex and return its index.
   */
  uint32_t add_vertex(const LocalPoint & point, const Vector & normal, const rerun::Color & color);

  Vector origin_;                                     //!< Origin of vertices.
  Vector housing_{0.0, 0.0, 0.0};                     //!< Left bottom of the current housing.
  Vector right_{1.0, 0.0, 0.0};                       //!< Right of the current housing.
  Vector front_{0.0, -1.0, 0.0};                      //!< Front of the current housing.
  std::vector<rerun::Position3D> positions_;          //!< Vertices.
  std::vector<rerun::components::Vector3D> normals_;  //!< Normals of vertices.
  std::vector<rerun::Color> colors_;                  //!< Colors of vertices.
  std::vector<rerun::components::TriangleIndices> triangles_;  //!< Triangles.
};
}  // namespace awviz_plugin

#endif  // AWVIZ_PLUGIN__AUTOWARE_PERCEPTION__TRAFFIC_LIGHT_MESH_HPP_
