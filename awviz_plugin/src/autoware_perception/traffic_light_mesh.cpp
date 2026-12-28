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

#include "awviz_plugin/autoware_perception/traffic_light_mesh.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

namespace awviz_plugin
{
namespace
{
using Element = autoware_perception_msgs::msg::TrafficLightElement;

constexpr int NUM_SEGMENTS = 24;  //!< Number of segments of a circle.

constexpr double LENS_RADIUS = 0.15;       //!< Radius of lenses [m].
constexpr double MAX_LENS_RATIO = 0.42;    //!< Maximum ratio of the radius to the housing.
constexpr double HOUSING_DEPTH = 0.15;     //!< Depth of the housing [m].
constexpr double SMALL_HOUSING = 1.35;     //!< Ratio of the housing for one lamp to the radius.
constexpr double HOOD_DEPTH = 0.22;        //!< Depth of the hood at the top [m].
constexpr double HOOD_RADIUS_RATIO = 1.1;  //!< Ratio of the radius of the hood to the lens.

// Distance from the housing to avoid overlapping [m]
constexpr double LENS_OFFSET = 0.015;
constexpr double SYMBOL_OFFSET = 0.025;

const rerun::Color HOUSING_COLOR(172, 176, 180);
const rerun::Color ARROW_LENS_COLOR(18, 20, 22);

const lanelet::BasicPoint3d UP(0.0, 0.0, 1.0);
const lanelet::BasicPoint3d NO_SHADING(0.0, 0.0, 0.0);  //!< Normal to disable the shading.

rerun::Color to_lit_color(uint8_t color)
{
  switch (color) {
    case Element::RED:
      return rerun::Color(255, 40, 30);
    case Element::AMBER:
      return rerun::Color(255, 190, 0);
    case Element::GREEN:
      return rerun::Color(0, 235, 165);  // Green lights are bluish in Japan
    default:
      return rerun::Color(255, 255, 255);
  }
}

rerun::Color to_unlit_color(uint8_t color)
{
  switch (color) {
    case Element::RED:
      return rerun::Color(62, 18, 16);
    case Element::AMBER:
      return rerun::Color(62, 46, 10);
    case Element::GREEN:
      return rerun::Color(10, 52, 42);
    default:
      return rerun::Color(40, 40, 40);
  }
}

/**
 * @brief Return the clockwise angle of the arrow from the upward direction.
 */
double to_arrow_angle(uint8_t shape)
{
  switch (shape) {
    case Element::UP_RIGHT_ARROW:
      return M_PI * 0.25;
    case Element::RIGHT_ARROW:
      return M_PI * 0.5;
    case Element::DOWN_RIGHT_ARROW:
      return M_PI * 0.75;
    case Element::DOWN_ARROW:
      return M_PI;
    case Element::DOWN_LEFT_ARROW:
      return M_PI * 1.25;
    case Element::LEFT_ARROW:
      return M_PI * 1.5;
    case Element::UP_LEFT_ARROW:
      return M_PI * 1.75;
    default:
      return 0.0;
  }
}

/**
 * @brief Return true if the bulb is in the housing.
 */
bool is_inside(const LightBulb & bulb, const TrafficLight & light)
{
  return bulb.x >= 0.0 && bulb.x <= light.width && bulb.z >= 0.0 && bulb.z <= light.height;
}
}  // namespace

TrafficLightMesh::LocalPoint TrafficLightMesh::Circle::at(double angle, double y) const
{
  return {x + radius * std::cos(angle), y, z + radius * std::sin(angle)};
}

TrafficLightMesh::LocalPoint TrafficLightMesh::Circle::rotated(
  double dx, double dz, double angle) const
{
  const double cos = std::cos(angle);
  const double sin = std::sin(angle);
  return {x + radius * (dx * cos + dz * sin), SYMBOL_OFFSET, z + radius * (dz * cos - dx * sin)};
}

void TrafficLightMesh::add(const TrafficLight & light, const std::vector<TrafficLightLamp> & lamps)
{
  housing_ = light.origin - origin_;
  right_ = light.right;
  front_ = light.front();

  add_box(0.0, light.width, 0.0, light.height);

  const double radius = std::min(LENS_RADIUS, MAX_LENS_RATIO * std::min(light.width, light.height));
  for (const auto & lamp : lamps) {
    const auto & bulb = lamp.bulb;
    if (!is_inside(bulb, light)) {
      const double half = radius * SMALL_HOUSING;
      add_box(bulb.x - half, bulb.x + half, bulb.z - half, bulb.z + half);
    }
    add_lamp(lamp, radius, light.is_pedestrian);
  }
}

rerun::Mesh3D TrafficLightMesh::as_mesh() const
{
  return rerun::Mesh3D(positions_)
    .with_triangle_indices(triangles_)
    .with_vertex_normals(normals_)
    .with_vertex_colors(colors_);
}

void TrafficLightMesh::add_lamp(const TrafficLightLamp & lamp, double radius, bool is_pedestrian)
{
  const auto & bulb = lamp.bulb;
  const Circle lens{bulb.x, bulb.z, radius};
  const auto color = lamp.is_lit ? to_lit_color(lamp.color) : to_unlit_color(bulb.color);

  if (bulb.is_circle() && is_pedestrian) {
    add_square(lens, color);
    return;
  }

  if (bulb.is_circle()) {
    add_disc(lens, color);
  } else {
    // Arrows are visible only while they are lit
    add_disc(lens, ARROW_LENS_COLOR);
    if (lamp.is_lit && bulb.shape == Element::CROSS) {
      add_cross(lens, color);
    } else if (lamp.is_lit) {
      add_arrow(lens, to_arrow_angle(bulb.shape), color);
    }
  }
  add_hood({bulb.x, bulb.z, radius * HOOD_RADIUS_RATIO});
}

void TrafficLightMesh::add_box(double left, double right, double bottom, double top)
{
  const double back = -HOUSING_DEPTH;
  const double front = 0.0;

  const LocalPoint front_left_bottom(left, front, bottom);
  const LocalPoint front_right_bottom(right, front, bottom);
  const LocalPoint front_right_top(right, front, top);
  const LocalPoint front_left_top(left, front, top);
  const LocalPoint back_left_bottom(left, back, bottom);
  const LocalPoint back_right_bottom(right, back, bottom);
  const LocalPoint back_right_top(right, back, top);
  const LocalPoint back_left_top(left, back, top);

  add_quad(
    {front_left_bottom, front_right_bottom, front_right_top, front_left_top}, front_,
    HOUSING_COLOR);
  add_quad(
    {back_left_bottom, back_right_bottom, back_right_top, back_left_top}, -front_, HOUSING_COLOR);
  add_quad(
    {back_left_bottom, front_left_bottom, front_left_top, back_left_top}, -right_, HOUSING_COLOR);
  add_quad(
    {back_right_bottom, front_right_bottom, front_right_top, back_right_top}, right_,
    HOUSING_COLOR);
  add_quad(
    {back_left_bottom, back_right_bottom, front_right_bottom, front_left_bottom}, -UP,
    HOUSING_COLOR);
  add_quad({back_left_top, back_right_top, front_right_top, front_left_top}, UP, HOUSING_COLOR);
}

void TrafficLightMesh::add_disc(const Circle & circle, const rerun::Color & color)
{
  const auto center = add_vertex({circle.x, LENS_OFFSET, circle.z}, NO_SHADING, color);
  for (int i = 0; i <= NUM_SEGMENTS; ++i) {
    const double angle = 2.0 * M_PI * i / NUM_SEGMENTS;
    const auto index = add_vertex(circle.at(angle, LENS_OFFSET), NO_SHADING, color);
    if (i > 0) {
      triangles_.emplace_back(center, index - 1, index);
    }
  }
}

void TrafficLightMesh::add_square(const Circle & circle, const rerun::Color & color)
{
  const double left = circle.x - circle.radius;
  const double right = circle.x + circle.radius;
  const double bottom = circle.z - circle.radius;
  const double top = circle.z + circle.radius;
  add_quad(
    {LocalPoint(left, LENS_OFFSET, bottom), LocalPoint(right, LENS_OFFSET, bottom),
     LocalPoint(right, LENS_OFFSET, top), LocalPoint(left, LENS_OFFSET, top)},
    NO_SHADING, color);
}

void TrafficLightMesh::add_hood(const Circle & circle)
{
  // The hood covers the lens except for its bottom
  constexpr double START_ANGLE = -M_PI / 6.0;
  constexpr double ANGLE_RANGE = M_PI * 4.0 / 3.0;

  uint32_t previous = 0;
  for (int i = 0; i <= NUM_SEGMENTS; ++i) {
    const double angle = START_ANGLE + ANGLE_RANGE * i / NUM_SEGMENTS;
    // The hood is the longest at the top
    const double depth = HOOD_DEPTH * (0.45 + 0.55 * std::max(0.0, std::sin(angle)));
    const Vector normal = right_ * std::cos(angle) + UP * std::sin(angle);

    const auto index = add_vertex(circle.at(angle, 0.0), normal, HOUSING_COLOR);
    add_vertex(circle.at(angle, depth), normal, HOUSING_COLOR);
    if (i > 0) {
      triangles_.emplace_back(previous, previous + 1, index);
      triangles_.emplace_back(index, previous + 1, index + 1);
    }
    previous = index;
  }
}

void TrafficLightMesh::add_cross(const Circle & circle, const rerun::Color & color)
{
  // Ratios to the radius
  constexpr double HALF_WIDTH = 0.14;
  constexpr double HALF_LENGTH = 0.8;

  for (const double angle : {M_PI / 4.0, -M_PI / 4.0}) {
    add_quad(
      {circle.rotated(-HALF_WIDTH, -HALF_LENGTH, angle),
       circle.rotated(HALF_WIDTH, -HALF_LENGTH, angle),
       circle.rotated(HALF_WIDTH, HALF_LENGTH, angle),
       circle.rotated(-HALF_WIDTH, HALF_LENGTH, angle)},
      NO_SHADING, color);
  }
}

void TrafficLightMesh::add_arrow(const Circle & circle, double angle, const rerun::Color & color)
{
  // Ratios to the radius when the arrow is upward
  constexpr double SHAFT_HALF_WIDTH = 0.17;
  constexpr double HEAD_HALF_WIDTH = 0.6;
  constexpr double SHAFT_BOTTOM = -0.8;
  constexpr double HEAD_BOTTOM = 0.1;
  constexpr double HEAD_TOP = 0.85;

  add_quad(
    {circle.rotated(-SHAFT_HALF_WIDTH, SHAFT_BOTTOM, angle),
     circle.rotated(SHAFT_HALF_WIDTH, SHAFT_BOTTOM, angle),
     circle.rotated(SHAFT_HALF_WIDTH, HEAD_BOTTOM, angle),
     circle.rotated(-SHAFT_HALF_WIDTH, HEAD_BOTTOM, angle)},
    NO_SHADING, color);

  const auto left =
    add_vertex(circle.rotated(-HEAD_HALF_WIDTH, HEAD_BOTTOM, angle), NO_SHADING, color);
  const auto right =
    add_vertex(circle.rotated(HEAD_HALF_WIDTH, HEAD_BOTTOM, angle), NO_SHADING, color);
  const auto top = add_vertex(circle.rotated(0.0, HEAD_TOP, angle), NO_SHADING, color);
  triangles_.emplace_back(left, right, top);
}

void TrafficLightMesh::add_quad(
  const std::array<LocalPoint, 4> & corners, const Vector & normal, const rerun::Color & color)
{
  const auto first = static_cast<uint32_t>(positions_.size());
  for (const auto & corner : corners) {
    add_vertex(corner, normal, color);
  }
  triangles_.emplace_back(first, first + 1, first + 2);
  triangles_.emplace_back(first, first + 2, first + 3);
}

uint32_t TrafficLightMesh::add_vertex(
  const LocalPoint & point, const Vector & normal, const rerun::Color & color)
{
  const Vector position = housing_ + right_ * point.x() + front_ * point.y() + UP * point.z();
  positions_.emplace_back(
    static_cast<float>(position.x()), static_cast<float>(position.y()),
    static_cast<float>(position.z()));
  normals_.emplace_back(
    static_cast<float>(normal.x()), static_cast<float>(normal.y()), static_cast<float>(normal.z()));
  colors_.push_back(color);
  return static_cast<uint32_t>(positions_.size() - 1);
}
}  // namespace awviz_plugin
