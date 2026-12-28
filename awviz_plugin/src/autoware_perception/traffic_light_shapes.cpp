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

#include "awviz_plugin/autoware_perception/traffic_light_shapes.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <string>
#include <utility>
#include <vector>

namespace awviz_plugin
{
namespace
{
using Element = autoware_perception_msgs::msg::TrafficLightElement;
using Vector = lanelet::BasicPoint3d;

constexpr double LENS_RADIUS = 0.15;     //!< [m]
constexpr double LENS_OFFSET = 0.015;    //!< Distance of lenses from the housing [m].
constexpr double SYMBOL_OFFSET = 0.025;  //!< Distance of arrows from the housing [m].
constexpr double HOUSING_DEPTH = 0.15;   //!< [m]
constexpr double HOOD_DEPTH = 0.22;      //!< [m]
constexpr double ADDED_INTERVAL = 0.42;  //!< Interval of lamps added below the housing [m].
constexpr int NUM_SEGMENTS = 24;         //!< Number of segments of a circle.

const rerun::Color HOUSING_COLOR(172, 176, 180);
const rerun::Color ARROW_LENS_COLOR(18, 20, 22);

std::string get_map_color(uint8_t color)
{
  switch (color) {
    case Element::RED:
      return "red";
    case Element::AMBER:
      return "yellow";
    case Element::GREEN:
      return "green";
    case Element::WHITE:
      return "white";
    default:
      return "";
  }
}

rerun::Color get_lit_color(uint8_t color)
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

rerun::Color get_unlit_color(const std::string & map_color)
{
  if (map_color == "red") {
    return rerun::Color(62, 18, 16);
  }
  if (map_color == "yellow") {
    return rerun::Color(62, 46, 10);
  }
  if (map_color == "green") {
    return rerun::Color(10, 52, 42);
  }
  return rerun::Color(40, 40, 40);
}

/**
 * @brief Return the name of the shape in the vector map, or an empty string if it is a circle.
 */
std::string get_shape_name(uint8_t shape)
{
  switch (shape) {
    case Element::LEFT_ARROW:
      return "left";
    case Element::RIGHT_ARROW:
      return "right";
    case Element::UP_ARROW:
      return "up";
    case Element::UP_LEFT_ARROW:
      return "up_left";
    case Element::UP_RIGHT_ARROW:
      return "up_right";
    case Element::DOWN_ARROW:
      return "down";
    case Element::DOWN_LEFT_ARROW:
      return "down_left";
    case Element::DOWN_RIGHT_ARROW:
      return "down_right";
    case Element::CROSS:
      return "cross";
    default:
      return "";
  }
}

/**
 * @brief Return the clockwise angle of the arrow from the upward direction.
 */
double get_arrow_angle(const std::string & arrow)
{
  static const std::array<const char *, 8> directions{"up",   "up_right",  "right", "down_right",
                                                      "down", "down_left", "left",  "up_left"};
  const auto it = std::find(directions.begin(), directions.end(), arrow);
  return it == directions.end() ? 0.0 : M_PI / 4.0 * std::distance(directions.begin(), it);
}

/**
 * @brief Mesh of traffic lights. Vertices are relative to the origin to keep the precision, because
 * the coordinates in the map can be large.
 */
class MeshBuilder
{
public:
  explicit MeshBuilder(const Vector & origin) : origin_(origin) {}

  void set_light(const TrafficLight & light)
  {
    base_ = light.origin - origin_;
    right_ = light.right;
    front_ = Vector(light.right.y(), -light.right.x(), 0.0);
  }

  /**
   * @brief Add a box whose front face is on the plane of the traffic light.
   */
  void add_box(double x0, double x1, double z0, double z1, const rerun::Color & color)
  {
    const double y0 = -HOUSING_DEPTH;
    const double y1 = 0.0;
    add_quad({{{x0, y1, z0}, {x1, y1, z0}, {x1, y1, z1}, {x0, y1, z1}}}, front_, color);
    add_quad({{{x0, y0, z0}, {x1, y0, z0}, {x1, y0, z1}, {x0, y0, z1}}}, -front_, color);
    add_quad({{{x0, y0, z0}, {x0, y1, z0}, {x0, y1, z1}, {x0, y0, z1}}}, -right_, color);
    add_quad({{{x1, y0, z0}, {x1, y1, z0}, {x1, y1, z1}, {x1, y0, z1}}}, right_, color);
    add_quad({{{x0, y0, z0}, {x1, y0, z0}, {x1, y1, z0}, {x0, y1, z0}}}, -up_, color);
    add_quad({{{x0, y0, z1}, {x1, y0, z1}, {x1, y1, z1}, {x0, y1, z1}}}, up_, color);
  }

  void add_disc(double x, double z, double radius, const rerun::Color & color)
  {
    const auto center = add_vertex({x, LENS_OFFSET, z}, no_shading_, color);
    for (int i = 0; i <= NUM_SEGMENTS; ++i) {
      const double angle = 2.0 * M_PI * i / NUM_SEGMENTS;
      const auto index = add_vertex(
        {x + radius * std::cos(angle), LENS_OFFSET, z + radius * std::sin(angle)}, no_shading_,
        color);
      if (i > 0) {
        triangles_.emplace_back(center, index - 1, index);
      }
    }
  }

  void add_square(double x, double z, double radius, const rerun::Color & color)
  {
    const double y = LENS_OFFSET;
    add_quad(
      {{{x - radius, y, z - radius},
        {x + radius, y, z - radius},
        {x + radius, y, z + radius},
        {x - radius, y, z + radius}}},
      no_shading_, color);
  }

  /**
   * @brief Add a hood covering the lens except for its bottom.
   */
  void add_hood(double x, double z, double radius, const rerun::Color & color)
  {
    constexpr double START = -M_PI / 6.0;
    constexpr double RANGE = M_PI * 4.0 / 3.0;
    uint32_t previous = 0;
    for (int i = 0; i <= NUM_SEGMENTS; ++i) {
      const double angle = START + RANGE * i / NUM_SEGMENTS;
      // The hood is the longest at the top
      const double depth = HOOD_DEPTH * (0.45 + 0.55 * std::max(0.0, std::sin(angle)));
      const double px = x + radius * std::cos(angle);
      const double pz = z + radius * std::sin(angle);
      const Vector normal = right_ * std::cos(angle) + up_ * std::sin(angle);
      const auto index = add_vertex({px, 0.0, pz}, normal, color);
      add_vertex({px, depth, pz}, normal, color);
      if (i > 0) {
        triangles_.emplace_back(previous, previous + 1, index);
        triangles_.emplace_back(index, previous + 1, index + 1);
      }
      previous = index;
    }
  }

  /**
   * @brief Add an arrow or a cross.
   */
  void add_symbol(
    double x, double z, double radius, const std::string & shape, const rerun::Color & color)
  {
    const auto bar = [&](double angle, double w, double bottom, double top) {
      add_quad(
        {{rotate(x, z, -w * radius, bottom * radius, angle),
          rotate(x, z, w * radius, bottom * radius, angle),
          rotate(x, z, w * radius, top * radius, angle),
          rotate(x, z, -w * radius, top * radius, angle)}},
        no_shading_, color);
    };
    if (shape == "cross") {
      bar(M_PI / 4.0, 0.14, -0.8, 0.8);
      bar(-M_PI / 4.0, 0.14, -0.8, 0.8);
      return;
    }
    const auto angle = get_arrow_angle(shape);
    bar(angle, 0.17, -0.8, 0.1);
    const auto left =
      add_vertex(rotate(x, z, -0.6 * radius, 0.1 * radius, angle), no_shading_, color);
    const auto right =
      add_vertex(rotate(x, z, 0.6 * radius, 0.1 * radius, angle), no_shading_, color);
    const auto top = add_vertex(rotate(x, z, 0.0, 0.85 * radius, angle), no_shading_, color);
    triangles_.emplace_back(left, right, top);
  }

  rerun::Mesh3D build() const
  {
    return rerun::Mesh3D(positions_)
      .with_triangle_indices(triangles_)
      .with_vertex_normals(normals_)
      .with_vertex_colors(colors_);
  }

private:
  /**
   * @brief Rotate the point clockwise around the center of the lens.
   */
  static Vector rotate(double x, double z, double dx, double dz, double angle)
  {
    return {
      x + dx * std::cos(angle) + dz * std::sin(angle), SYMBOL_OFFSET,
      z - dx * std::sin(angle) + dz * std::cos(angle)};
  }

  /**
   * @brief Add a vertex.
   * @param local Distances to the right, front and top from the left bottom of the housing.
   */
  uint32_t add_vertex(const Vector & local, const Vector & normal, const rerun::Color & color)
  {
    const Vector p = base_ + right_ * local.x() + front_ * local.y() + up_ * local.z();
    positions_.emplace_back(
      static_cast<float>(p.x()), static_cast<float>(p.y()), static_cast<float>(p.z()));
    normals_.emplace_back(
      static_cast<float>(normal.x()), static_cast<float>(normal.y()),
      static_cast<float>(normal.z()));
    colors_.push_back(color);
    return static_cast<uint32_t>(positions_.size() - 1);
  }

  void add_quad(
    const std::array<Vector, 4> & corners, const Vector & normal, const rerun::Color & color)
  {
    const auto i = static_cast<uint32_t>(positions_.size());
    for (const auto & corner : corners) {
      add_vertex(corner, normal, color);
    }
    triangles_.emplace_back(i, i + 1, i + 2);
    triangles_.emplace_back(i, i + 2, i + 3);
  }

  Vector origin_;                                     //!< Origin of vertices.
  Vector base_{0.0, 0.0, 0.0};                        //!< Left bottom of the current housing.
  Vector right_{1.0, 0.0, 0.0};                       //!< Right of the current housing.
  Vector front_{0.0, -1.0, 0.0};                      //!< Front of the current housing.
  const Vector up_{0.0, 0.0, 1.0};                    //!< Top of the housing.
  const Vector no_shading_{0.0, 0.0, 0.0};            //!< Normal of vertices without shading.
  std::vector<rerun::Position3D> positions_;          //!< Vertices.
  std::vector<rerun::components::Vector3D> normals_;  //!< Normals of vertices.
  std::vector<rerun::Color> colors_;                  //!< Colors of vertices.
  std::vector<rerun::components::TriangleIndices> triangles_;  //!< Triangles.
};

void add_light(
  const TrafficLight & light, const std::vector<TrafficLightLamp> & lamps, MeshBuilder & mesh)
{
  mesh.set_light(light);
  mesh.add_box(0.0, light.width, 0.0, light.height, HOUSING_COLOR);

  const double radius = std::min(LENS_RADIUS, 0.42 * std::min(light.width, light.height));
  for (const auto & [bulb, is_lit, color] : lamps) {
    const bool is_inside =
      bulb.x >= 0.0 && bulb.x <= light.width && bulb.z >= 0.0 && bulb.z <= light.height;
    if (!is_inside) {
      const double half = radius * 1.35;
      mesh.add_box(bulb.x - half, bulb.x + half, bulb.z - half, bulb.z + half, HOUSING_COLOR);
    }

    if (!bulb.arrow.empty()) {
      mesh.add_disc(bulb.x, bulb.z, radius, ARROW_LENS_COLOR);
      if (is_lit) {
        mesh.add_symbol(bulb.x, bulb.z, radius, bulb.arrow, get_lit_color(color));
      }
    } else {
      const auto lens_color = is_lit ? get_lit_color(color) : get_unlit_color(bulb.color);
      if (light.is_pedestrian) {
        mesh.add_square(bulb.x, bulb.z, radius, lens_color);
        continue;
      }
      mesh.add_disc(bulb.x, bulb.z, radius, lens_color);
    }
    mesh.add_hood(bulb.x, bulb.z, radius * 1.1, HOUSING_COLOR);
  }
}
}  // namespace

std::vector<TrafficLightLamp> TrafficLightShapes::lamps(int64_t light_id) const
{
  const auto it = signals_.find(light_id);
  if (it == signals_.end()) {
    return {};
  }
  const auto & [light, signals] = it->second;

  std::vector<TrafficLightLamp> output;
  for (const auto & bulb : light->bulbs) {
    output.push_back({bulb, false, Element::UNKNOWN});
  }

  for (const auto & [color, shape] : signals) {
    const auto map_color = get_map_color(color);
    const auto arrow = get_shape_name(shape);

    bool is_found = false;
    for (auto & lamp : output) {
      // Arrows are distinguished only by the direction in the same way as RViz
      if (lamp.bulb.arrow == arrow && (!arrow.empty() || lamp.bulb.color == map_color)) {
        lamp.is_lit = true;
        lamp.color = color;
        is_found = true;
      }
    }
    if (is_found) {
      continue;
    }

    // Add a lamp below the housing. Left and right arrows are placed at each side.
    double x = 0.5;
    if (arrow.find("left") != std::string::npos) {
      x = 0.18;
    } else if (arrow.find("right") != std::string::npos) {
      x = 0.82;
    }
    LightBulb bulb{map_color, arrow, light->width * x, -ADDED_INTERVAL / 2.0};
    const auto is_occupied = [&](const TrafficLightLamp & lamp) {
      return std::hypot(lamp.bulb.x - bulb.x, lamp.bulb.z - bulb.z) < ADDED_INTERVAL * 0.9;
    };
    while (std::any_of(output.begin() + light->bulbs.size(), output.end(), is_occupied)) {
      bulb.z -= ADDED_INTERVAL;
    }
    output.push_back({bulb, true, color});
  }
  return output;
}

void TrafficLightShapes::log(
  const rerun::RecordingStream & stream, const std::string & entity_path) const
{
  const Vector origin =
    signals_.empty() ? Vector(0.0, 0.0, 0.0) : signals_.begin()->second.first->origin;

  MeshBuilder mesh(origin);
  for (const auto & [id, light] : signals_) {
    add_light(*light.first, lamps(id), mesh);
  }
  stream.log(
    entity_path, mesh.build(),
    rerun::InstancePoses3D().with_translations(rerun::components::Translation3D(
      static_cast<float>(origin.x()), static_cast<float>(origin.y()),
      static_cast<float>(origin.z()))));
}
}  // namespace awviz_plugin
