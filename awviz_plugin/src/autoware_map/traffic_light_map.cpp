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

#include "awviz_plugin/autoware_map/traffic_light_map.hpp"

#include <autoware_lanelet2_extension/regulatory_elements/autoware_traffic_light.hpp>

#include <autoware_perception_msgs/msg/traffic_light_element.hpp>

#include <algorithm>
#include <cmath>
#include <iterator>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

namespace awviz_plugin
{
namespace
{
using Element = autoware_perception_msgs::msg::TrafficLightElement;

/**
 * @brief Convert the color in the map to the one defined in `TrafficLightElement`.
 */
uint8_t to_color(const std::string & color)
{
  static const std::unordered_map<std::string, uint8_t> colors{
    {"red", Element::RED},
    {"yellow", Element::AMBER},
    {"green", Element::GREEN},
    {"white", Element::WHITE}};
  const auto it = colors.find(color);
  return it == colors.end() ? Element::UNKNOWN : it->second;
}

/**
 * @brief Convert the arrow in the map to the shape defined in `TrafficLightElement`.
 */
uint8_t to_shape(const std::string & arrow)
{
  // Both `up` and `straight` are used in maps
  static const std::unordered_map<std::string, uint8_t> shapes{
    {"", Element::CIRCLE},
    {"none", Element::CIRCLE},
    {"circle", Element::CIRCLE},
    {"left", Element::LEFT_ARROW},
    {"right", Element::RIGHT_ARROW},
    {"up", Element::UP_ARROW},
    {"straight", Element::UP_ARROW},
    {"up_left", Element::UP_LEFT_ARROW},
    {"up_right", Element::UP_RIGHT_ARROW},
    {"down", Element::DOWN_ARROW},
    {"down_left", Element::DOWN_LEFT_ARROW},
    {"down_right", Element::DOWN_RIGHT_ARROW},
    {"cross", Element::CROSS}};
  const auto it = shapes.find(arrow);
  return it == shapes.end() ? Element::UNKNOWN : it->second;
}

/**
 * @brief Return the housing of the traffic light without bulbs.
 */
std::optional<TrafficLight> convert_housing(const lanelet::ConstLineStringOrPolygon3d & primitive)
{
  std::vector<lanelet::BasicPoint3d> points;
  if (const auto line = primitive.lineString()) {
    // The line string is the bottom edge from the left to the right
    if (!line->empty()) {
      points = {line->front().basicPoint(), line->back().basicPoint()};
    }
  } else if (const auto polygon = primitive.polygon()) {
    for (const auto & point : *polygon) {
      points.push_back(point.basicPoint());
    }
  }
  if (points.empty()) {
    return std::nullopt;
  }

  TrafficLight light;
  const auto & attributes = primitive.attributes();
  const auto subtype = attributes.find("subtype");
  light.is_pedestrian = subtype != attributes.end() && subtype->second.value() == "red_green";
  light.width = light.is_pedestrian ? 0.45 : 1.25;
  light.height = light.is_pedestrian ? 0.85 : 0.45;
  light.right = lanelet::BasicPoint3d(1.0, 0.0, 0.0);

  // The other end is the farthest point in the horizontal direction
  const auto & start = points.front();
  double max_distance = 1e-3;
  double min_z = start.z();
  double max_z = start.z();
  for (const auto & point : points) {
    const lanelet::BasicPoint3d diff(point.x() - start.x(), point.y() - start.y(), 0.0);
    if (diff.norm() > max_distance) {
      max_distance = diff.norm();
      light.width = max_distance;
      light.right = diff / max_distance;
    }
    min_z = std::min(min_z, point.z());
    max_z = std::max(max_z, point.z());
  }
  light.origin = lanelet::BasicPoint3d(start.x(), start.y(), min_z);

  double height = max_z - min_z;
  if (const auto it = attributes.find("height"); it != attributes.end()) {
    height = it->second.asDouble().value_or(0.0);
  } else if (!primitive.isPolygon()) {
    height = 0.0;
  }
  if (std::isfinite(height) && height > 1e-3) {
    light.height = height;
  }
  return light;
}

/**
 * @brief Set the bulbs at the standard positions in Japan.
 */
void set_standard_bulbs(TrafficLight & light)
{
  const auto w = light.width;
  const auto h = light.height;
  if (light.is_pedestrian) {
    light.bulbs = {
      {Element::RED, Element::CIRCLE, w / 2.0, h * 0.71},
      {Element::GREEN, Element::CIRCLE, w / 2.0, h * 0.29}};
  } else if (w >= h) {
    light.bulbs = {
      {Element::GREEN, Element::CIRCLE, w * 0.18, h / 2.0},
      {Element::AMBER, Element::CIRCLE, w * 0.5, h / 2.0},
      {Element::RED, Element::CIRCLE, w * 0.82, h / 2.0}};
  } else {
    light.bulbs = {
      {Element::RED, Element::CIRCLE, w / 2.0, h * 0.82},
      {Element::AMBER, Element::CIRCLE, w / 2.0, h * 0.5},
      {Element::GREEN, Element::CIRCLE, w / 2.0, h * 0.18}};
  }
}

/**
 * @brief Add bulbs to the nearest traffic light in the group.
 * @note `traffic_light_id` of bulbs is not used, because it is invalid in some maps.
 */
void add_bulbs(const lanelet::ConstLineString3d & bulbs, std::vector<TrafficLight> & lights)
{
  if (bulbs.empty() || lights.empty()) {
    return;
  }
  const auto distance = [&](const TrafficLight & light) {
    const lanelet::BasicPoint3d up(0.0, 0.0, light.height / 2.0);
    const lanelet::BasicPoint3d center = light.origin + light.right * (light.width / 2.0) + up;
    return (bulbs.front().basicPoint() - center).norm();
  };
  auto & light = *std::min_element(
    lights.begin(), lights.end(),
    [&](const auto & a, const auto & b) { return distance(a) < distance(b); });

  for (const auto & bulb : bulbs) {
    const lanelet::BasicPoint3d diff = bulb.basicPoint() - light.origin;
    light.bulbs.push_back(
      {to_color(bulb.attributeOr("color", std::string())),
       to_shape(bulb.attributeOr("arrow", std::string())), diff.dot(light.right), diff.z()});
  }
}

/**
 * @brief Fit the housing to the circle bulbs, because they are out of the housing in some maps.
 * Arrows are out of the fitted housing.
 */
void fit_housing(TrafficLight & light)
{
  constexpr double MARGIN = 0.225;         // Distance from centers of bulbs to the edge [m]
  constexpr double ARROW_INTERVAL = 0.42;  // Distance from circles to arrows [m]

  std::vector<LightBulb> circles;
  std::copy_if(
    light.bulbs.begin(), light.bulbs.end(), std::back_inserter(circles),
    [](const auto & bulb) { return bulb.shape == Element::CIRCLE; });
  if (circles.size() < 2) {
    return;
  }

  const auto [min_x, max_x] = std::minmax_element(
    circles.begin(), circles.end(), [](const auto & a, const auto & b) { return a.x < b.x; });
  const auto [min_z, max_z] = std::minmax_element(
    circles.begin(), circles.end(), [](const auto & a, const auto & b) { return a.z < b.z; });
  const auto left = min_x->x - MARGIN;
  const auto bottom = min_z->z - MARGIN;
  light.width = max_x->x - min_x->x + 2.0 * MARGIN;
  light.height = max_z->z - min_z->z + 2.0 * MARGIN;
  light.origin += light.right * left + lanelet::BasicPoint3d(0.0, 0.0, bottom);

  for (auto & bulb : light.bulbs) {
    // Some maps have arrows at the same position as circles
    const bool is_overlapped =
      bulb.shape != Element::CIRCLE &&
      std::any_of(circles.begin(), circles.end(), [&](const auto & circle) {
        return std::hypot(circle.x - bulb.x, circle.z - bulb.z) < MARGIN;
      });
    if (is_overlapped) {
      bulb.z = min_z->z - ARROW_INTERVAL;
    }
    bulb.x -= left;
    bulb.z -= bottom;
  }
}

/**
 * @brief Set traffic lights of crosswalks as ones for pedestrians, and turn them to the crosswalk.
 * @note Some maps don't have the subtype for pedestrians, or have the opposite direction.
 */
void set_pedestrian_lights(
  const lanelet::LaneletMap & lanelet_map, std::unordered_map<int64_t, TrafficLight> & lights)
{
  std::set<int64_t> done;
  for (const auto & lanelet : lanelet_map.laneletLayer) {
    if (lanelet.attributeOr("subtype", std::string()) != "crosswalk") {
      continue;
    }

    lanelet::BasicPoint3d crosswalk(0.0, 0.0, 0.0);
    double num_points = 0.0;
    for (const auto & bound : {lanelet.leftBound(), lanelet.rightBound()}) {
      for (const auto & point : bound) {
        crosswalk += point.basicPoint();
        num_points += 1.0;
      }
    }

    const auto elements =
      lanelet.regulatoryElementsAs<const lanelet::autoware::AutowareTrafficLight>();
    for (const auto & element : elements) {
      for (const auto & primitive : element->trafficLights()) {
        const auto & attributes = primitive.attributes();
        const auto subtype = attributes.find("subtype");
        const bool is_vehicle =
          subtype != attributes.end() && subtype->second.value() == "red_yellow_green";
        const auto it = lights.find(primitive.id());
        if (is_vehicle || it == lights.end() || !done.insert(primitive.id()).second) {
          continue;
        }

        auto & light = it->second;
        light.is_pedestrian = true;
        if (num_points < 1.0) {
          continue;
        }
        const lanelet::BasicPoint3d front(light.right.y(), -light.right.x(), 0.0);
        const lanelet::BasicPoint3d center = light.origin + light.right * (light.width / 2.0);
        if ((crosswalk / num_points - center).dot(front) < 0.0) {
          light.origin += light.right * light.width;
          light.right = -light.right;
          for (auto & bulb : light.bulbs) {
            bulb.x = light.width - bulb.x;
          }
        }
      }
    }
  }
}

std::mutex shared_map_mutex;
std::shared_ptr<const TrafficLightMap> shared_map;
}  // namespace

TrafficLightMap convert_traffic_lights(
  const lanelet::LaneletMap & lanelet_map, const std::string & frame_id)
{
  TrafficLightMap output;
  output.frame_id = frame_id;

  for (const auto & element : lanelet_map.regulatoryElementLayer) {
    const auto traffic_light =
      std::dynamic_pointer_cast<const lanelet::autoware::AutowareTrafficLight>(element);
    if (!traffic_light) {
      continue;
    }

    std::vector<int64_t> ids;
    std::vector<TrafficLight> lights;
    for (const auto & primitive : traffic_light->trafficLights()) {
      if (auto light = convert_housing(primitive)) {
        ids.push_back(primitive.id());
        lights.push_back(std::move(light.value()));
      }
    }
    for (const auto & bulbs : traffic_light->lightBulbs()) {
      add_bulbs(bulbs, lights);
    }

    // Groups can share the same traffic light, and some of them may not have bulbs
    for (size_t i = 0; i < ids.size(); ++i) {
      auto & light = output.lights.try_emplace(ids[i], lights[i]).first->second;
      if (light.bulbs.empty()) {
        light.bulbs = lights[i].bulbs;
      }
    }
    output.groups.emplace(traffic_light->id(), std::move(ids));
  }

  set_pedestrian_lights(lanelet_map, output.lights);

  for (auto & [id, light] : output.lights) {
    if (light.bulbs.empty()) {
      set_standard_bulbs(light);
    } else {
      fit_housing(light);
    }
  }
  return output;
}

void set_traffic_light_map(std::shared_ptr<const TrafficLightMap> map)
{
  std::lock_guard<std::mutex> lock(shared_map_mutex);
  shared_map = std::move(map);
}

std::shared_ptr<const TrafficLightMap> get_traffic_light_map()
{
  std::lock_guard<std::mutex> lock(shared_map_mutex);
  return shared_map;
}
}  // namespace awviz_plugin
