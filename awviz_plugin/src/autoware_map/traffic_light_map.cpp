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
using lanelet::BasicPoint3d;
using lanelet::autoware::AutowareTrafficLight;

constexpr double MIN_LENGTH = 1e-3;  //!< Minimum length regarded as valid [m].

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
 * @brief Return the subtype of the traffic light, or an empty string if it is not specified.
 */
std::string get_subtype(const lanelet::ConstLineStringOrPolygon3d & primitive)
{
  const auto it = primitive.attributes().find("subtype");
  return it == primitive.attributes().end() ? "" : it->second.value();
}

/**
 * @brief Return the points of the traffic light. The first one is the left bottom.
 */
std::vector<BasicPoint3d> get_points(const lanelet::ConstLineStringOrPolygon3d & primitive)
{
  std::vector<BasicPoint3d> points;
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
  return points;
}

/**
 * @brief Return the height of the traffic light, or std::nullopt if it is not valid.
 */
std::optional<double> get_height(
  const lanelet::ConstLineStringOrPolygon3d & primitive, const std::vector<BasicPoint3d> & points)
{
  double height = 0.0;
  const auto it = primitive.attributes().find("height");
  if (it != primitive.attributes().end()) {
    height = it->second.asDouble().value_or(0.0);
  } else if (primitive.isPolygon()) {
    const auto [bottom, top] = std::minmax_element(
      points.begin(), points.end(), [](const auto & a, const auto & b) { return a.z() < b.z(); });
    height = top->z() - bottom->z();
  }
  return std::isfinite(height) && height > MIN_LENGTH ? std::make_optional(height) : std::nullopt;
}

/**
 * @brief Convert the traffic light in the map without bulbs.
 */
std::optional<TrafficLight> convert_housing(const lanelet::ConstLineStringOrPolygon3d & primitive)
{
  const auto points = get_points(primitive);
  if (points.empty()) {
    return std::nullopt;
  }

  // Use the standard size and direction unless the map has valid ones
  TrafficLight light;
  light.is_pedestrian = get_subtype(primitive) == "red_green";
  light.width = light.is_pedestrian ? 0.45 : 1.25;
  light.height = get_height(primitive, points).value_or(light.is_pedestrian ? 0.85 : 0.45);
  light.right = BasicPoint3d(1.0, 0.0, 0.0);
  light.origin = points.front();

  // The right end is the farthest point in the horizontal direction
  double max_distance = MIN_LENGTH;
  for (const auto & point : points) {
    BasicPoint3d diff = point - points.front();
    diff.z() = 0.0;
    if (diff.norm() > max_distance) {
      max_distance = diff.norm();
      light.width = max_distance;
      light.right = diff / max_distance;
    }
    light.origin.z() = std::min(light.origin.z(), point.z());
  }
  return light;
}

/**
 * @brief Return the bulbs at the standard positions in Japan.
 */
std::vector<LightBulb> create_standard_bulbs(const TrafficLight & light)
{
  const auto w = light.width;
  const auto h = light.height;
  if (light.is_pedestrian) {
    return {
      {Element::RED, Element::CIRCLE, w * 0.5, h * 0.71},
      {Element::GREEN, Element::CIRCLE, w * 0.5, h * 0.29}};
  }
  if (w >= h) {
    return {
      {Element::GREEN, Element::CIRCLE, w * 0.18, h * 0.5},
      {Element::AMBER, Element::CIRCLE, w * 0.5, h * 0.5},
      {Element::RED, Element::CIRCLE, w * 0.82, h * 0.5}};
  }
  return {
    {Element::RED, Element::CIRCLE, w * 0.5, h * 0.82},
    {Element::AMBER, Element::CIRCLE, w * 0.5, h * 0.5},
    {Element::GREEN, Element::CIRCLE, w * 0.5, h * 0.18}};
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
    return (bulbs.front().basicPoint() - light.center()).norm();
  };
  auto & light = *std::min_element(
    lights.begin(), lights.end(),
    [&](const auto & a, const auto & b) { return distance(a) < distance(b); });

  for (const auto & bulb : bulbs) {
    const BasicPoint3d diff = bulb.basicPoint() - light.origin;
    const auto color = to_color(bulb.attributeOr("color", std::string()));
    const auto shape = to_shape(bulb.attributeOr("arrow", std::string()));
    light.bulbs.push_back({color, shape, diff.dot(light.right), diff.z()});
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
    [](const auto & bulb) { return bulb.is_circle(); });
  if (circles.size() < 2) {
    return;
  }

  // Some maps have arrows at the same position as circles. Move them below the circles.
  const auto [lowest, highest] = std::minmax_element(
    circles.begin(), circles.end(), [](const auto & a, const auto & b) { return a.z < b.z; });
  for (auto & bulb : light.bulbs) {
    const auto is_overlapped = [&bulb](const LightBulb & circle) {
      return std::hypot(circle.x - bulb.x, circle.z - bulb.z) < MARGIN;
    };
    if (!bulb.is_circle() && std::any_of(circles.begin(), circles.end(), is_overlapped)) {
      bulb.z = lowest->z - ARROW_INTERVAL;
    }
  }

  const auto [leftmost, rightmost] = std::minmax_element(
    circles.begin(), circles.end(), [](const auto & a, const auto & b) { return a.x < b.x; });
  const double left = leftmost->x - MARGIN;
  const double bottom = lowest->z - MARGIN;
  light.width = rightmost->x - leftmost->x + 2.0 * MARGIN;
  light.height = highest->z - lowest->z + 2.0 * MARGIN;
  light.origin += light.right * left + BasicPoint3d(0.0, 0.0, bottom);

  // Positions of bulbs are relative to the housing
  for (auto & bulb : light.bulbs) {
    bulb.x -= left;
    bulb.z -= bottom;
  }
}

/**
 * @brief Return the center of the lanelet, or std::nullopt if it doesn't have points.
 */
std::optional<BasicPoint3d> get_center(const lanelet::ConstLanelet & lanelet)
{
  BasicPoint3d sum(0.0, 0.0, 0.0);
  size_t num_points = 0;
  for (const auto & bound : {lanelet.leftBound(), lanelet.rightBound()}) {
    for (const auto & point : bound) {
      sum += point.basicPoint();
      ++num_points;
    }
  }
  if (num_points == 0) {
    return std::nullopt;
  }
  return sum / static_cast<double>(num_points);
}

/**
 * @brief Return IDs of traffic lights of the crosswalk except for ones for vehicles.
 */
std::vector<int64_t> get_crosswalk_light_ids(const lanelet::ConstLanelet & crosswalk)
{
  std::vector<int64_t> ids;
  for (const auto & element : crosswalk.regulatoryElementsAs<const AutowareTrafficLight>()) {
    for (const auto & primitive : element->trafficLights()) {
      if (get_subtype(primitive) != "red_yellow_green") {
        ids.push_back(primitive.id());
      }
    }
  }
  return ids;
}

/**
 * @brief Set traffic lights of crosswalks as ones for pedestrians, and turn them to the crosswalk.
 * @note Some maps don't have the subtype for pedestrians, or have the opposite direction.
 */
void set_pedestrian_lights(
  const lanelet::LaneletMap & lanelet_map, std::unordered_map<int64_t, TrafficLight> & lights)
{
  std::set<int64_t> done;  // Use the first crosswalk if some of them share the same traffic light
  for (const auto & lanelet : lanelet_map.laneletLayer) {
    if (lanelet.attributeOr("subtype", std::string()) != "crosswalk") {
      continue;
    }

    const auto crosswalk_center = get_center(lanelet);
    for (const auto id : get_crosswalk_light_ids(lanelet)) {
      const auto it = lights.find(id);
      if (it == lights.end() || !done.insert(id).second) {
        continue;
      }
      auto & light = it->second;
      light.is_pedestrian = true;
      if (
        crosswalk_center && (crosswalk_center.value() - light.center()).dot(light.front()) < 0.0) {
        light.turn_around();
      }
    }
  }
}

/**
 * @brief Add traffic lights of the regulatory element to the map.
 */
void add_group(const AutowareTrafficLight & element, TrafficLightMap & map)
{
  std::vector<int64_t> ids;
  std::vector<TrafficLight> lights;
  for (const auto & primitive : element.trafficLights()) {
    if (const auto light = convert_housing(primitive)) {
      ids.push_back(primitive.id());
      lights.push_back(light.value());
    }
  }
  for (const auto & bulbs : element.lightBulbs()) {
    add_bulbs(bulbs, lights);
  }

  // Groups can share the same traffic light, and some of them may not have bulbs
  for (size_t i = 0; i < ids.size(); ++i) {
    auto & light = map.lights.try_emplace(ids[i], lights[i]).first->second;
    if (light.bulbs.empty()) {
      light.bulbs = lights[i].bulbs;
    }
  }
  map.groups.emplace(element.id(), std::move(ids));
}

std::mutex shared_map_mutex;
std::shared_ptr<const TrafficLightMap> shared_map;
}  // namespace

void TrafficLight::turn_around()
{
  origin += right * width;
  right = -right;
  for (auto & bulb : bulbs) {
    bulb.x = width - bulb.x;
  }
}

TrafficLightMap convert_traffic_lights(
  const lanelet::LaneletMap & lanelet_map, const std::string & frame_id)
{
  TrafficLightMap output;
  output.frame_id = frame_id;

  for (const auto & element : lanelet_map.regulatoryElementLayer) {
    if (const auto group = std::dynamic_pointer_cast<const AutowareTrafficLight>(element)) {
      add_group(*group, output);
    }
  }
  set_pedestrian_lights(lanelet_map, output.lights);

  for (auto & [id, light] : output.lights) {
    if (light.bulbs.empty()) {
      light.bulbs = create_standard_bulbs(light);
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
