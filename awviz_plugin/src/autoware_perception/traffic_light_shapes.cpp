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
#include <cmath>
#include <string>
#include <vector>

namespace awviz_plugin
{
namespace
{
using Element = autoware_perception_msgs::msg::TrafficLightElement;

constexpr double ADDED_INTERVAL = 0.42;  //!< Interval of lamps added below the housing [m].

/**
 * @brief Return the horizontal position of a lamp added below the housing as a ratio to its width.
 * Left and right arrows are placed at each side.
 */
double to_added_position(uint8_t shape)
{
  switch (shape) {
    case Element::LEFT_ARROW:
    case Element::UP_LEFT_ARROW:
    case Element::DOWN_LEFT_ARROW:
      return 0.18;
    case Element::RIGHT_ARROW:
    case Element::UP_RIGHT_ARROW:
    case Element::DOWN_RIGHT_ARROW:
      return 0.82;
    default:
      return 0.5;
  }
}

/**
 * @brief Light lamps for the signal.
 * @return Return false if there is no lamp for the signal.
 */
bool light_lamps(const TrafficLightSignal & signal, std::vector<TrafficLightLamp> & lamps)
{
  bool is_found = false;
  for (auto & lamp : lamps) {
    // Arrows are distinguished only by the direction in the same way as RViz
    const bool is_same_color = !lamp.bulb.is_circle() || lamp.bulb.color == signal.color;
    if (lamp.bulb.shape == signal.shape && is_same_color) {
      lamp.is_lit = true;
      lamp.color = signal.color;
      is_found = true;
    }
  }
  return is_found;
}

/**
 * @brief Create a lit lamp below the housing without overlapping with the other added lamps.
 */
TrafficLightLamp create_added_lamp(
  const TrafficLightSignal & signal, const TrafficLight & light,
  const std::vector<TrafficLightLamp> & added_lamps)
{
  LightBulb bulb{
    signal.color, signal.shape, light.width * to_added_position(signal.shape),
    -ADDED_INTERVAL / 2.0};
  const auto is_overlapped = [&bulb](const TrafficLightLamp & lamp) {
    return std::hypot(lamp.bulb.x - bulb.x, lamp.bulb.z - bulb.z) < ADDED_INTERVAL * 0.9;
  };
  while (std::any_of(added_lamps.begin(), added_lamps.end(), is_overlapped)) {
    bulb.z -= ADDED_INTERVAL;
  }
  return {bulb, true, signal.color};
}
}  // namespace

std::vector<TrafficLightLamp> TrafficLightShapes::lamps(int64_t light_id) const
{
  const auto it = lights_.find(light_id);
  if (it == lights_.end()) {
    return {};
  }
  const auto & [light, signals] = it->second;

  std::vector<TrafficLightLamp> lamps;
  for (const auto & bulb : light->bulbs) {
    lamps.push_back({bulb, false, Element::UNKNOWN});
  }

  std::vector<TrafficLightLamp> added_lamps;
  for (const auto & signal : signals) {
    if (!light_lamps(signal, lamps)) {
      added_lamps.push_back(create_added_lamp(signal, *light, added_lamps));
    }
  }
  lamps.insert(lamps.end(), added_lamps.begin(), added_lamps.end());
  return lamps;
}

void TrafficLightShapes::log(
  const rerun::RecordingStream & stream, const std::string & entity_path) const
{
  const auto origin =
    lights_.empty() ? lanelet::BasicPoint3d(0.0, 0.0, 0.0) : lights_.begin()->second.light->origin;

  TrafficLightMesh mesh(origin);
  for (const auto & [id, signaled_light] : lights_) {
    mesh.add(*signaled_light.light, lamps(id));
  }
  stream.log(
    entity_path, mesh.as_mesh(),
    rerun::InstancePoses3D().with_translations(rerun::components::Translation3D(
      static_cast<float>(origin.x()), static_cast<float>(origin.y()),
      static_cast<float>(origin.z()))));
}
}  // namespace awviz_plugin
