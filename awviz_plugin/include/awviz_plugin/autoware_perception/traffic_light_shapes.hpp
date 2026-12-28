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

#ifndef AWVIZ_PLUGIN__AUTOWARE_PERCEPTION__TRAFFIC_LIGHT_SHAPES_HPP_
#define AWVIZ_PLUGIN__AUTOWARE_PERCEPTION__TRAFFIC_LIGHT_SHAPES_HPP_

#include "awviz_plugin/autoware_map/traffic_light_map.hpp"
#include "awviz_plugin/autoware_perception/traffic_light_mesh.hpp"

#include <rerun.hpp>

#include <autoware_perception_msgs/msg/traffic_light_element.hpp>
#include <autoware_perception_msgs/msg/traffic_signal_element.hpp>

#include <cstdint>
#include <map>
#include <set>
#include <string>
#include <tuple>
#include <vector>

namespace awviz_plugin
{
/**
 * @brief Signal of a traffic light.
 */
struct TrafficLightSignal
{
  uint8_t color;  //!< Color defined in `TrafficLightElement`.
  uint8_t shape;  //!< Shape defined in `TrafficLightElement`.

  bool operator<(const TrafficLightSignal & other) const
  {
    return std::tie(color, shape) < std::tie(other.color, other.shape);
  }
};

/**
 * @brief Traffic lights which look like Japanese ones.
 *
 * `TrafficSignalElement` and `TrafficLightElement` have the same fields and constants.
 */
class TrafficLightShapes
{
public:
  /**
   * @brief Add signals of a group. Signals of groups sharing the same traffic light are merged.
   * @param map Traffic lights in the map. It must outlive this object.
   * @param group_id ID of the group.
   * @param elements Signals of the group.
   * @return Return false if the group is not found in the map.
   */
  template <typename ElementT>
  bool add(const TrafficLightMap & map, int64_t group_id, const std::vector<ElementT> & elements)
  {
    const auto group = map.groups.find(group_id);
    if (group == map.groups.end()) {
      return false;
    }
    for (const auto id : group->second) {
      auto & [light, signals] = lights_[id];
      light = &map.lights.at(id);
      for (const auto & element : elements) {
        if (element.status == ElementT::SOLID_OFF || element.color == ElementT::UNKNOWN) {
          continue;
        }
        // Signals are displayed as circles if the shape is unknown
        const bool is_unknown_shape = element.shape == ElementT::UNKNOWN;
        signals.insert({element.color, is_unknown_shape ? ElementT::CIRCLE : element.shape});
      }
    }
    return true;
  }

  /**
   * @brief Return lamps of the traffic light. Lamps are added below the housing if there is no lamp
   * for the signal in the map.
   * @param light_id ID of the traffic light.
   */
  std::vector<TrafficLightLamp> lamps(int64_t light_id) const;

  /**
   * @brief Log the traffic lights. Ones logged before are cleared.
   */
  void log(const rerun::RecordingStream & stream, const std::string & entity_path) const;

private:
  /**
   * @brief Traffic light in the map and its signals.
   */
  struct SignaledLight
  {
    const TrafficLight * light;
    std::set<TrafficLightSignal> signals;
  };

  std::map<int64_t, SignaledLight> lights_;  //!< Key is the ID of the traffic light.
};
}  // namespace awviz_plugin

#endif  // AWVIZ_PLUGIN__AUTOWARE_PERCEPTION__TRAFFIC_LIGHT_SHAPES_HPP_
