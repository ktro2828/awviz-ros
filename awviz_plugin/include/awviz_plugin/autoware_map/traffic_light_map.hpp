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

#ifndef AWVIZ_PLUGIN__AUTOWARE_MAP__TRAFFIC_LIGHT_MAP_HPP_
#define AWVIZ_PLUGIN__AUTOWARE_MAP__TRAFFIC_LIGHT_MAP_HPP_

#include <autoware_perception_msgs/msg/traffic_light_element.hpp>

#include <lanelet2_core/LaneletMap.h>
#include <lanelet2_core/primitives/Point.h>

#include <cstdint>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

namespace awviz_plugin
{
/**
 * @brief Light bulb of a traffic light.
 */
struct LightBulb
{
  uint8_t color;  //!< Color defined in `TrafficLightElement`.
  uint8_t shape;  //!< Shape defined in `TrafficLightElement`.
  double x;       //!< Distance from the left end of the housing [m].
  double z;       //!< Height from the bottom of the housing [m].

  bool is_circle() const
  {
    return shape == autoware_perception_msgs::msg::TrafficLightElement::CIRCLE;
  }
};

/**
 * @brief Housing of a traffic light and its bulbs.
 */
struct TrafficLight
{
  lanelet::BasicPoint3d origin;  //!< Left bottom corner of the housing seen from the front.
  lanelet::BasicPoint3d right;   //!< Horizontal unit vector from the left to the right.
  double width;                  //!< Width of the housing [m].
  double height;                 //!< Height of the housing [m].
  bool is_pedestrian;            //!< Whether it is for pedestrians.
  std::vector<LightBulb> bulbs;  //!< Bulbs. The standard ones are set if the map doesn't have them.

  /**
   * @brief Return the horizontal unit vector to the front.
   */
  lanelet::BasicPoint3d front() const { return {right.y(), -right.x(), 0.0}; }

  /**
   * @brief Return the center of the housing.
   */
  lanelet::BasicPoint3d center() const
  {
    return origin + right * (width / 2.0) + lanelet::BasicPoint3d(0.0, 0.0, height / 2.0);
  }

  /**
   * @brief Turn the front to the opposite side without moving the housing and bulbs.
   */
  void turn_around();
};

/**
 * @brief Traffic lights in the vector map.
 */
struct TrafficLightMap
{
  std::string frame_id;                              //!< Frame ID of the map.
  std::unordered_map<int64_t, TrafficLight> lights;  //!< Key is the ID of the traffic light.

  //! IDs of traffic lights showing the same signal. Key is the regulatory element ID.
  std::unordered_map<int64_t, std::vector<int64_t>> groups;
};

/**
 * @brief Extract traffic lights from the lanelet map.
 * @param lanelet_map Lanelet map.
 * @param frame_id Frame ID of the map.
 */
TrafficLightMap convert_traffic_lights(
  const lanelet::LaneletMap & lanelet_map, const std::string & frame_id);

/**
 * @brief Share the traffic lights with other displays, because messages of signals have only IDs.
 * @param map Traffic lights in the latest vector map.
 */
void set_traffic_light_map(std::shared_ptr<const TrafficLightMap> map);

/**
 * @brief Return the shared traffic lights, or nullptr if the vector map has not been received.
 */
std::shared_ptr<const TrafficLightMap> get_traffic_light_map();
}  // namespace awviz_plugin

#endif  // AWVIZ_PLUGIN__AUTOWARE_MAP__TRAFFIC_LIGHT_MAP_HPP_
