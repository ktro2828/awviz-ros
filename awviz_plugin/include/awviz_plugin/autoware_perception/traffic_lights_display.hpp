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

#ifndef AWVIZ_PLUGIN__AUTOWARE_PERCEPTION__TRAFFIC_LIGHTS_DISPLAY_HPP_
#define AWVIZ_PLUGIN__AUTOWARE_PERCEPTION__TRAFFIC_LIGHTS_DISPLAY_HPP_

#include "awviz_plugin/autoware_map/traffic_light_map.hpp"
#include "awviz_plugin/autoware_perception/traffic_light_shapes.hpp"

#include <awviz_common/display.hpp>

#include <autoware_perception_msgs/msg/traffic_light_group_array.hpp>
#include <autoware_perception_msgs/msg/traffic_signal_array.hpp>

#include <string>

namespace awviz_plugin
{
/**
 * @brief Base class of display plugins for signals of traffic lights.
 *
 * Messages have only the IDs of traffic lights, so that their positions are taken from the vector
 * map received by `LaneletDisplay`. Signals are not displayed until the map is received.
 */
template <typename MsgT>
class BaseTrafficLightsDisplay : public awviz_common::RosTopicDisplay<MsgT>
{
protected:
  void log_message(typename MsgT::ConstSharedPtr msg) override
  {
    this->log_timestamp(rclcpp::Time(msg->stamp));

    const auto map = get_traffic_light_map();
    if (!map) {
      warn_once("Signals are not displayed until the vector map is received");
      return;
    }

    const auto entity_path = this->entity_in_frame(map->frame_id);
    if (!entity_path) {
      this->log_warning_for_missing_entity(map->frame_id);
      return;
    }

    TrafficLightShapes shapes;
    const auto num_unknown = add_signals(*msg, *map, shapes);
    if (num_unknown > 0) {
      warn_once("Some traffic lights are not found in the vector map");
    }
    shapes.log(*this->stream_, entity_path.value());
  }

  /**
   * @brief Add signals in the message to the shapes.
   * @return Number of traffic lights which are not found in the map.
   */
  virtual size_t add_signals(
    const MsgT & msg, const TrafficLightMap & map, TrafficLightShapes & shapes) const = 0;

private:
  /**
   * @brief Log the warning if it is different from the last one, because signals are received at a
   * high frequency.
   */
  void warn_once(const std::string & message)
  {
    if (message != last_warning_) {
      this->log_warning_text(message);
      last_warning_ = message;
    }
  }

  std::string last_warning_;  //!< Last warning.
};

/**
 * @brief A display plugin for `autoware_perception_msgs::msg::TrafficSignalArray`.
 */
class TrafficSignalArrayDisplay
: public BaseTrafficLightsDisplay<autoware_perception_msgs::msg::TrafficSignalArray>
{
protected:
  size_t add_signals(
    const autoware_perception_msgs::msg::TrafficSignalArray & msg, const TrafficLightMap & map,
    TrafficLightShapes & shapes) const override;
};

/**
 * @brief A display plugin for `autoware_perception_msgs::msg::TrafficLightGroupArray`.
 */
class TrafficLightGroupArrayDisplay
: public BaseTrafficLightsDisplay<autoware_perception_msgs::msg::TrafficLightGroupArray>
{
protected:
  size_t add_signals(
    const autoware_perception_msgs::msg::TrafficLightGroupArray & msg, const TrafficLightMap & map,
    TrafficLightShapes & shapes) const override;
};
}  // namespace awviz_plugin

#endif  // AWVIZ_PLUGIN__AUTOWARE_PERCEPTION__TRAFFIC_LIGHTS_DISPLAY_HPP_
