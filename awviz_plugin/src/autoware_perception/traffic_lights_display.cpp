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

#include "awviz_plugin/autoware_perception/traffic_lights_display.hpp"

namespace awviz_plugin
{
size_t TrafficSignalArrayDisplay::add_signals(
  const autoware_perception_msgs::msg::TrafficSignalArray & msg, const TrafficLightMap & map,
  TrafficLightShapes & shapes) const
{
  size_t num_unknown = 0;
  for (const auto & signal : msg.signals) {
    if (!shapes.add(map, signal.traffic_signal_id, signal.elements)) {
      ++num_unknown;
    }
  }
  return num_unknown;
}

size_t TrafficLightGroupArrayDisplay::add_signals(
  const autoware_perception_msgs::msg::TrafficLightGroupArray & msg, const TrafficLightMap & map,
  TrafficLightShapes & shapes) const
{
  size_t num_unknown = 0;
  for (const auto & signal : msg.traffic_light_groups) {
    if (!shapes.add(map, signal.traffic_light_group_id, signal.elements)) {
      ++num_unknown;
    }
  }
  return num_unknown;
}
}  // namespace awviz_plugin

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(awviz_plugin::TrafficSignalArrayDisplay, awviz_common::Display);
PLUGINLIB_EXPORT_CLASS(awviz_plugin::TrafficLightGroupArrayDisplay, awviz_common::Display);
