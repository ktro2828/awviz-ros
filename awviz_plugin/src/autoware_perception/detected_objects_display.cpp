// Copyright 2024 Kotaro Uetake.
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

#include "awviz_plugin/autoware_perception/detected_objects_display.hpp"

#include "awviz_plugin/autoware_perception/object_shapes.hpp"

#include <autoware/object_recognition_utils/object_classification.hpp>
#include <rerun.hpp>

namespace awviz_plugin
{
DetectedObjectsDisplay::DetectedObjectsDisplay()
: awviz_common::RosTopicDisplay<autoware_perception_msgs::msg::DetectedObjects>()
{
}

void DetectedObjectsDisplay::log_message(
  autoware_perception_msgs::msg::DetectedObjects::ConstSharedPtr msg)
{
  log_timestamp(rclcpp::Time(msg->header.stamp.sec, msg->header.stamp.nanosec));

  const auto entity_path = resolve_entity_path(msg->header.frame_id);
  if (!entity_path) {
    log_warning_for_missing_entity(msg->header.frame_id);
    return;
  }

  ObjectShapes shapes;
  for (const auto & object : msg->objects) {
    shapes.add(
      object.kinematics.pose_with_covariance.pose, object.shape,
      autoware::object_recognition_utils::getHighestProbLabel(object.classification));
  }
  shapes.log(*stream_, entity_path.value());
}
}  // namespace awviz_plugin

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(awviz_plugin::DetectedObjectsDisplay, awviz_common::Display);
