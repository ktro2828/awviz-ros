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

#include "awviz_common/visualization_manager.hpp"

#include <memory>
#include <optional>
#include <string>

namespace awviz_common
{
VisualizationManager::VisualizationManager(const std::shared_ptr<rerun::RecordingStream> & stream)
: stream_(stream),
  tf_manager_(std::make_unique<TransformationManager>(stream_)),
  display_spawner_(std::make_unique<DisplaySpawner>(stream_, tf_manager_->frame_logger()))
{
  stream_->log_static("/", rerun::ViewCoordinates::RIGHT_HAND_Z_UP);
}

std::optional<rclcpp::QoS> VisualizationManager::add_topic(
  const std::string & topic, const std::string & topic_type)
{
  if (TransformationManager::is_tf_topic(topic)) {
    return topic_type == TF_MESSAGE_TYPE
             ? std::make_optional(TransformationManager::qos(topic == TF_STATIC_TOPIC))
             : std::nullopt;
  }

  if (!display_registry_.contains(topic)) {
    display_registry_.set(topic, display_spawner_->spawn(topic, topic_type));
  }
  const auto display = display_registry_.get(topic);
  return display ? std::make_optional(display->qos()) : std::nullopt;
}

void VisualizationManager::handle(const std::string & topic, const rclcpp::SerializedMessage & msg)
{
  if (TransformationManager::is_tf_topic(topic)) {
    tf_manager_->handle(msg, topic == TF_STATIC_TOPIC);
  } else if (const auto display = display_registry_.get(topic)) {
    display->handle(msg);
  }
}
}  // namespace awviz_common
