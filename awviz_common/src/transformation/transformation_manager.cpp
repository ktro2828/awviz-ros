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

#include "awviz_common/transformation/transformation_manager.hpp"

#include <rclcpp/logging.hpp>

#include <exception>
#include <memory>
#include <string>
#include <utility>

namespace awviz_common
{
TransformationManager::TransformationManager(std::shared_ptr<rerun::RecordingStream> stream)
: frame_logger_(std::make_shared<FrameLogger>(std::move(stream)))
{
}

bool TransformationManager::is_tf_topic(const std::string & topic)
{
  return topic == TF_TOPIC || topic == TF_STATIC_TOPIC;
}

rclcpp::QoS TransformationManager::qos(bool is_static)
{
  // NOTE: The depth is large not to drop transforms while other callbacks are running.
  return is_static ? rclcpp::QoS(100).transient_local() : rclcpp::QoS(1000);
}

void TransformationManager::handle(const rclcpp::SerializedMessage & msg, bool is_static)
{
  const auto logger = rclcpp::get_logger("awviz");

  tf2_msgs::msg::TFMessage deserialized;
  try {
    serialization_.deserialize_message(&msg, &deserialized);
  } catch (const std::exception & e) {
    RCLCPP_ERROR_STREAM(logger, "Failed to read transforms: " << e.what());
    return;
  }

  for (const auto & transform : deserialized.transforms) {
    bool is_logged = false;
    try {
      is_logged = frame_logger_->log_transform(transform, is_static);
    } catch (const std::exception &) {
      // The stamp is invalid, e.g. negative.
    }
    if (!is_logged) {
      RCLCPP_WARN_STREAM_THROTTLE(
        logger, clock_, 5000,
        "Ignored invalid transform: " << transform.header.frame_id << " -> "
                                      << transform.child_frame_id);
    }
  }
}
}  // namespace awviz_common
