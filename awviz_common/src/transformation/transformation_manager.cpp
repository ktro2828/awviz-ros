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

#include <memory>
#include <utility>

namespace awviz_common
{
TransformationManager::TransformationManager(
  rclcpp::Node::SharedPtr node, std::shared_ptr<rerun::RecordingStream> stream)
: node_(std::move(node)), frame_logger_(std::make_shared<FrameLogger>(std::move(stream)))
{
  // NOTE: The depth is large not to drop transforms while other callbacks are running.
  tf_sub_ = node_->create_subscription<tf2_msgs::msg::TFMessage>(
    "/tf", rclcpp::QoS(1000),
    [this](const tf2_msgs::msg::TFMessage::ConstSharedPtr msg) { log_message(*msg, false); });
  tf_static_sub_ = node_->create_subscription<tf2_msgs::msg::TFMessage>(
    "/tf_static", rclcpp::QoS(100).transient_local(),
    [this](const tf2_msgs::msg::TFMessage::ConstSharedPtr msg) { log_message(*msg, true); });
}

void TransformationManager::log_message(const tf2_msgs::msg::TFMessage & msg, bool is_static)
{
  for (const auto & transform : msg.transforms) {
    if (!frame_logger_->log_transform(transform, is_static)) {
      RCLCPP_WARN_STREAM_THROTTLE(
        node_->get_logger(), *node_->get_clock(), 5000,
        "Ignored invalid transform: " << transform.header.frame_id << " -> "
                                      << transform.child_frame_id);
    }
  }
}
}  // namespace awviz_common
