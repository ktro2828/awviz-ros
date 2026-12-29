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

#include "awviz_common/ros_subscriber.hpp"

#include <chrono>
#include <exception>
#include <memory>
#include <string>
#include <utility>

namespace awviz_common
{
RosSubscriber::RosSubscriber(
  rclcpp::Node::SharedPtr node, std::shared_ptr<VisualizationManager> manager)
: node_(std::move(node)),
  manager_(std::move(manager)),
  topic_scanner_(std::make_unique<TopicScanner>(node_))
{
  using std::chrono_literals::operator""ms;

  // Subscribe transforms without waiting for their publishers not to miss the first ones.
  for (const auto topic : {TF_TOPIC, TF_STATIC_TOPIC}) {
    topics_.insert(topic);
    subscribe(topic, TF_MESSAGE_TYPE);
  }

  parallel_callback_group_ = node_->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
  callback_timer_ = rclcpp::create_timer(
    node_, node_->get_clock(), 100ms, [this]() { subscribe_new_topics(); },
    parallel_callback_group_);
}

void RosSubscriber::subscribe_new_topics()
{
  for (const auto & [topic, topic_types] : topic_scanner_->scan()) {
    if (topics_.insert(topic).second && !topic_types.empty()) {
      subscribe(topic, topic_types.front());
    }
  }
}

void RosSubscriber::subscribe(const std::string & topic, const std::string & topic_type)
{
  const auto qos = manager_->add_topic(topic, topic_type);
  if (!qos) {
    return;
  }

  // Keep the viewer running even if the type support of the message can't be loaded.
  try {
    subscriptions_.push_back(node_->create_generic_subscription(
      topic, topic_type, *qos,
      [manager = manager_, topic](const std::shared_ptr<const rclcpp::SerializedMessage> msg) {
        manager->handle(topic, *msg);
      }));
  } catch (const std::exception & e) {
    RCLCPP_ERROR_STREAM(node_->get_logger(), "Failed to subscribe " << topic << ": " << e.what());
  }
}
}  // namespace awviz_common
