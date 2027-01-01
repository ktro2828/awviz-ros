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

#ifndef AWVIZ_COMMON__ROS_SUBSCRIBER_HPP_
#define AWVIZ_COMMON__ROS_SUBSCRIBER_HPP_

#include "awviz_common/topic_scanner.hpp"
#include "awviz_common/visualization_manager.hpp"

#include <rclcpp/rclcpp.hpp>

#include <memory>
#include <set>
#include <string>
#include <vector>

namespace awviz_common
{
/**
 * @brief A class to find and subscribe topics, and pass their messages to the manager.
 */
class RosSubscriber
{
public:
  /**
   * @brief Construct a new object, and start to find topics.
   *
   * @param node Node shared pointer.
   * @param manager Manager to display messages.
   */
  RosSubscriber(rclcpp::Node::SharedPtr node, std::shared_ptr<VisualizationManager> manager);

private:
  /**
   * @brief Subscribe topics that are found for the first time.
   */
  void subscribe_new_topics();

  /**
   * @brief Subscribe the topic if it can be displayed.
   *
   * @param topic Topic name.
   * @param topic_type ROS message type name.
   */
  void subscribe(const std::string & topic, const std::string & topic_type);

  rclcpp::Node::SharedPtr node_;                   //!< Node shared pointer.
  std::shared_ptr<VisualizationManager> manager_;  //!< Manager to display messages.
  std::unique_ptr<ITopicScanner> topic_scanner_;   //!< Topic discovery helper.
  std::set<std::string> topics_;                   //!< Topics found so far.
  std::vector<rclcpp::GenericSubscription::SharedPtr> subscriptions_;  //!< Subscriptions.
  rclcpp::CallbackGroup::SharedPtr parallel_callback_group_;           //!< Parallel callback group.
  rclcpp::TimerBase::SharedPtr callback_timer_;                        //!< Timer to find topics.
};
}  // namespace awviz_common

#endif  // AWVIZ_COMMON__ROS_SUBSCRIBER_HPP_
