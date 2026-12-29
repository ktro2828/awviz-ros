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

#ifndef AWVIZ_COMMON__VISUALIZATION_MANAGER_HPP_
#define AWVIZ_COMMON__VISUALIZATION_MANAGER_HPP_

#include "awviz_common/display_registry.hpp"
#include "awviz_common/display_spawner.hpp"
#include "awviz_common/transformation/transformation_manager.hpp"

#include <rclcpp/qos.hpp>
#include <rclcpp/serialized_message.hpp>
#include <rerun.hpp>

#include <memory>
#include <optional>
#include <string>

namespace awviz_common
{
/**
 * @brief Manager class to pass messages to the displays of their topics.
 *
 * This class doesn't depend on where messages come from, e.g. `RosSubscriber`.
 */
class VisualizationManager
{
public:
  /**
   * @brief Construct a new Visualization Manager object.
   *
   * @param stream Shared pointer of a recording stream object.
   */
  explicit VisualizationManager(const std::shared_ptr<rerun::RecordingStream> & stream);

  virtual ~VisualizationManager() = default;

  /**
   * @brief Add a topic, and create its display.
   *
   * @param topic Topic name.
   * @param topic_type ROS message type name.
   * @return QoS profile to subscribe the topic, or std::nullopt if the topic is not displayed.
   */
  std::optional<rclcpp::QoS> add_topic(const std::string & topic, const std::string & topic_type);

  /**
   * @brief Display a message. Messages of topics that are not displayed are ignored.
   *
   * @param topic Topic name, which has been added by `add_topic()`.
   * @param msg Serialized message.
   */
  virtual void handle(const std::string & topic, const rclcpp::SerializedMessage & msg);

private:
  const std::shared_ptr<rerun::RecordingStream> stream_;  //!< RecordingStream shared pointer.
  std::unique_ptr<TransformationManager> tf_manager_;     //!< Transformation manager.
  std::unique_ptr<DisplaySpawner> display_spawner_;       //!< Display creation helper.
  DisplayRegistry display_registry_;                      //!< Registry of active displays.
};
}  // namespace awviz_common
#endif  // AWVIZ_COMMON__VISUALIZATION_MANAGER_HPP_
