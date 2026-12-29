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

#ifndef AWVIZ_COMMON__TRANSFORMATION_MANAGER_HPP_
#define AWVIZ_COMMON__TRANSFORMATION_MANAGER_HPP_

#include "awviz_common/transformation/frame_logger.hpp"

#include <rclcpp/clock.hpp>
#include <rclcpp/qos.hpp>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <rerun.hpp>

#include <tf2_msgs/msg/tf_message.hpp>

#include <memory>
#include <string>

namespace awviz_common
{
constexpr const char * TF_TOPIC = "/tf";                            //!< Topic of transforms.
constexpr const char * TF_STATIC_TOPIC = "/tf_static";              //!< Topic of static transforms.
constexpr const char * TF_MESSAGE_TYPE = "tf2_msgs/msg/TFMessage";  //!< Message type of transforms.

/**
 * @brief A class to log transforms to the recording stream.
 */
class TransformationManager
{
public:
  /**
   * @brief Construct a new object.
   *
   * @param stream RecordingStream shared pointer.
   */
  explicit TransformationManager(std::shared_ptr<rerun::RecordingStream> stream);

  /**
   * @brief Return true if the topic is `/tf` or `/tf_static`.
   */
  static bool is_tf_topic(const std::string & topic);

  /**
   * @brief Return the QoS profile to subscribe transforms.
   *
   * @param is_static Set true for `/tf_static`.
   */
  static rclcpp::QoS qos(bool is_static);

  /**
   * @brief Log all transforms in the message.
   * @note This doesn't throw exceptions caused by the message, e.g. corrupted data.
   *
   * @param msg Serialized message of `/tf` or `/tf_static`.
   * @param is_static Indicate whether the message is received from `/tf_static`.
   */
  void handle(const rclcpp::SerializedMessage & msg, bool is_static);

  /**
   * @brief Return the logger of coordinate frames.
   *
   * @return Shared pointer of the logger.
   */
  std::shared_ptr<FrameLogger> frame_logger() const { return frame_logger_; }

private:
  std::shared_ptr<FrameLogger> frame_logger_;                      //!< Logger of coordinate frames.
  rclcpp::Serialization<tf2_msgs::msg::TFMessage> serialization_;  //!< Deserializer of messages.
  rclcpp::Clock clock_{RCL_STEADY_TIME};  //!< Clock to limit the frequency of warnings.
};
}  // namespace awviz_common
#endif  // AWVIZ_COMMON__TRANSFORMATION_MANAGER_HPP_
