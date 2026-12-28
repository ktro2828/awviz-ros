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

#include <rclcpp/rclcpp.hpp>
#include <rerun.hpp>

#include <tf2_msgs/msg/tf_message.hpp>

#include <memory>

namespace awviz_common
{
/**
 * @brief A class to subscribe transforms, and log them to the recording stream.
 */
class TransformationManager
{
public:
  /**
   * @brief Construct a new object.
   *
   * @param node Node shared pointer.
   * @param stream RecordingStream shared pointer.
   */
  TransformationManager(
    rclcpp::Node::SharedPtr node, std::shared_ptr<rerun::RecordingStream> stream);

  /**
   * @brief Return the logger of coordinate frames.
   *
   * @return Shared pointer of the logger.
   */
  std::shared_ptr<FrameLogger> frame_logger() const { return frame_logger_; }

private:
  /**
   * @brief Log all transforms in the message.
   *
   * @param msg Message received from `/tf` or `/tf_static`.
   * @param is_static Indicate whether the message is received from `/tf_static`.
   */
  void log_message(const tf2_msgs::msg::TFMessage & msg, bool is_static);

  rclcpp::Node::SharedPtr node_;               //!< Node shared pointer.
  std::shared_ptr<FrameLogger> frame_logger_;  //!< Logger of coordinate frames.
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_sub_;  //!< Subscription of `/tf`.
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr
    tf_static_sub_;  //!< Subscription of `/tf_static`.
};
}  // namespace awviz_common
#endif  // AWVIZ_COMMON__TRANSFORMATION_MANAGER_HPP_
