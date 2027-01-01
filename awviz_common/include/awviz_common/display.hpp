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

#ifndef AWVIZ_COMMON__DISPLAY_HPP_
#define AWVIZ_COMMON__DISPLAY_HPP_

#include "awviz_common/property.hpp"
#include "awviz_common/transformation/frame_logger.hpp"

#include <rclcpp/qos.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <rerun.hpp>
#include <rosidl_runtime_cpp/traits.hpp>

#include <exception>
#include <memory>
#include <optional>
#include <string>
#include <utility>

namespace awviz_common
{
/**
 * @brief Lifecycle state of a Display instance.
 */
enum class DisplayState : uint8_t {
  kCreated = 0,
  kInitialized = 1,
  kConfigured = 2,
  kRunning = 3,
};

/**
 * @brief Intermediate class for display items.
 *
 * Lifecycle expectations:
 * - Created: constructor runs (do not access ROS/Rerun resources here).
 * - Initialized: initialize(node, stream) is called.
 * - Configured: set_property(topic) is called.
 * - Running: start() is called and subscriptions should be active.
 * - After end(): end() is called, subscriptions should be released, and the display returns to the
 *   Configured phase (ready to be started again).
 */
class Display
{
public:
  Display() = default;

  virtual ~Display() = default;

  /**
   * @brief Initialize attributes.
   * @param node ROS node instance.
   * @param stream Recording stream.
   */
  virtual void initialize(
    rclcpp::Node::SharedPtr node, std::shared_ptr<rerun::RecordingStream> stream) = 0;

  /**
   * @brief Set the logger of coordinate frames shared with other displays.
   * @note This is called before `initialize()`.
   * @param frame_logger Logger of coordinate frames.
   */
  void set_frame_logger(std::shared_ptr<FrameLogger> frame_logger)
  {
    frame_logger_ = std::move(frame_logger);
  }

  /**
   * @brief Set attributes of property.
   * @param topic Name of topic.
   */
  virtual void set_property(const std::string & topic) = 0;

  /**
   * @brief Start to display.
   */
  virtual void start() = 0;

  /**
   * @brief End to display
   */
  virtual void end() = 0;

  /**
   * @brief Return true if the initialization is completed.
   * @return bool True if the display state is not `DisplayState::kCreated`
   *   (i.e., after initialize() has been successfully called).
   */
  virtual bool is_initialized() const { return state_ != DisplayState::kCreated; }

  /**
   * @brief Display a serialized message.
   * @note This doesn't throw exceptions caused by the message, e.g. corrupted data.
   * @param msg Serialized message of the topic.
   */
  virtual void handle(const rclcpp::SerializedMessage & msg) = 0;

  /**
   * @brief Return the QoS profile used to subscribe the topic.
   * @return `rclcpp::SensorDataQoS` by default.
   */
  virtual rclcpp::QoS qos() const { return rclcpp::SensorDataQoS{}; }

protected:
  /**
   * @brief Return the logger, which is available without the node.
   */
  static rclcpp::Logger logger() { return rclcpp::get_logger("awviz"); }

  void set_state(DisplayState state) { state_ = state; }
  DisplayState state() const { return state_; }

  rclcpp::Node::SharedPtr node_;                    //!< Node shared pointer.
  std::shared_ptr<rerun::RecordingStream> stream_;  //!< RecordingStream shared pointer.
  std::shared_ptr<FrameLogger> frame_logger_;       //!< Logger of coordinate frames.
  DisplayState state_{DisplayState::kCreated};      //!< Lifecycle state of the display.
};

/**
 * @brief Inherited plugin class to display ROS topics.
 */
template <typename MsgType>
class RosTopicDisplay : public Display
{
public:
  /**
   * @brief Construct an instance.
   */
  RosTopicDisplay()
  {
    const auto msg_type = rosidl_generator_traits::name<MsgType>();
    property_.set_type(msg_type);
  }

  /**
   * @brief Destruct an instance.
   */
  ~RosTopicDisplay() override { unsubscribe(); }

  /**
   * @brief Initialize the instance specifying the root ROS node and recording stream.
   * @param node Root ROS node.
   * @param stream Recording stream.
   */
  void initialize(
    rclcpp::Node::SharedPtr node, std::shared_ptr<rerun::RecordingStream> stream) override
  {
    node_ = std::move(node);
    stream_ = std::move(stream);
    if (!frame_logger_) {
      frame_logger_ = std::make_shared<FrameLogger>(stream_);
    }
    set_state(DisplayState::kInitialized);
  };

  /**
   * @brief Set status of attributes.
   * @param topic Name of topic.
   */
  void set_property(const std::string & topic) override
  {
    property_.set_topic(topic);
    set_state(DisplayState::kConfigured);
  }

  /**
   * @brief Start to display.
   */
  void start() override
  {
    // Only transition to running when the display is properly initialized/configured.
    if (!is_initialized()) {
      return;
    }
    subscribe();
    set_state(DisplayState::kRunning);
  }

  /**
   * @brief End to display.
   */
  void end() override
  {
    unsubscribe();
    set_state(DisplayState::kConfigured);
  }

  bool is_initialized() const override
  {
    return (state() == DisplayState::kConfigured || state() == DisplayState::kRunning) &&
           property_.is_initialized();
  }

  /**
   * @brief Deserialize the message, and log it to the recording stream.
   * @param msg Serialized message of the topic.
   */
  void handle(const rclcpp::SerializedMessage & msg) override
  {
    // Keep the viewer running even if the message is invalid, e.g. corrupted map data.
    try {
      const auto deserialized = std::make_shared<MsgType>();
      serialization_.deserialize_message(&msg, deserialized.get());
      log_message(deserialized);
    } catch (const std::exception & e) {
      const auto message = "Failed to display " + property_.topic() + ": " + e.what();
      RCLCPP_ERROR_STREAM(logger(), message);
      log_warning_text(message);
    }
  }

protected:
  static constexpr const char * TIMELINE_NAME =
    awviz_common::TIMELINE_NAME;  //!< Entity name of timeline record.

  /**
   * @brief Set the timeline time for this message.
   * @param stamp Message timestamp.
   */
  void log_timestamp(const rclcpp::Time & stamp)
  {
    if (frame_logger_) {
      frame_logger_->set_time(stamp.seconds());
    }
  }

  /**
   * @brief Return the entity path of the topic after specifying the frame of its data.
   * @note The entity path only depends on the topic. The data is displayed once its frame is
   *   connected to the fixed frame, even if the transform is received later.
   * @param frame_id Frame ID of the data. Call `log_timestamp()` before this.
   * @return Entity path or std::nullopt if the frame ID is empty.
   */
  std::optional<std::string> entity_in_frame(const std::string & frame_id) const
  {
    if (!frame_logger_ || !frame_logger_->log_frame(property_.entity(), frame_id)) {
      return std::nullopt;
    }
    return property_.entity();
  }

  /**
   * @brief Return the entity path of the topic after specifying the frame of its image.
   * @param camera_frame Frame ID of the camera. Call `log_timestamp()` before this.
   * @return Entity path or std::nullopt if the frame ID is empty.
   */
  std::optional<std::string> image_entity_in_frame(const std::string & camera_frame) const
  {
    if (!frame_logger_ || !frame_logger_->log_image_frame(property_.entity(), camera_frame)) {
      return std::nullopt;
    }
    return property_.entity();
  }

  /**
   * @brief Return the entity path of the topic after specifying the frame of its data.
   * @deprecated Use `entity_in_frame()` or `image_entity_in_frame()` instead.
   * @param frame_id Frame ID of the data.
   * @param include_topic Set false for images.
   * @return Entity path or std::nullopt if the frame ID is empty.
   */
  [[deprecated(
    "use entity_in_frame() or image_entity_in_frame() instead")]] std::optional<std::string>
  resolve_entity_path(const std::string & frame_id, bool include_topic = true) const
  {
    return include_topic ? entity_in_frame(frame_id) : image_entity_in_frame(frame_id);
  }

  /**
   * @brief Log a standard warning for missing entity paths.
   * @param frame_id Frame ID that failed to resolve.
   */
  void log_warning_for_missing_entity(const std::string & frame_id) const
  {
    if (!stream_) {
      return;
    }

    std::string message = "There is no corresponding entity path";

    if (!frame_id.empty()) {
      message += " for frame_id: " + frame_id;
    }

    const auto & topic = property_.topic();
    if (!topic.empty()) {
      message += " on topic: " + topic;
    }

    stream_->log(topic, rerun::TextLog(message));
  }

  /**
   * @brief Log a standard warning for missing entity paths.
   * @param message Warning message.
   */
  void log_warning_text(const std::string & message) const
  {
    if (!stream_) {
      return;
    }

    stream_->log(property_.topic(), rerun::TextLog(message));
  }

  /**
   * @brief Start to subscribing the specified topic.
   * @note QoS profile can be customized by overriding `qos()`.
   */
  virtual void subscribe()
  {
    if (!is_initialized()) {
      return;
    }

    // Keep the viewer running even if the type support of the message can't be loaded.
    try {
      subscription_ = node_->create_generic_subscription(
        property_.topic(), property_.type(), qos(),
        [this](const std::shared_ptr<const rclcpp::SerializedMessage> msg) { handle(*msg); });
    } catch (const std::exception & e) {
      RCLCPP_ERROR_STREAM(
        logger(), "Failed to subscribe " << property_.topic() << ": " << e.what());
    }
  };

  /**
   * @brief End to subscribing the topic.
   */
  virtual void unsubscribe() { subscription_.reset(); }

  /**
   * @brief Log subscribed ROS message to recording stream.
   * @param msg Constant shared pointer of ROS message.
   */
  virtual void log_message(typename MsgType::ConstSharedPtr msg) = 0;

protected:
  rclcpp::GenericSubscription::SharedPtr subscription_;  //!< Subscription of the topic.
  RosTopicProperty property_;                            //!< Topic property.

private:
  rclcpp::Serialization<MsgType> serialization_;  //!< Deserializer of messages.
};
}  // namespace awviz_common
#endif  // AWVIZ_COMMON__DISPLAY_HPP_
