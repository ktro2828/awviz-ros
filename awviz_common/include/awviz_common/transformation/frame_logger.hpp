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

#ifndef AWVIZ_COMMON__TRANSFORMATION__FRAME_LOGGER_HPP_
#define AWVIZ_COMMON__TRANSFORMATION__FRAME_LOGGER_HPP_

#include <rerun.hpp>

#include <geometry_msgs/msg/transform_stamped.hpp>

#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <unordered_map>

namespace awviz_common
{
constexpr const char * TIMELINE_NAME = "timestamp";  //!< Name of the timeline of message stamps.
constexpr const char * MAP_FRAME = "map";            //!< Frame preferred as the fixed frame.

/**
 * @brief A class to log coordinate frames as the named transform frames of rerun.
 *
 * Each transform is logged to `/tf/<ChildFrameID>` with the names of its parent and child, and
 * rerun resolves the tree. Therefore, entity paths don't depend on the structure of the TF tree.
 *
 * The origin of the view is connected to a single fixed frame, and frames that are not connected to
 * it are not displayed. The fixed frame is the root of the tree containing `map`, or the root of
 * the first tree if there is no `map`.
 */
class FrameLogger
{
public:
  /**
   * @brief Construct a new object.
   *
   * @param stream RecordingStream shared pointer.
   */
  explicit FrameLogger(std::shared_ptr<rerun::RecordingStream> stream);

  /**
   * @brief Log a transform between two frames.
   *
   * @param transform Transform from the parent to the child.
   * @param is_static Indicate whether the transform is static, i.e. received from `/tf_static`.
   * @return Return false without logging it if the transform is invalid.
   */
  bool log_transform(const geometry_msgs::msg::TransformStamped & transform, bool is_static);

  /**
   * @brief Specify the frame of the data logged to the entity.
   *
   * @param entity_path Entity path of the data.
   * @param frame_id Frame ID of the data.
   * @param is_static Indicate whether the data is static, i.e. logged by `log_static()`.
   * @return Return false if the frame ID is empty.
   */
  bool log_frame(
    const std::string & entity_path, const std::string & frame_id, bool is_static = false);

  /**
   * @brief Specify the frame of the image logged to the entity.
   *
   * The pinhole of the camera is also logged to the entity if it has been set.
   *
   * @param entity_path Entity path of the image.
   * @param camera_frame Frame ID of the camera.
   * @return Return false if the frame ID is empty.
   */
  bool log_image_frame(const std::string & entity_path, const std::string & camera_frame);

  /**
   * @brief Set the intrinsic parameters of a camera, which are used by `log_image_frame()`.
   *
   * @param camera_frame Frame ID of the camera.
   * @param pinhole Intrinsic parameters.
   * @return Return false if the frame ID is empty.
   */
  bool set_pinhole(const std::string & camera_frame, rerun::Pinhole pinhole);

  /**
   * @brief Set the time of the timeline, and connect the fixed frame to the origin at that time.
   *
   * @param seconds Time in seconds.
   */
  void set_time(double seconds);

  /**
   * @brief Return the current fixed frame.
   *
   * @return Return `std::nullopt` if no frame has been received or the parents are cyclic.
   */
  std::optional<std::string> fixed_frame() const;

  /**
   * @brief Remove the leading slash of the frame ID in the same way as tf2.
   *
   * @param frame_id Frame ID.
   * @return Frame ID without the leading slash.
   */
  static std::string normalize(const std::string & frame_id);

private:
  /**
   * @brief Find the fixed frame from the frames received so far.
   */
  std::optional<std::string> find_fixed_frame() const;

  /**
   * @brief Add the frame of data, and update the fixed frame.
   */
  void add_data_frame(const std::string & frame, bool is_static = false);

  /**
   * @brief Implementation of `set_time()` without locking the mutex.
   */
  void set_time_impl(double seconds);

  /**
   * @brief Connect the fixed frame to the origin if it is not connected at the current time.
   */
  void connect_fixed_frame();

  std::shared_ptr<rerun::RecordingStream> stream_;        //!< RecordingStream shared pointer.
  mutable std::mutex mutex_;                              //!< Mutex for the states of this class.
  std::unordered_map<std::string, std::string> parents_;  //!< Parents of frames.
  std::unordered_map<std::string, rerun::Pinhole> pinholes_;  //!< Pinholes of camera frames.
  std::string first_frame_;                                   //!< Frame of the first transform.
  std::string first_data_frame_;  //!< Frame of the first data, used if there is no transform.
  std::string first_static_data_frame_;  //!< Used if there are neither transforms nor other data.
  bool has_map_{false};                  //!< Indicate whether `map` has been received.
  std::optional<std::string> fixed_frame_;   //!< Current fixed frame.
  std::optional<std::string> linked_frame_;  //!< Frame connected to the origin in the recording.
  std::optional<double> current_time_;       //!< Current time of the timeline.
  std::optional<double> linked_time_;        //!< The earliest time when it is connected.
};
}  // namespace awviz_common

#endif  // AWVIZ_COMMON__TRANSFORMATION__FRAME_LOGGER_HPP_
