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

#include "awviz_common/transformation/frame_logger.hpp"

#include <rclcpp/time.hpp>

#include <cmath>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <utility>

namespace awviz_common
{
namespace
{
// Frame of the root entity, which is the origin of the view.
constexpr const char * ORIGIN_FRAME = "tf#/";
// Entity to log the connection between the fixed frame and the origin.
constexpr const char * ORIGIN_ENTITY = "/tf";
constexpr double QUATERNION_TOLERANCE = 1e-2;  //!< Same tolerance of the norm as tf2.

/**
 * @brief Return the entity path to log the transform of the frame.
 */
std::string transform_entity(const std::string & frame_id)
{
  return rerun::new_entity_path({"tf", frame_id});
}

/**
 * @brief Check whether the transform consists of finite values and a normalized quaternion.
 */
bool is_valid(const geometry_msgs::msg::Transform & transform)
{
  const auto & t = transform.translation;
  const auto & q = transform.rotation;
  const double norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
  return std::isfinite(t.x) && std::isfinite(t.y) && std::isfinite(t.z) &&
         std::abs(norm - 1.0) < QUATERNION_TOLERANCE;
}
}  // namespace

FrameLogger::FrameLogger(std::shared_ptr<rerun::RecordingStream> stream)
: stream_(std::move(stream))
{
}

bool FrameLogger::log_transform(
  const geometry_msgs::msg::TransformStamped & transform, bool is_static)
{
  const auto parent = normalize(transform.header.frame_id);
  const auto child = normalize(transform.child_frame_id);
  if (parent.empty() || child.empty() || parent == child || !is_valid(transform.transform)) {
    return false;
  }

  const auto & t = transform.transform.translation;
  const auto & q = transform.transform.rotation;
  const auto archetype =
    rerun::Transform3D::from_translation_rotation(
      {static_cast<float>(t.x), static_cast<float>(t.y), static_cast<float>(t.z)},
      rerun::Quaternion::from_wxyz(
        static_cast<float>(q.w), static_cast<float>(q.x), static_cast<float>(q.y),
        static_cast<float>(q.z)))
      .with_parent_frame(parent)
      .with_child_frame(child);

  std::lock_guard<std::mutex> lock(mutex_);
  parents_.insert_or_assign(child, parent);
  if (first_frame_.empty()) {
    first_frame_ = parent;
  }
  has_map_ = has_map_ || parent == MAP_FRAME || child == MAP_FRAME;
  fixed_frame_ = find_fixed_frame();

  if (is_static) {
    stream_->log_static(transform_entity(child), archetype);
    // Connect the new root now, because data received before might not be sent again.
    connect_fixed_frame();
  } else {
    set_time_impl(rclcpp::Time(transform.header.stamp).seconds());
    stream_->log(transform_entity(child), archetype);
  }
  return true;
}

bool FrameLogger::log_frame(
  const std::string & entity_path, const std::string & frame_id, bool is_static)
{
  const auto frame = normalize(frame_id);
  if (frame.empty()) {
    return false;
  }

  std::lock_guard<std::mutex> lock(mutex_);
  add_data_frame(frame, is_static);

  stream_->log_with_static(entity_path, is_static, rerun::CoordinateFrame(frame));
  return true;
}

bool FrameLogger::log_image_frame(const std::string & entity_path, const std::string & camera_frame)
{
  const auto frame = normalize(camera_frame);
  if (frame.empty()) {
    return false;
  }

  std::lock_guard<std::mutex> lock(mutex_);
  add_data_frame(frame);

  const auto pinhole = pinholes_.find(frame);
  if (pinhole == pinholes_.end()) {
    // NOTE: Images are not displayed if their frame is not connected to anything, so that the frame
    // can't be specified until the pinhole is received.
    return true;
  }

  // NOTE: Each image needs its own frame, because the pinhole must be logged to the entity of the
  // image to display it in its own view, while a frame can be the child at only one entity.
  const auto image_frame = frame + "#" + entity_path;
  stream_->log(
    entity_path, rerun::CoordinateFrame(image_frame),
    rerun::Pinhole(pinhole->second).with_parent_frame(frame).with_child_frame(image_frame));
  return true;
}

bool FrameLogger::set_pinhole(const std::string & camera_frame, rerun::Pinhole pinhole)
{
  const auto frame = normalize(camera_frame);
  if (frame.empty()) {
    return false;
  }

  std::lock_guard<std::mutex> lock(mutex_);
  pinholes_.insert_or_assign(frame, std::move(pinhole));
  return true;
}

void FrameLogger::add_data_frame(const std::string & frame, bool is_static)
{
  auto & first_frame = is_static ? first_static_data_frame_ : first_data_frame_;
  if (first_frame.empty()) {
    first_frame = frame;
  }
  has_map_ = has_map_ || frame == MAP_FRAME;
  fixed_frame_ = find_fixed_frame();
  connect_fixed_frame();
}

void FrameLogger::set_time(double seconds)
{
  std::lock_guard<std::mutex> lock(mutex_);
  set_time_impl(seconds);
}

std::optional<std::string> FrameLogger::fixed_frame() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return fixed_frame_;
}

std::optional<std::string> FrameLogger::find_fixed_frame() const
{
  std::string frame = has_map_                     ? MAP_FRAME
                      : !first_frame_.empty()      ? first_frame_
                      : !first_data_frame_.empty() ? first_data_frame_
                                                   : first_static_data_frame_;
  if (frame.empty()) {
    return std::nullopt;
  }

  for (size_t i = 0; i <= parents_.size(); ++i) {
    const auto parent = parents_.find(frame);
    if (parent == parents_.end()) {
      return frame;
    }
    frame = parent->second;
  }
  return std::nullopt;  // the parents are cyclic
}

void FrameLogger::set_time_impl(double seconds)
{
  stream_->set_time_duration_secs(TIMELINE_NAME, seconds);
  current_time_ = seconds;
  connect_fixed_frame();
}

void FrameLogger::connect_fixed_frame()
{
  // NOTE: The connection can't be logged as static, because it would hide transforms received later
  // from a new parent. Therefore, log it again if the time goes back, e.g. by looping a rosbag.
  // If no time has been received, it is only connected in the default timelines of rerun, so that
  // static data can be displayed. It is logged again when the first time is received.
  const bool is_linked_time = !current_time_ || (linked_time_ && *linked_time_ <= *current_time_);
  if (!fixed_frame_ || (linked_frame_ == fixed_frame_ && is_linked_time)) {
    return;
  }

  // NOTE: The origin is the child, so that the connection is always logged to the same entity. If
  // the fixed frame was the child, it would have two parents when its actual parent is received
  // later.
  stream_->log(
    ORIGIN_ENTITY,
    rerun::Transform3D().with_parent_frame(*fixed_frame_).with_child_frame(ORIGIN_FRAME));
  linked_frame_ = fixed_frame_;
  linked_time_ = current_time_;
}

std::string FrameLogger::normalize(const std::string & frame_id)
{
  return !frame_id.empty() && frame_id.front() == '/' ? frame_id.substr(1) : frame_id;
}
}  // namespace awviz_common
