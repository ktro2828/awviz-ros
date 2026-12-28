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
#include <string>
#include <utility>

namespace awviz_common
{
namespace
{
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
  if (is_static) {
    stream_->log_static(transform_entity(child), archetype);
  } else {
    stream_->set_time_duration_secs(TIMELINE_NAME, rclcpp::Time(transform.header.stamp).seconds());
    stream_->log(transform_entity(child), archetype);
  }
  return true;
}

std::string FrameLogger::normalize(const std::string & frame_id)
{
  return !frame_id.empty() && frame_id.front() == '/' ? frame_id.substr(1) : frame_id;
}
}  // namespace awviz_common
