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

#include "awviz_plugin/image/compressed_image_display.hpp"

#include "awviz_plugin/collection_adapter.hpp"

#include <opencv2/opencv.hpp>

// NOTE: Humble provides only cv_bridge.h, and newer distributions provide only cv_bridge.hpp.
#if __has_include(<cv_bridge/cv_bridge.hpp>)
#include <cv_bridge/cv_bridge.hpp>
#else
#include <cv_bridge/cv_bridge.h>
#endif

#include <cstdint>
#include <exception>
#include <iostream>

namespace awviz_plugin
{
CompressedImageDisplay::CompressedImageDisplay()
: awviz_common::RosTopicDisplay<sensor_msgs::msg::CompressedImage>()
{
}

void CompressedImageDisplay::log_message(sensor_msgs::msg::CompressedImage::ConstSharedPtr msg)
{
  log_timestamp(rclcpp::Time(msg->header.stamp.sec, msg->header.stamp.nanosec));

  const auto entity_path = resolve_entity_path(msg->header.frame_id, false);
  if (!entity_path) {
    log_warning_for_missing_entity(msg->header.frame_id);
    return;
  }

  // NOTE: Depth image is not supported yet.
  try {
    // Hold the pointer: `image` is owned by it and must outlive the logging below.
    const auto cv_image = cv_bridge::toCvCopy(msg, "rgb8");
    if (!cv_image) {
      log_warning_text(property_.topic() + " could not be decoded");
      return;
    }
    const auto & rgb = cv_image->image;

    if (rgb.empty() || rgb.cols == 0 || rgb.rows == 0) {
      log_warning_text(property_.topic() + " decoded to an empty image");
      return;
    }

    stream_->log(
      entity_path.value(), rerun::Image::from_rgb24(rgb, rerun::WidthHeight(rgb.cols, rgb.rows)));
  } catch (const std::exception & e) {
    // NOTE: cv::Exception can also be thrown, e.g. by corrupted data.
    log_warning_text(e.what());
    return;
  }
}
}  // namespace awviz_plugin

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(awviz_plugin::CompressedImageDisplay, awviz_common::Display);
