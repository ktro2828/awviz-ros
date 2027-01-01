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

#include "awviz_common/viewer.hpp"

#include "awviz_common/ros_subscriber.hpp"

#include <memory>

namespace awviz_common
{
ViewerApp::ViewerApp()
: stream_(std::make_shared<rerun::RecordingStream>("awviz")),
  manager_(std::make_shared<VisualizationManager>(stream_))
{
  stream_->spawn().exit_on_failure();
}

ViewerApp::~ViewerApp()
{
  rclcpp::shutdown();
}

void ViewerApp::run()
{
  const auto node = std::make_shared<rclcpp::Node>("awviz");
  const RosSubscriber subscriber(node, manager_);
  rclcpp::spin(node);
}

void ViewerApp::run(BagReader & reader)
{
  const auto logger = rclcpp::get_logger("awviz");

  RCLCPP_INFO(logger, "Loading the bag");
  const auto count = reader.read(*manager_);
  stream_->flush_blocking().throw_on_failure();

  if (count == 0) {
    RCLCPP_WARN(logger, "There are no messages that can be displayed in the bag");
  } else {
    RCLCPP_INFO_STREAM(logger, "Loaded " << count << " messages");
  }
}
}  // namespace awviz_common
