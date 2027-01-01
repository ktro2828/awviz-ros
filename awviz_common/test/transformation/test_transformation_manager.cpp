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

#include "awviz_common/transformation/transformation_manager.hpp"
#include "test_utility.hpp"

#include <gtest/gtest.h>

#include <memory>
#include <optional>

/**
 * This test case includes checking that transforms are logged from serialized messages without any
 * node, and that corrupted messages are ignored.
 */
TEST(TransformationManagerTest, HandlesSerializedMessage)
{
  awviz_common::TransformationManager manager(
    std::make_shared<rerun::RecordingStream>("test_transformation_manager"));

  tf2_msgs::msg::TFMessage msg;
  msg.transforms.push_back(make_transform("odom", "base_link", rclcpp::Time(1, 0)));
  rclcpp::SerializedMessage serialized;
  rclcpp::Serialization<tf2_msgs::msg::TFMessage>().serialize_message(&msg, &serialized);

  auto corrupted = serialized;
  corrupted.get_rcl_serialized_message().buffer_length = 6;
  EXPECT_NO_THROW(manager.handle(corrupted, false));
  EXPECT_EQ(manager.frame_logger()->fixed_frame(), std::nullopt);

  manager.handle(serialized, false);
  EXPECT_EQ(manager.frame_logger()->fixed_frame(), "odom");

  // Other transforms are logged even if one of them has an invalid stamp.
  msg.transforms[0].header.stamp.sec = -1;
  msg.transforms.push_back(make_transform("map", "odom", rclcpp::Time(2, 0)));
  rclcpp::Serialization<tf2_msgs::msg::TFMessage>().serialize_message(&msg, &serialized);
  EXPECT_NO_THROW(manager.handle(serialized, false));
  EXPECT_EQ(manager.frame_logger()->fixed_frame(), "map");
}
