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

#include <awviz_common/visualization_manager.hpp>
#include <rclcpp/serialization.hpp>

#include <sensor_msgs/msg/nav_sat_fix.hpp>

#include <gtest/gtest.h>

#include <memory>
#include <optional>

/**
 * This test case includes checking that topics are displayed without any node.
 */
TEST(VisualizationManagerTest, WithoutNode)
{
  awviz_common::VisualizationManager manager(
    std::make_shared<rerun::RecordingStream>("test_visualization_manager"));

  EXPECT_EQ(
    manager.add_topic("/fix", "sensor_msgs/msg/NavSatFix"), rclcpp::QoS(rclcpp::SensorDataQoS()));
  EXPECT_EQ(manager.add_topic("/chatter", "std_msgs/msg/String"), std::nullopt);
  EXPECT_EQ(
    manager.add_topic("/tf_static", "tf2_msgs/msg/TFMessage"), rclcpp::QoS(100).transient_local());
  EXPECT_EQ(manager.add_topic("/tf", "std_msgs/msg/String"), std::nullopt);

  const sensor_msgs::msg::NavSatFix msg;
  rclcpp::SerializedMessage serialized;
  rclcpp::Serialization<sensor_msgs::msg::NavSatFix>().serialize_message(&msg, &serialized);
  EXPECT_NO_THROW(manager.handle("/fix", serialized));
  EXPECT_NO_THROW(manager.handle("/chatter", serialized));
  EXPECT_NO_THROW(manager.handle("/unknown", serialized));
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
