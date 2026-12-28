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

#include <awviz_common/display_factory.hpp>

#include <gtest/gtest.h>

#include <optional>

TEST(PluginDescriptionTest, RobotDescription)
{
  const awviz_common::DisplayFactory factory;
  const auto type = "std_msgs/msg/String";
  const auto expected = "awviz_plugin/RobotDescriptionDisplay";

  EXPECT_EQ(factory.get_class_lookup_name(type, "/robot_description"), expected);
  EXPECT_EQ(factory.get_class_lookup_name(type, "/foo/robot_description"), expected);

  // Other strings are not URDF
  EXPECT_EQ(factory.get_class_lookup_name(type, "/chatter"), std::nullopt);
  EXPECT_EQ(factory.get_class_lookup_name(type, "/robot_description/foo"), std::nullopt);
  EXPECT_EQ(factory.get_class_lookup_name(type), std::nullopt);
}

TEST(PluginDescriptionTest, AnyTopicName)
{
  const awviz_common::DisplayFactory factory;
  const auto expected = "awviz_plugin/PointCloud2Display";
  EXPECT_EQ(factory.get_class_lookup_name("sensor_msgs/msg/PointCloud2", "/points"), expected);
  EXPECT_EQ(
    factory.get_class_lookup_name("sensor_msgs/msg/PointCloud2", "/robot_description"), expected);
}

TEST(PluginDescriptionTest, TrafficLights)
{
  const awviz_common::DisplayFactory factory;
  EXPECT_EQ(
    factory.get_class_lookup_name("autoware_perception_msgs/msg/TrafficSignalArray", "/signals"),
    "awviz_plugin/TrafficSignalArrayDisplay");
  EXPECT_EQ(
    factory.get_class_lookup_name(
      "autoware_perception_msgs/msg/TrafficLightGroupArray", "/signals"),
    "awviz_plugin/TrafficLightGroupArrayDisplay");
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
