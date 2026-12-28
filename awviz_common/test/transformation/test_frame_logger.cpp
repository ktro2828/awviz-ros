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

#include "test_utility.hpp"

#include <awviz_common/transformation/frame_logger.hpp>
#include <rerun.hpp>

#include <gtest/gtest.h>

#include <limits>
#include <memory>

namespace
{
/**
 * @brief Return a logger whose data is not sent to anywhere.
 */
awviz_common::FrameLogger make_logger()
{
  return awviz_common::FrameLogger(std::make_shared<rerun::RecordingStream>("test"));
}
}  // namespace

TEST(FrameLoggerTest, Normalize)
{
  EXPECT_EQ(awviz_common::FrameLogger::normalize("/map"), "map");
  EXPECT_EQ(awviz_common::FrameLogger::normalize("map"), "map");
  EXPECT_EQ(awviz_common::FrameLogger::normalize(""), "");
}

TEST(FrameLoggerTest, LogTransform)
{
  auto logger = make_logger();
  const rclcpp::Time stamp(1, 0);

  EXPECT_TRUE(logger.log_transform(make_transform("map", "base_link", stamp), false));
  EXPECT_TRUE(logger.log_transform(make_transform("base_link", "lidar", stamp), true));
}

TEST(FrameLoggerTest, RejectInvalidTransform)
{
  auto logger = make_logger();
  const rclcpp::Time stamp(1, 0);

  EXPECT_FALSE(logger.log_transform(make_transform("", "base_link", stamp), false));
  EXPECT_FALSE(logger.log_transform(make_transform("map", "", stamp), false));
  EXPECT_FALSE(logger.log_transform(make_transform("map", "/map", stamp), false));

  auto transform = make_transform("map", "base_link", stamp);
  transform.transform.rotation.w = 0.0;
  EXPECT_FALSE(logger.log_transform(transform, false));

  transform = make_transform("map", "base_link", stamp);
  transform.transform.translation.x = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(logger.log_transform(transform, false));
}

TEST(FrameLoggerTest, FixedFrameWithoutMap)
{
  auto logger = make_logger();
  const rclcpp::Time stamp(1, 0);
  EXPECT_FALSE(logger.fixed_frame());

  logger.log_transform(make_transform("base_link", "lidar", stamp), true);
  EXPECT_EQ(logger.fixed_frame(), "base_link");

  // The first tree is used even if there is another one
  logger.log_transform(make_transform("foo", "bar", stamp), false);
  EXPECT_EQ(logger.fixed_frame(), "base_link");

  // Follow the new root
  logger.log_transform(make_transform("odom", "base_link", stamp), false);
  EXPECT_EQ(logger.fixed_frame(), "odom");
}

TEST(FrameLoggerTest, FixedFrameWithMap)
{
  auto logger = make_logger();
  const rclcpp::Time stamp(1, 0);

  logger.log_transform(make_transform("odom", "base_link", stamp), false);
  EXPECT_EQ(logger.fixed_frame(), "odom");

  // `map` is preferred even if it is not connected to the first tree
  logger.log_transform(make_transform("map", "viewer", stamp), false);
  EXPECT_EQ(logger.fixed_frame(), "map");

  logger.log_transform(make_transform("earth", "map", stamp), false);
  EXPECT_EQ(logger.fixed_frame(), "earth");
}

TEST(FrameLoggerTest, FixedFrameWithCyclicParents)
{
  auto logger = make_logger();
  const rclcpp::Time stamp(1, 0);

  logger.log_transform(make_transform("a", "b", stamp), false);
  logger.log_transform(make_transform("b", "a", stamp), false);
  EXPECT_FALSE(logger.fixed_frame());

  // Recovered from the cycle
  logger.log_transform(make_transform("map", "a", stamp), false);
  EXPECT_EQ(logger.fixed_frame(), "map");
}

TEST(FrameLoggerTest, FixedFrameOfData)
{
  auto logger = make_logger();
  logger.set_time(1.0);
  EXPECT_FALSE(logger.log_frame("/points", ""));
  EXPECT_FALSE(logger.fixed_frame());

  // Data can be displayed without transforms
  EXPECT_TRUE(logger.log_frame("/points", "lidar"));
  EXPECT_EQ(logger.fixed_frame(), "lidar");

  // Transforms are preferred to frames of data
  logger.log_transform(make_transform("odom", "base_link", rclcpp::Time(1, 0)), false);
  EXPECT_EQ(logger.fixed_frame(), "odom");

  EXPECT_TRUE(logger.log_frame("/map", "/map"));
  EXPECT_EQ(logger.fixed_frame(), "map");
}

TEST(FrameLoggerTest, StaticFrameWithoutTime)
{
  // Static data can be displayed even if no time has been received
  auto logger = make_logger();
  EXPECT_FALSE(logger.log_frame("/robot_description", "", true));
  EXPECT_TRUE(logger.log_frame("/robot_description", "base_link", true));
  EXPECT_EQ(logger.fixed_frame(), "base_link");

  logger.set_time(1.0);
  EXPECT_EQ(logger.fixed_frame(), "base_link");

  // Other data is preferred
  EXPECT_TRUE(logger.log_frame("/points", "lidar"));
  EXPECT_EQ(logger.fixed_frame(), "lidar");
}

TEST(FrameLoggerTest, LogImageFrame)
{
  auto logger = make_logger();
  const auto pinhole = rerun::Pinhole::from_focal_length_and_resolution(100.0f, {640.0f, 480.0f});
  EXPECT_FALSE(logger.set_pinhole("", pinhole));
  EXPECT_FALSE(logger.log_image_frame("/image", ""));

  // Images can be displayed before the pinhole is set, and the camera is the fixed frame
  logger.set_time(1.0);
  EXPECT_TRUE(logger.log_image_frame("/image", "camera"));
  EXPECT_EQ(logger.fixed_frame(), "camera");

  EXPECT_TRUE(logger.set_pinhole("/camera", pinhole));
  EXPECT_TRUE(logger.log_image_frame("/image", "camera"));
  EXPECT_EQ(logger.fixed_frame(), "camera");
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
