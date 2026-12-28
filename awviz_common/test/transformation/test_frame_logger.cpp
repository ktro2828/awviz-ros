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

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
