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

#include <awviz_common/ros_subscriber.hpp>

#include <sensor_msgs/msg/nav_sat_fix.hpp>
#include <std_msgs/msg/string.hpp>

#include <gtest/gtest.h>
#include <unistd.h>

#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <functional>
#include <memory>
#include <string>

namespace
{
/**
 * @brief Spin the node until the condition is satisfied.
 * @return Return false if it is not satisfied in 10 seconds.
 */
bool spin_until(const rclcpp::Node::SharedPtr & node, const std::function<bool()> & condition)
{
  const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
  while (!condition()) {
    if (std::chrono::steady_clock::now() > deadline) {
      return false;
    }
    rclcpp::spin_some(node);
    rclcpp::sleep_for(std::chrono::milliseconds(10));
  }
  return true;
}
}  // namespace

/**
 * This test case includes checking that only topics with displays are subscribed, and that their
 * messages are logged to the recording stream.
 */
TEST(RosSubscriberTest, DisplaysSubscribedTopics)
{
  const auto node = std::make_shared<rclcpp::Node>("test_ros_subscriber");
  const auto publisher = node->create_publisher<sensor_msgs::msg::NavSatFix>("~/fix", 1);
  const auto ignored = node->create_publisher<std_msgs::msg::String>("~/chatter", 1);

  const auto file = std::filesystem::temp_directory_path() /
                    ("awviz_test_ros_subscriber_" + std::to_string(::getpid()) + ".rrd");
  const auto stream = std::make_shared<rerun::RecordingStream>("test_ros_subscriber");
  ASSERT_TRUE(stream->save(file.string()).is_ok());
  const awviz_common::RosSubscriber subscriber(
    node, std::make_shared<awviz_common::VisualizationManager>(stream));

  // NOTE: Subscriptions are found asynchronously even in the same node.
  EXPECT_TRUE(spin_until(node, [&]() {
    return publisher->get_subscription_count() > 0 && node->count_subscribers("/tf") > 0 &&
           node->count_subscribers("/tf_static") > 0;
  }));
  EXPECT_EQ(publisher->get_subscription_count(), 1u);
  EXPECT_EQ(ignored->get_subscription_count(), 0u);
  // Transforms are subscribed even if there are no publishers.
  EXPECT_EQ(node->count_subscribers("/tf"), 1u);
  EXPECT_EQ(node->count_subscribers("/tf_static"), 1u);

  const auto file_size = [&]() {
    EXPECT_TRUE(stream->flush_blocking().is_ok());
    return std::filesystem::file_size(file);
  };
  const auto initial_size = file_size();
  EXPECT_TRUE(spin_until(node, [&]() {
    publisher->publish(
      sensor_msgs::msg::NavSatFix().set__header(std_msgs::msg::Header().set__frame_id("gnss")));
    return file_size() > initial_size;
  }));
  std::filesystem::remove(file);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  // Avoid receiving topics of other nodes, e.g. running on the same machine.
  const auto domain_id = std::to_string(1 + ::getpid() % 100);
  ::setenv("ROS_DOMAIN_ID", domain_id.c_str(), 1);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
