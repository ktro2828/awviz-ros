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

#include "awviz_common/display.hpp"

#include <rcl_interfaces/msg/log.hpp>

#include <gtest/gtest.h>

#include <chrono>
#include <memory>
#include <stdexcept>
#include <string>
#include <unordered_map>

namespace
{
/**
 * @brief A display that throws an exception if the message is empty.
 */
class ThrowingDisplay : public awviz_common::RosTopicDisplay<rcl_interfaces::msg::Log>
{
public:
  int num_received = 0;
  int num_logged = 0;

protected:
  void log_message(rcl_interfaces::msg::Log::ConstSharedPtr msg) override
  {
    ++num_received;
    if (msg->msg.empty()) {
      throw std::runtime_error("empty message");
    }
    ++num_logged;
  }
};
}  // namespace

/**
 * Test suite for `RosTopicDisplay` class.
 *
 * This test case includes checking that messages are still received after an invalid message.
 */
TEST(RosTopicDisplayTest, KeepsRunningAfterException)
{
  auto node = std::make_shared<rclcpp::Node>("test_display");
  auto stream = std::make_shared<rerun::RecordingStream>("test_display");
  auto entities = std::make_shared<std::unordered_map<std::string, std::string>>();

  ThrowingDisplay display;
  display.initialize(node, stream);
  display.set_property("~/log", entities);
  display.start();

  auto publisher = node->create_publisher<rcl_interfaces::msg::Log>("~/log", 10);

  const auto publish_until = [&](const std::string & text, const int & count) {
    rcl_interfaces::msg::Log msg;
    msg.msg = text;
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(10);
    while (count == 0 && std::chrono::steady_clock::now() < deadline) {
      publisher->publish(msg);
      rclcpp::spin_some(node);
      rclcpp::sleep_for(std::chrono::milliseconds(10));
    }
  };

  EXPECT_NO_THROW(publish_until("", display.num_received));
  EXPECT_GT(display.num_received, 0);
  EXPECT_EQ(display.num_logged, 0);

  EXPECT_NO_THROW(publish_until("valid", display.num_logged));
  EXPECT_GT(display.num_logged, 0);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  rclcpp::init(argc, argv);
  const int result = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return result;
}
