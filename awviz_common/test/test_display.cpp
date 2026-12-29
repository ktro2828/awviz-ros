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

#include <memory>
#include <stdexcept>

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
 * This test case includes checking that messages are still displayed after an invalid message.
 */
TEST(RosTopicDisplayTest, HandlesSerializedMessage)
{
  ThrowingDisplay display;
  display.initialize(std::make_shared<rerun::RecordingStream>("test_display"));
  display.set_property("/log");

  const rclcpp::Serialization<rcl_interfaces::msg::Log> serialization;
  rcl_interfaces::msg::Log msg;
  rclcpp::SerializedMessage serialized;

  serialization.serialize_message(&msg, &serialized);
  EXPECT_NO_THROW(display.handle(serialized));
  EXPECT_EQ(display.num_received, 1);
  EXPECT_EQ(display.num_logged, 0);

  msg.msg = "valid";
  serialization.serialize_message(&msg, &serialized);
  EXPECT_NO_THROW(display.handle(serialized));
  EXPECT_EQ(display.num_logged, 1);

  // Messages are ignored until the topic is specified.
  ThrowingDisplay unconfigured;
  unconfigured.initialize(std::make_shared<rerun::RecordingStream>("test_display"));
  EXPECT_NO_THROW(unconfigured.handle(serialized));
  EXPECT_EQ(unconfigured.num_received, 0);

  // Truncated data can't be deserialized.
  serialized.get_rcl_serialized_message().buffer_length = 6;
  EXPECT_NO_THROW(display.handle(serialized));
  EXPECT_EQ(display.num_received, 2);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
