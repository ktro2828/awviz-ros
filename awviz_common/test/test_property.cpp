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

#include <awviz_common/property.hpp>

#include <gtest/gtest.h>

/**
 * Test suite for `RosTopicProperty` class.
 *
 * This test case includes testing `::entity()` function expecting to return topic name.
 */
TEST(PropertyTest, EntityTopic)
{
  const std::string type{"DummyType"};
  const std::string topic{"/dummy/topic"};

  const awviz_common::RosTopicProperty property(type, topic);

  EXPECT_TRUE(property.is_initialized());
  EXPECT_EQ(property.type(), type);
  EXPECT_EQ(property.entity(), topic);
}
