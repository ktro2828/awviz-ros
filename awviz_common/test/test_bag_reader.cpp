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

#include "awviz_common/bag_reader.hpp"

#include <rclcpp/serialization.hpp>
#include <rosbag2_cpp/writer.hpp>
#include <rosbag2_storage/storage_options.hpp>
#include <rosbag2_transport/reader_writer_factory.hpp>
#include <rosbag2_transport/record_options.hpp>

#include <std_msgs/msg/string.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

#include <gtest/gtest.h>
#include <unistd.h>

#include <algorithm>
#include <exception>
#include <filesystem>
#include <memory>
#include <string>

namespace
{
/**
 * @brief Test fixture which has a temporary directory to write bags.
 */
class BagReaderTest : public testing::TestWithParam<std::string>
{
protected:
  void SetUp() override
  {
    const auto * info = testing::UnitTest::GetInstance()->current_test_info();
    auto name = std::string(info->test_suite_name()) + "_" + info->name();
    std::replace(name.begin(), name.end(), '/', '_');
    directory_ =
      std::filesystem::temp_directory_path() / ("awviz_" + name + "_" + std::to_string(::getpid()));
    std::filesystem::remove_all(directory_);
  }

  void TearDown() override { std::filesystem::remove_all(directory_); }

  /**
   * @brief Write a bag containing transforms and a topic that is not displayed.
   * @param storage_id Storage ID.
   * @param is_compressed Set true to compress each message.
   */
  void write_bag(const std::string & storage_id, bool is_compressed = false) const
  {
    rosbag2_storage::StorageOptions options;
    options.uri = directory_.string();
    options.storage_id = storage_id;
    rosbag2_transport::RecordOptions record_options;
    if (is_compressed) {
      record_options.compression_mode = "message";
      record_options.compression_format = "zstd";
      record_options.compression_queue_size = 0;  // not to drop messages
    }
    const auto writer = rosbag2_transport::ReaderWriterFactory::make_writer(record_options);
    writer->open(options);

    tf2_msgs::msg::TFMessage tf;
    tf.transforms.resize(1);
    tf.transforms[0].header.frame_id = "map";
    tf.transforms[0].child_frame_id = "base_link";
    for (int i = 1; i <= 3; ++i) {
      tf.transforms[0].header.stamp = rclcpp::Time(i, 0);
      writer->write(tf, "/tf", rclcpp::Time(i, 0));
      writer->write(std_msgs::msg::String(), "/chatter", rclcpp::Time(i, 0));
    }
  }

  /**
   * @brief Return the path of the file in the bag.
   */
  std::string bag_file() const
  {
    for (const auto & entry : std::filesystem::directory_iterator(directory_)) {
      if (entry.path().extension() != ".yaml") {
        return entry.path().string();
      }
    }
    return "";
  }

  std::filesystem::path directory_;
  awviz_common::VisualizationManager manager_{
    std::make_shared<rerun::RecordingStream>("test_bag_reader")};
};
}  // namespace

TEST_P(BagReaderTest, ReadsDisplayedTopics)
{
  write_bag(GetParam());
  EXPECT_EQ(awviz_common::BagReader(directory_.string()).read(manager_), 3u);
  EXPECT_EQ(awviz_common::BagReader(bag_file()).read(manager_), 3u);
}

TEST_P(BagReaderTest, ReadsCompressedBag)
{
  try {
    write_bag(GetParam(), true);
  } catch (const std::exception & e) {
    // The MCAP plugin in Humble can't write compressed messages.
    ASSERT_EQ(GetParam(), "mcap") << e.what();
    GTEST_SKIP() << e.what();
  }

  EXPECT_EQ(awviz_common::BagReader(directory_.string()).read(manager_), 3u);

  // rosbag2 reads compressed data as is if the file is specified.
  EXPECT_THROW(awviz_common::BagReader{bag_file()}, std::exception);
}

INSTANTIATE_TEST_SUITE_P(Storage, BagReaderTest, testing::Values("mcap", "sqlite3"));

TEST_F(BagReaderTest, ThrowsForInvalidPath)
{
  EXPECT_THROW(awviz_common::BagReader(directory_.string()), std::exception);

  // Directory without any bag
  std::filesystem::create_directory(directory_);
  EXPECT_THROW(awviz_common::BagReader(directory_.string()), std::exception);
}
