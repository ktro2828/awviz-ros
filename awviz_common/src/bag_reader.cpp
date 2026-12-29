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

#include <rclcpp/logging.hpp>
#include <rclcpp/serialized_message.hpp>
#include <rosbag2_storage/bag_metadata.hpp>
#include <rosbag2_storage/metadata_io.hpp>
#include <rosbag2_storage/storage_filter.hpp>
#include <rosbag2_storage/storage_options.hpp>
#include <rosbag2_transport/reader_writer_factory.hpp>

#include <exception>
#include <filesystem>
#include <optional>
#include <stdexcept>
#include <string>

namespace awviz_common
{
namespace
{
constexpr const char * SERIALIZATION_FORMAT = "cdr";  //!< Format that displays can deserialize.

/**
 * @brief Return the storage ID of the file, or an empty string to detect it from the metadata.
 */
std::string storage_id(const std::filesystem::path & path)
{
  const auto extension = path.extension();
  return extension == ".mcap" ? "mcap" : extension == ".db3" ? "sqlite3" : "";
}

/**
 * @brief Return true if each message is compressed.
 */
bool is_message_compressed(const rosbag2_storage::BagMetadata & metadata)
{
  return metadata.compression_mode == "MESSAGE" || metadata.compression_mode == "message";
}

/**
 * @brief Return the metadata in the directory of the file, or std::nullopt if there is no metadata.
 */
std::optional<rosbag2_storage::BagMetadata> read_directory_metadata(
  const std::filesystem::path & file)
{
  const auto directory = std::filesystem::absolute(file).parent_path().string();
  rosbag2_storage::MetadataIo metadata_io;
  try {
    if (metadata_io.metadata_file_exists(directory)) {
      return metadata_io.read_metadata(directory);
    }
  } catch (const std::exception &) {
    // The metadata is not necessary to read the file.
  }
  return std::nullopt;
}
}  // namespace

BagReader::BagReader(const std::string & path)
{
  if (!std::filesystem::exists(path)) {
    throw std::runtime_error("No such file or directory: " + path);
  }

  rosbag2_storage::StorageOptions options;
  options.uri = path;
  const bool is_file = !std::filesystem::is_directory(path);
  if (is_file) {
    options.storage_id = storage_id(path);
  }
  reader_ = rosbag2_transport::ReaderWriterFactory::make_reader(options);
  reader_->open(options);

  if (is_file) {
    // NOTE: rosbag2 decompresses messages only if the directory is specified. The metadata in the
    // directory is also needed, because MCAP files don't have this information in Humble.
    const auto directory_metadata = read_directory_metadata(path);
    if (
      is_message_compressed(reader_->get_metadata()) ||
      (directory_metadata && is_message_compressed(*directory_metadata))) {
      throw std::runtime_error("Specify the directory of the bag, because it is compressed");
    }
  }
}

size_t BagReader::read(VisualizationManager & manager)
{
  rosbag2_storage::StorageFilter filter;
  for (const auto & topic : reader_->get_all_topics_and_types()) {
    if (topic.serialization_format != SERIALIZATION_FORMAT) {
      RCLCPP_WARN_STREAM(
        rclcpp::get_logger("awviz"),
        "Ignored " << topic.name << " serialized in " << topic.serialization_format);
    } else if (manager.add_topic(topic.name, topic.type)) {
      filter.topics.push_back(topic.name);
    }
  }
  // NOTE: All topics are read if the filter is empty.
  if (filter.topics.empty()) {
    return 0;
  }
  reader_->set_filter(filter);

  size_t count = 0;
  for (; reader_->has_next(); ++count) {
    const auto msg = reader_->read_next();
    manager.handle(msg->topic_name, rclcpp::SerializedMessage(*msg->serialized_data));
  }
  return count;
}
}  // namespace awviz_common
