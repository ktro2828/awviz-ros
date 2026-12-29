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

#ifndef AWVIZ_COMMON__BAG_READER_HPP_
#define AWVIZ_COMMON__BAG_READER_HPP_

#include "awviz_common/visualization_manager.hpp"

#include <rosbag2_cpp/reader.hpp>
#include <rosbag2_storage/storage_options.hpp>
#include <rosbag2_storage/topic_metadata.hpp>

#include <cstddef>
#include <memory>
#include <string>
#include <vector>

namespace awviz_common
{
/**
 * @brief A class to read messages in a bag, and pass them to the manager without any ROS node.
 */
class BagReader
{
public:
  /**
   * @brief Open a bag.
   *
   * @param path Directory of the bag, or a file in it, e.g. `foo.mcap`.
   * @throw std::exception if the bag can't be opened.
   */
  explicit BagReader(const std::string & path);

  /**
   * @brief Read all messages that can be displayed as fast as possible.
   *
   * Latched topics, e.g. `/tf_static` and the vector map, are read before the others, because other
   * messages can't be displayed without them.
   *
   * @param manager Manager to display messages.
   * @return Number of messages passed to the manager.
   * @throw std::exception if the bag is corrupted.
   */
  size_t read(VisualizationManager & manager);

private:
  /**
   * @brief Open the bag from the beginning.
   */
  std::unique_ptr<rosbag2_cpp::Reader> open() const;

  /**
   * @brief Read all messages of the topics.
   * @return Number of messages passed to the manager.
   */
  size_t read(VisualizationManager & manager, const std::vector<std::string> & topics) const;

  rosbag2_storage::StorageOptions options_;             //!< Options to open the bag.
  std::vector<rosbag2_storage::TopicMetadata> topics_;  //!< Topics in the bag.
};
}  // namespace awviz_common

#endif  // AWVIZ_COMMON__BAG_READER_HPP_
