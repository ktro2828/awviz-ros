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

#include <cstddef>
#include <memory>
#include <string>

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
   * @param manager Manager to display messages.
   * @return Number of messages passed to the manager.
   * @throw std::exception if the bag is corrupted.
   */
  size_t read(VisualizationManager & manager);

private:
  std::unique_ptr<rosbag2_cpp::Reader> reader_;  //!< Reader of the bag.
};
}  // namespace awviz_common

#endif  // AWVIZ_COMMON__BAG_READER_HPP_
