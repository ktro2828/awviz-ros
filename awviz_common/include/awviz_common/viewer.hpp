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

#ifndef AWVIZ_COMMON__VIEWER_HPP_
#define AWVIZ_COMMON__VIEWER_HPP_

#include "awviz_common/bag_reader.hpp"
#include "awviz_common/visualization_manager.hpp"

#include <rclcpp/rclcpp.hpp>
#include <rerun.hpp>

#include <memory>

namespace awviz_common
{
/**
 * @brief Application class used in a client code.
 */
class ViewerApp
{
public:
  /**
   * @brief Construct an application instance, and launch the Rerun viewer.
   */
  ViewerApp();

  /**
   * @brief Destruct an application instance.
   */
  ~ViewerApp();

  /**
   * @brief Display topics until ROS is shut down. `rclcpp::init()` must be called before this.
   */
  void run();

  /**
   * @brief Display all messages in the bag. No ROS node is created.
   * @param reader Reader of the bag.
   * @throw std::exception if the bag is corrupted, or the viewer is disconnected.
   */
  void run(BagReader & reader);

private:
  std::shared_ptr<rerun::RecordingStream> stream_;  //!< Shared pointer of `rerun::RecordingStream`.
  std::shared_ptr<VisualizationManager> manager_;   //!< Shared pointer of `VisualizationManager`.
};
}  // namespace awviz_common

#endif  // AWVIZ_COMMON__VIEWER_HPP_
