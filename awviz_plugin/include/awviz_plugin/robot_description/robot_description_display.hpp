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

#ifndef AWVIZ_PLUGIN__ROBOT_DESCRIPTION__ROBOT_DESCRIPTION_DISPLAY_HPP_
#define AWVIZ_PLUGIN__ROBOT_DESCRIPTION__ROBOT_DESCRIPTION_DISPLAY_HPP_

#include <awviz_common/display.hpp>

#include <std_msgs/msg/string.hpp>

#include <urdf_model/link.h>

#include <set>
#include <string>
#include <vector>

namespace awviz_plugin
{
/**
 * @brief A display plugin for URDF in `std_msgs::msg::String`, published as `robot_description`.
 *
 * Visual geometries of each link are logged in the frame of the link. The poses of links are not
 * calculated from the URDF but received from TF, e.g. published by `robot_state_publisher`.
 */
class RobotDescriptionDisplay : public awviz_common::RosTopicDisplay<std_msgs::msg::String>
{
public:
  /**
   * @brief Construct a new object.
   */
  RobotDescriptionDisplay();

protected:
  /**
   * @brief Return the QoS profile to receive the URDF even if it was published before subscribing.
   */
  rclcpp::QoS qos() const override { return rclcpp::QoS{1}.reliable().transient_local(); }

  void log_message(std_msgs::msg::String::ConstSharedPtr msg) override;

private:
  /**
   * @brief Log a visual geometry.
   * @param entity_path Entity path of the geometry.
   * @param visual Visual geometry.
   * @param failed_files Mesh and texture files that can't be loaded are added to it.
   * @return Entity paths of the logged data. A mesh is logged to multiple entities if it has
   * multiple textures.
   */
  std::vector<std::string> log_visual(
    const std::string & entity_path, const urdf::Visual & visual,
    std::set<std::string> & failed_files);

  /**
   * @brief Clear geometries.
   * @param entity_paths Entity paths of the geometries.
   */
  void clear(const std::set<std::string> & entity_paths);

  std::string description_;         //!< URDF displayed now.
  std::set<std::string> entities_;  //!< Entity paths of geometries displayed now.
};
}  // namespace awviz_plugin

#endif  // AWVIZ_PLUGIN__ROBOT_DESCRIPTION__ROBOT_DESCRIPTION_DISPLAY_HPP_
