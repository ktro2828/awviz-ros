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

#include "awviz_plugin/robot_description/robot_description_display.hpp"

#include "awviz_plugin/robot_description/mesh.hpp"

#include <urdf/model.h>

#include <algorithm>
#include <cstdint>
#include <iterator>
#include <memory>
#include <optional>
#include <set>
#include <stdexcept>
#include <string>
#include <utility>

namespace awviz_plugin
{
namespace
{
static const rerun::Color DEFAULT_COLOR(255, 255, 255);  // white

/**
 * @brief Return the color of the material, or std::nullopt if it is not specified.
 */
std::optional<rerun::Color> to_color(const urdf::MaterialSharedPtr & material)
{
  // NOTE: Textures in URDF are not supported, and the color is black if only it is specified.
  if (!material || !material->texture_filename.empty()) {
    return std::nullopt;
  }

  const auto to_uint8 = [](float value) {
    return static_cast<uint8_t>(std::clamp(value, 0.0f, 1.0f) * 255.0f + 0.5f);
  };
  const auto & color = material->color;
  return rerun::Color(to_uint8(color.r), to_uint8(color.g), to_uint8(color.b), to_uint8(color.a));
}

/**
 * @brief Return the name of the geometry type.
 */
std::string geometry_name(const urdf::Geometry & geometry)
{
  switch (geometry.type) {
    case urdf::Geometry::BOX:
      return "box";
    case urdf::Geometry::CYLINDER:
      return "cylinder";
    case urdf::Geometry::SPHERE:
      return "sphere";
    default:
      return "mesh";
  }
}

/**
 * @brief Return the pose of the geometry in the frame of its link.
 */
rerun::InstancePoses3D to_instance_pose(const urdf::Pose & pose)
{
  const auto & p = pose.position;
  const auto & q = pose.rotation;
  return rerun::InstancePoses3D()
    .with_translations(rerun::components::Translation3D(
      static_cast<float>(p.x), static_cast<float>(p.y), static_cast<float>(p.z)))
    .with_quaternions(rerun::components::RotationQuat(rerun::Quaternion::from_wxyz(
      static_cast<float>(q.w), static_cast<float>(q.x), static_cast<float>(q.y),
      static_cast<float>(q.z))));
}
}  // namespace

RobotDescriptionDisplay::RobotDescriptionDisplay()
: awviz_common::RosTopicDisplay<std_msgs::msg::String>()
{
}

void RobotDescriptionDisplay::log_message(std_msgs::msg::String::ConstSharedPtr msg)
{
  // The same URDF can be published again, e.g. when parameters of robot_state_publisher are set.
  if (msg->data == description_) {
    return;
  }

  urdf::Model model;
  if (!model.initString(msg->data)) {
    throw std::runtime_error("invalid URDF");
  }

  std::set<std::string> entities;
  std::set<std::string> failed_files;
  for (const auto & [name, link] : model.links_) {
    for (size_t i = 0; i < link->visual_array.size(); ++i) {
      const auto & visual = link->visual_array[i];
      if (!visual || !visual->geometry) {
        continue;
      }

      const auto entity_path =
        property_.entity() +
        rerun::new_entity_path({name, geometry_name(*visual->geometry) + "_" + std::to_string(i)});
      for (const auto & entity : log_visual(entity_path, *visual, failed_files)) {
        frame_logger_->log_frame(entity, name, true);
        entities.insert(entity);
      }
    }
  }

  // NOTE: Don't clear entities displayed again. If an entity is cleared and logged at once, the
  // viewer can receive them in the reverse order and doesn't display it. For the same reason, the
  // entity path includes the type of the geometry, which always has the same fields.
  std::set<std::string> removed;
  std::set_difference(
    entities_.begin(), entities_.end(), entities.begin(), entities.end(),
    std::inserter(removed, removed.end()));
  clear(removed);
  entities_ = std::move(entities);
  description_ = msg->data;

  if (!failed_files.empty()) {
    std::string message = "Failed to load meshes or textures of " + property_.topic() + ":";
    for (const auto & file : failed_files) {
      message += "\n- " + file;
    }
    RCLCPP_WARN_STREAM(node_->get_logger(), message);
    log_warning_text(message);
  }
}

std::vector<std::string> RobotDescriptionDisplay::log_visual(
  const std::string & entity_path, const urdf::Visual & visual,
  std::set<std::string> & failed_files)
{
  const auto color = to_color(visual.material);
  auto pose = to_instance_pose(visual.origin);

  switch (visual.geometry->type) {
    case urdf::Geometry::BOX: {
      const auto & size = std::static_pointer_cast<urdf::Box>(visual.geometry)->dim;
      stream_->log_static(
        entity_path, pose,
        rerun::Boxes3D::from_sizes(
          {{static_cast<float>(size.x), static_cast<float>(size.y), static_cast<float>(size.z)}})
          .with_colors(color.value_or(DEFAULT_COLOR))
          .with_fill_mode(rerun::FillMode::Solid));
      return {entity_path};
    }
    case urdf::Geometry::CYLINDER: {
      const auto cylinder = std::static_pointer_cast<urdf::Cylinder>(visual.geometry);
      stream_->log_static(
        entity_path, pose,
        rerun::Cylinders3D::from_lengths_and_radii(
          {static_cast<float>(cylinder->length)}, {static_cast<float>(cylinder->radius)})
          .with_colors(color.value_or(DEFAULT_COLOR))
          .with_fill_mode(rerun::FillMode::Solid));
      return {entity_path};
    }
    case urdf::Geometry::SPHERE: {
      const auto sphere = std::static_pointer_cast<urdf::Sphere>(visual.geometry);
      stream_->log_static(
        entity_path, pose,
        rerun::Ellipsoids3D::from_radii({static_cast<float>(sphere->radius)})
          .with_colors(color.value_or(DEFAULT_COLOR))
          .with_fill_mode(rerun::FillMode::Solid));
      return {entity_path};
    }
    case urdf::Geometry::MESH: {
      const auto mesh = std::static_pointer_cast<urdf::Mesh>(visual.geometry);
      const auto path = resolve_mesh_uri(mesh->filename);
      auto parts = path ? load_meshes(*path) : std::vector<Mesh>();
      if (parts.empty()) {
        failed_files.insert(mesh->filename);
        return {};
      }

      const auto & scale = mesh->scale;
      pose = std::move(pose).with_scales(rerun::components::Scale3D(
        static_cast<float>(scale.x), static_cast<float>(scale.y), static_cast<float>(scale.z)));

      std::vector<std::string> entity_paths;
      for (auto & part : parts) {
        // NOTE: Overwrite all fields, because the previous mesh can have the texture.
        auto archetype = rerun::Mesh3D::clear_fields()
                           .with_vertex_positions(part.positions)
                           .with_triangle_indices(part.triangles)
                           .with_vertex_normals(part.normals);
        if (color) {
          // The material in URDF is used instead of the ones in the mesh file.
          std::fill(part.colors.begin(), part.colors.end(), *color);
        } else if (part.texture) {
          const auto & texture = *part.texture;
          archetype = std::move(archetype)
                        .with_vertex_texcoords(part.texcoords)
                        .with_albedo_texture_buffer(rerun::components::ImageBuffer(texture.data))
                        .with_albedo_texture_format(rerun::components::ImageFormat(
                          {texture.width, texture.height}, rerun::ColorModel::RGB,
                          rerun::ChannelDatatype::U8));
        } else if (!part.texture_name.empty()) {
          failed_files.insert(mesh->filename + " (" + part.texture_name + ")");
        }
        archetype = std::move(archetype).with_vertex_colors(part.colors);

        const auto index = entity_paths.size();
        entity_paths.push_back(
          index == 0 ? entity_path : entity_path + "_" + std::to_string(index));
        stream_->log_static(entity_paths.back(), archetype, pose);
      }
      return entity_paths;
    }
    default:
      return {};
  }
}

void RobotDescriptionDisplay::clear(const std::set<std::string> & entity_paths)
{
  // NOTE: `rerun::Clear` has no effect on static data, so that it needs to be overwritten.
  for (const auto & entity_path : entity_paths) {
    stream_->log_static(
      entity_path, rerun::Mesh3D::clear_fields(), rerun::Boxes3D::clear_fields(),
      rerun::Cylinders3D::clear_fields(), rerun::Ellipsoids3D::clear_fields(),
      rerun::InstancePoses3D::clear_fields());
  }
}
}  // namespace awviz_plugin

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(awviz_plugin::RobotDescriptionDisplay, awviz_common::Display);
