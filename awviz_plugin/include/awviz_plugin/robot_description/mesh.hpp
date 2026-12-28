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

#ifndef AWVIZ_PLUGIN__ROBOT_DESCRIPTION__MESH_HPP_
#define AWVIZ_PLUGIN__ROBOT_DESCRIPTION__MESH_HPP_

#include <rerun.hpp>

#include <cstdint>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

namespace awviz_plugin
{
/**
 * @brief Resolve the URI of a mesh written in URDF.
 * @param uri `package://<package>/<path>`, `file://<path>` or an absolute path.
 * @return Path to the file or std::nullopt if the URI is not supported or the package is not found.
 */
std::optional<std::filesystem::path> resolve_mesh_uri(const std::string & uri);

/**
 * @brief RGB image of a texture.
 */
struct Texture
{
  std::vector<uint8_t> data;  //!< Pixels in the order of RGB.
  uint32_t width{0};          //!< Width in pixels.
  uint32_t height{0};         //!< Height in pixels.
};

/**
 * @brief Triangles sharing a texture.
 */
struct Mesh
{
  std::vector<rerun::Position3D> positions;                   //!< Positions of vertices.
  std::vector<rerun::components::Vector3D> normals;           //!< Normals of vertices.
  std::vector<rerun::Color> colors;                           //!< Colors of vertices.
  std::vector<rerun::components::Texcoord2D> texcoords;       //!< Texture coordinates of vertices.
  std::vector<rerun::components::TriangleIndices> triangles;  //!< Indices of vertices.
  std::string texture_name;        //!< Name of the texture, or empty if it doesn't have a texture.
  std::optional<Texture> texture;  //!< Texture, or std::nullopt if it can't be loaded.
};

/**
 * @brief Load a mesh file in the same way as RViz, i.e. the up axis of COLLADA is ignored.
 * @param path Path to the file in a format supported by Assimp, e.g. COLLADA, STL, OBJ and glTF.
 * @return Meshes for each texture. It is empty if the file can't be loaded or has no triangles.
 */
std::vector<Mesh> load_meshes(const std::filesystem::path & path);
}  // namespace awviz_plugin

#endif  // AWVIZ_PLUGIN__ROBOT_DESCRIPTION__MESH_HPP_
