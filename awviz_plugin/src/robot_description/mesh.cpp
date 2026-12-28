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

#include "awviz_plugin/robot_description/mesh.hpp"

#include <ament_index_cpp/get_package_prefix.hpp>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <assimp/Importer.hpp>
#include <opencv2/opencv.hpp>

#include <assimp/config.h>
#include <assimp/material.h>
#include <assimp/postprocess.h>
#include <assimp/scene.h>
#include <assimp/texture.h>

#include <algorithm>
#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace awviz_plugin
{
namespace
{
rerun::Color to_color(const aiColor4D & color)
{
  const auto to_uint8 = [](float value) {
    return static_cast<uint8_t>(std::clamp(value, 0.0f, 1.0f) * 255.0f + 0.5f);
  };
  return rerun::Color(to_uint8(color.r), to_uint8(color.g), to_uint8(color.b), to_uint8(color.a));
}

/**
 * @brief Return the diffuse color of the material.
 */
rerun::Color to_color(const aiMaterial & material)
{
  aiColor4D color(1.0f, 1.0f, 1.0f, 1.0f);
  // NOTE: The color is multiplied by the texture.
  material.Get(AI_MATKEY_COLOR_DIFFUSE, color);
  float opacity = 1.0f;
  // NOTE: Some exporters write zero for opaque materials, and invisible meshes are meaningless.
  if (material.Get(AI_MATKEY_OPACITY, opacity) == AI_SUCCESS && opacity > 0.0f) {
    color.a = opacity;
  }
  return to_color(color);
}

/**
 * @brief Return the name of the diffuse texture, or an empty string if the mesh is not textured.
 */
std::string texture_name(const aiScene & scene, const aiMesh & mesh)
{
  aiString name;
  if (
    !mesh.HasTextureCoords(0) || scene.mMaterials[mesh.mMaterialIndex]->GetTexture(
                                   aiTextureType_DIFFUSE, 0, &name) != AI_SUCCESS) {
    return "";
  }
  return name.C_Str();
}

/**
 * @brief Load the texture embedded in the scene or written in another file.
 * @param directory Directory of the mesh file.
 */
std::optional<Texture> load_texture(
  const aiScene & scene, std::string name, const std::filesystem::path & directory)
{
  cv::Mat image;
  try {
    if (const auto * embedded = scene.GetEmbeddedTexture(name.c_str())) {
      const auto width = static_cast<int>(embedded->mWidth);
      const auto height = static_cast<int>(embedded->mHeight);
      if (height == 0) {
        // Compressed image, whose size in bytes is the width
        image = cv::imdecode(cv::Mat(1, width, CV_8UC1, embedded->pcData), cv::IMREAD_COLOR);
      } else {
        cv::cvtColor(cv::Mat(height, width, CV_8UC4, embedded->pcData), image, cv::COLOR_BGRA2BGR);
      }
    } else {
      std::replace(name.begin(), name.end(), '\\', '/');  // written on Windows
      image = cv::imread((directory / name).string(), cv::IMREAD_COLOR);
    }
    if (image.empty()) {
      return std::nullopt;
    }
    cv::cvtColor(image, image, cv::COLOR_BGR2RGB);
  } catch (const cv::Exception &) {
    return std::nullopt;
  }

  // NOTE: Images returned by OpenCV functions above are continuous.
  return Texture{
    std::vector<uint8_t>(image.datastart, image.dataend), static_cast<uint32_t>(image.cols),
    static_cast<uint32_t>(image.rows)};
}

/**
 * @brief Append meshes of the node and its children to the output for each texture.
 */
void append_node(
  const aiScene & scene, const aiNode & node, const aiMatrix4x4 & parent_transform,
  std::map<std::string, Mesh> & outputs)
{
  const auto transform = parent_transform * node.mTransformation;
  const auto normal_transform = aiMatrix3x3(transform).Inverse().Transpose();

  for (unsigned int i = 0; i < node.mNumMeshes; ++i) {
    const auto & mesh = *scene.mMeshes[node.mMeshes[i]];
    auto & output = outputs[texture_name(scene, mesh)];
    const auto offset = static_cast<uint32_t>(output.positions.size());
    const auto color = to_color(*scene.mMaterials[mesh.mMaterialIndex]);

    for (unsigned int j = 0; j < mesh.mNumVertices; ++j) {
      const auto position = transform * mesh.mVertices[j];
      const auto normal =
        mesh.HasNormals() ? (normal_transform * mesh.mNormals[j]).NormalizeSafe() : aiVector3D();
      output.positions.emplace_back(position.x, position.y, position.z);
      output.normals.emplace_back(normal.x, normal.y, normal.z);
      const auto texcoord = mesh.HasTextureCoords(0) ? mesh.mTextureCoords[0][j] : aiVector3D();
      output.texcoords.emplace_back(texcoord.x, texcoord.y);
      output.colors.push_back(mesh.HasVertexColors(0) ? to_color(mesh.mColors[0][j]) : color);
    }
    for (unsigned int j = 0; j < mesh.mNumFaces; ++j) {
      const auto & face = mesh.mFaces[j];
      if (face.mNumIndices == 3) {
        output.triangles.emplace_back(
          offset + face.mIndices[0], offset + face.mIndices[1], offset + face.mIndices[2]);
      }
    }
  }

  for (unsigned int i = 0; i < node.mNumChildren; ++i) {
    append_node(scene, *node.mChildren[i], transform, outputs);
  }
}
}  // namespace

std::optional<std::filesystem::path> resolve_mesh_uri(const std::string & uri)
{
  static const std::string package_scheme = "package://";
  static const std::string file_scheme = "file://";

  if (uri.rfind(package_scheme, 0) == 0) {
    const auto name_and_path = uri.substr(package_scheme.size());
    const auto separator = name_and_path.find('/');
    if (separator == 0 || separator == std::string::npos) {
      return std::nullopt;
    }
    try {
      const std::filesystem::path share =
        ament_index_cpp::get_package_share_directory(name_and_path.substr(0, separator));
      // An absolute path, i.e. `package://foo//bar.stl`, would replace the share directory.
      return share / std::filesystem::path(name_and_path.substr(separator)).relative_path();
    } catch (const ament_index_cpp::PackageNotFoundError &) {
      return std::nullopt;
    }
  }

  const std::filesystem::path path =
    uri.rfind(file_scheme, 0) == 0 ? uri.substr(file_scheme.size()) : uri;
  // Relative paths can't be resolved, because the topic doesn't have the path of the URDF file.
  return path.is_absolute() ? std::make_optional(path) : std::nullopt;
}

std::vector<Mesh> load_meshes(const std::filesystem::path & path)
{
  Assimp::Importer importer;
  // RViz doesn't rotate COLLADA files, and URDF files are written on that assumption.
  importer.SetPropertyBool(AI_CONFIG_IMPORT_COLLADA_IGNORE_UP_DIRECTION, true);
  // Remove points and lines.
  importer.SetPropertyInteger(
    AI_CONFIG_PP_SBP_REMOVE, aiPrimitiveType_POINT | aiPrimitiveType_LINE);

  const auto * scene = importer.ReadFile(
    path.string(), aiProcess_Triangulate | aiProcess_SortByPType | aiProcess_GenNormals |
                     aiProcess_JoinIdenticalVertices | aiProcess_FlipUVs);
  if (!scene || !scene->mRootNode) {
    return {};
  }

  std::map<std::string, Mesh> meshes;
  append_node(*scene, *scene->mRootNode, aiMatrix4x4(), meshes);

  std::vector<Mesh> output;
  for (auto & [name, mesh] : meshes) {
    if (mesh.triangles.empty()) {
      continue;
    }
    if (!name.empty()) {
      mesh.texture_name = name;
      mesh.texture = load_texture(*scene, name, path.parent_path());
    }
    output.push_back(std::move(mesh));
  }
  return output;
}
}  // namespace awviz_plugin
