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

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <awviz_plugin/robot_description/mesh.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <optional>
#include <string>
#include <vector>

namespace
{
std::filesystem::path write_file(const std::string & name, const std::string & text)
{
  const auto path = std::filesystem::temp_directory_path() / name;
  std::ofstream(path) << text;
  return path;
}
}  // namespace

TEST(MeshTest, ResolvePackageUri)
{
  const std::filesystem::path share = ament_index_cpp::get_package_share_directory("std_msgs");
  EXPECT_EQ(
    awviz_plugin::resolve_mesh_uri("package://std_msgs/meshes/foo.stl"), share / "meshes/foo.stl");

  EXPECT_EQ(
    awviz_plugin::resolve_mesh_uri("package://std_msgs//meshes/foo.stl"), share / "meshes/foo.stl");

  EXPECT_EQ(awviz_plugin::resolve_mesh_uri("package://unknown_package/foo.stl"), std::nullopt);
  EXPECT_EQ(awviz_plugin::resolve_mesh_uri("package://std_msgs"), std::nullopt);
  EXPECT_EQ(awviz_plugin::resolve_mesh_uri("package:///foo.stl"), std::nullopt);
}

TEST(MeshTest, ResolveFilePath)
{
  const std::filesystem::path path = "/tmp/foo.stl";
  EXPECT_EQ(awviz_plugin::resolve_mesh_uri("file:///tmp/foo.stl"), path);
  EXPECT_EQ(awviz_plugin::resolve_mesh_uri("/tmp/foo.stl"), path);

  EXPECT_EQ(awviz_plugin::resolve_mesh_uri("meshes/foo.stl"), std::nullopt);
  EXPECT_EQ(awviz_plugin::resolve_mesh_uri("http://example.com/foo.stl"), std::nullopt);
  EXPECT_EQ(awviz_plugin::resolve_mesh_uri(""), std::nullopt);
}

TEST(MeshTest, LoadCollada)
{
  // A square written as a polygon in centimeters, whose up axis is ignored
  const auto path = write_file("awviz_test_mesh.dae", R"(<?xml version="1.0"?>
<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
  <asset><unit name="centimeter" meter="0.01"/><up_axis>Y_UP</up_axis></asset>
  <library_geometries><geometry id="square"><mesh>
    <source id="p"><float_array id="a" count="12">0 0 0 100 0 0 100 200 0 0 200 0</float_array>
      <technique_common><accessor source="#a" count="4" stride="3">
        <param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/>
      </accessor></technique_common></source>
    <vertices id="v"><input semantic="POSITION" source="#p"/></vertices>
    <polylist count="1"><input semantic="VERTEX" source="#v" offset="0"/>
      <vcount>4</vcount><p>0 1 2 3</p></polylist>
  </mesh></geometry></library_geometries>
  <library_visual_scenes><visual_scene id="s"><node><instance_geometry url="#square"/></node>
  </visual_scene></library_visual_scenes>
  <scene><instance_visual_scene url="#s"/></scene>
</COLLADA>)");
  const auto meshes = awviz_plugin::load_meshes(path);
  std::filesystem::remove(path);

  ASSERT_EQ(meshes.size(), 1u);
  const auto & mesh = meshes.front();
  EXPECT_TRUE(mesh.texture_name.empty());
  EXPECT_EQ(mesh.triangles.size(), 2u);
  EXPECT_EQ(mesh.normals.size(), mesh.positions.size());
  EXPECT_EQ(mesh.colors.size(), mesh.positions.size());

  float max_x = 0.0f;
  float max_y = 0.0f;
  for (const auto & position : mesh.positions) {
    max_x = std::max(max_x, position.x());
    max_y = std::max(max_y, position.y());
    EXPECT_NEAR(position.z(), 0.0f, 1e-5f);
  }
  EXPECT_NEAR(max_x, 1.0f, 1e-5f);
  EXPECT_NEAR(max_y, 2.0f, 1e-5f);
}

TEST(MeshTest, LoadVertexColors)
{
  const auto path = write_file("awviz_test_mesh.ply", R"(ply
format ascii 1.0
element vertex 3
property float x
property float y
property float z
property uchar red
property uchar green
property uchar blue
element face 1
property list uchar int vertex_indices
end_header
0 0 0 255 0 0
1 0 0 255 0 0
0 1 0 255 0 0
3 0 1 2
)");
  const auto meshes = awviz_plugin::load_meshes(path);
  std::filesystem::remove(path);

  ASSERT_EQ(meshes.size(), 1u);
  const auto & mesh = meshes.front();
  EXPECT_TRUE(mesh.texture_name.empty());
  for (const auto & color : mesh.colors) {
    EXPECT_EQ(color.rgba.rgba, 0xff0000ffu);
  }
}

TEST(MeshTest, LoadZeroOpacity)
{
  // Some exporters write zero for opaque materials
  const auto material = write_file("awviz_test_mesh.mtl", "newmtl red\nKd 1 0 0\nd 0\n");
  const auto path = write_file(
    "awviz_test_mesh.obj",
    "mtllib awviz_test_mesh.mtl\nv 0 0 0\nv 1 0 0\nv 0 1 0\nusemtl red\nf 1 2 3\n");
  const auto meshes = awviz_plugin::load_meshes(path);
  std::filesystem::remove(path);
  std::filesystem::remove(material);

  ASSERT_EQ(meshes.size(), 1u);
  const auto & mesh = meshes.front();
  EXPECT_TRUE(mesh.texture_name.empty());
  EXPECT_EQ(mesh.colors.front().rgba.rgba, 0xff0000ffu);
}

TEST(MeshTest, LoadTextures)
{
  // Triangles with a texture, a texture which doesn't exist, and no texture
  const auto image = write_file("awviz_test_texture.ppm", "P3\n2 1\n255\n255 0 0  0 0 255\n");
  const auto material = write_file(
    "awviz_test_mesh.mtl",
    "newmtl a\nKd 1 1 1\nmap_Kd awviz_test_texture.ppm\n"
    "newmtl b\nKd 1 1 1\nmap_Kd awviz_test_unknown.ppm\n"
    "newmtl c\nKd 0 1 0\n");
  const auto path = write_file(
    "awviz_test_mesh.obj",
    "mtllib awviz_test_mesh.mtl\nv 0 0 0\nv 1 0 0\nv 0 1 0\nvt 0.25 0.1\nvt 0.25 0.1\nvt 0.25 0.1\n"
    "usemtl a\nf 1/1 2/2 3/3\nusemtl b\nf 1/1 2/2 3/3\nusemtl c\nf 1 2 3\n");
  const auto meshes = awviz_plugin::load_meshes(path);
  std::filesystem::remove(path);
  std::filesystem::remove(material);
  std::filesystem::remove(image);

  ASSERT_EQ(meshes.size(), 3u);
  EXPECT_TRUE(meshes[0].texture_name.empty());
  EXPECT_FALSE(meshes[0].texture);
  EXPECT_EQ(meshes[0].colors.front().rgba.rgba, 0x00ff00ffu);

  EXPECT_EQ(meshes[1].texture_name, "awviz_test_texture.ppm");
  ASSERT_TRUE(meshes[1].texture);
  EXPECT_EQ(meshes[1].texture->width, 2u);
  EXPECT_EQ(meshes[1].texture->height, 1u);
  EXPECT_EQ(meshes[1].texture->data, (std::vector<uint8_t>{255, 0, 0, 0, 0, 255}));
  // The origin is the top left corner of the image
  ASSERT_EQ(meshes[1].texcoords.size(), meshes[1].positions.size());
  EXPECT_NEAR(meshes[1].texcoords.front().uv.xy[0], 0.25f, 1e-5f);
  EXPECT_NEAR(meshes[1].texcoords.front().uv.xy[1], 0.9f, 1e-5f);

  EXPECT_EQ(meshes[2].texture_name, "awviz_test_unknown.ppm");
  EXPECT_FALSE(meshes[2].texture);
}

TEST(MeshTest, LoadInvalidFile)
{
  const auto path = write_file("awviz_test_mesh.stl", "invalid");
  EXPECT_TRUE(awviz_plugin::load_meshes(path).empty());
  std::filesystem::remove(path);
  EXPECT_TRUE(awviz_plugin::load_meshes(path).empty());
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
