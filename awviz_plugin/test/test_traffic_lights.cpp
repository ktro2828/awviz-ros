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

#include <autoware_lanelet2_extension/regulatory_elements/autoware_traffic_light.hpp>
#include <awviz_plugin/autoware_map/traffic_light_map.hpp>
#include <awviz_plugin/autoware_perception/traffic_light_shapes.hpp>
#include <awviz_plugin/autoware_perception/traffic_lights_display.hpp>

#include <gtest/gtest.h>

#include <cstdint>
#include <string>
#include <vector>

namespace
{
using autoware_perception_msgs::msg::TrafficLightElement;
using autoware_perception_msgs::msg::TrafficSignalElement;

template <typename ElementT = TrafficLightElement>
ElementT make_element(uint8_t color, uint8_t shape, uint8_t status = ElementT::SOLID_ON)
{
  ElementT element;
  element.color = color;
  element.shape = shape;
  element.status = status;
  return element;
}

/**
 * @brief Create a map whose groups 10 and 11 share the traffic light 1.
 */
awviz_plugin::TrafficLightMap make_map()
{
  awviz_plugin::TrafficLight light;
  light.origin = {0.0, 0.0, 5.0};
  light.right = {1.0, 0.0, 0.0};
  light.width = 1.2;
  light.height = 0.45;
  light.is_pedestrian = false;
  light.bulbs = {
    {TrafficLightElement::GREEN, TrafficLightElement::CIRCLE, 0.2, 0.2},
    {TrafficLightElement::AMBER, TrafficLightElement::CIRCLE, 0.6, 0.2},
    {TrafficLightElement::RED, TrafficLightElement::CIRCLE, 1.0, 0.2},
    {TrafficLightElement::GREEN, TrafficLightElement::LEFT_ARROW, 0.2, -0.2}};

  awviz_plugin::TrafficLightMap map;
  map.frame_id = "map";
  map.lights.emplace(1, light);
  map.groups = {{10, {1}}, {11, {1}}};
  return map;
}

std::vector<size_t> get_lit_lamps(const awviz_plugin::TrafficLightShapes & shapes)
{
  std::vector<size_t> output;
  const auto lamps = shapes.lamps(1);
  for (size_t i = 0; i < lamps.size(); ++i) {
    if (lamps[i].is_lit) {
      output.push_back(i);
    }
  }
  return output;
}

awviz_plugin::TrafficLight convert_light(const lanelet::LineStringOrPolygon3d & primitive)
{
  lanelet::LaneletMap lanelet_map;
  lanelet_map.add(lanelet::autoware::AutowareTrafficLight::make(10, {}, {primitive}));
  return awviz_plugin::convert_traffic_lights(lanelet_map, "map").lights.at(primitive.id());
}

using Elements = std::vector<TrafficLightElement>;
}  // namespace

TEST(TrafficLightsTest, ConvertMap)
{
  lanelet::LineString3d first(
    1, {lanelet::Point3d(2, 0.0, 0.0, 5.0), lanelet::Point3d(3, 0.0, 1.2, 5.0)});
  first.attributes()["height"] = "0.9";
  const lanelet::LineString3d second(
    4, {lanelet::Point3d(5, 0.0, 5.0, 5.0), lanelet::Point3d(6, 0.0, 6.2, 5.0)});

  lanelet::Point3d circle(7, 0.0, 0.2, 5.7);
  circle.attributes()["color"] = "green";
  lanelet::Point3d right(8, 0.0, 1.0, 5.2);
  right.attributes()["color"] = "green";
  right.attributes()["arrow"] = "right";
  lanelet::Point3d straight(9, 0.0, 0.6, 5.2);
  straight.attributes()["color"] = "green";
  straight.attributes()["arrow"] = "straight";
  const lanelet::LineString3d bulbs(20, {circle, right, straight});

  lanelet::LaneletMap lanelet_map;
  lanelet_map.add(
    lanelet::autoware::AutowareTrafficLight::make(10, {}, {second, first}, {}, {bulbs}));
  // The other group doesn't have the bulbs
  lanelet_map.add(lanelet::autoware::AutowareTrafficLight::make(11, {}, {first}));

  const auto map = awviz_plugin::convert_traffic_lights(lanelet_map, "map");
  EXPECT_EQ(map.frame_id, "map");
  EXPECT_EQ(map.groups.at(10), (std::vector<int64_t>{4, 1}));
  EXPECT_EQ(map.groups.at(11), (std::vector<int64_t>{1}));

  const auto & light = map.lights.at(1);
  EXPECT_NEAR(light.right.y(), 1.0, 1e-6);
  EXPECT_NEAR(light.width, 1.2, 1e-6);
  EXPECT_NEAR(light.height, 0.9, 1e-6);
  EXPECT_FALSE(light.is_pedestrian);
  ASSERT_EQ(light.bulbs.size(), 3u);
  EXPECT_EQ(light.bulbs[0].color, TrafficLightElement::GREEN);
  EXPECT_EQ(light.bulbs[0].shape, TrafficLightElement::CIRCLE);
  EXPECT_NEAR(light.bulbs[0].x, 0.2, 1e-6);
  EXPECT_NEAR(light.bulbs[0].z, 0.7, 1e-6);
  EXPECT_EQ(light.bulbs[1].shape, TrafficLightElement::RIGHT_ARROW);
  EXPECT_EQ(light.bulbs[2].shape, TrafficLightElement::UP_ARROW);
}

TEST(TrafficLightsTest, FitHousing)
{
  // Circles are on the bottom edge, and the arrow is at the same position as the red one
  const lanelet::LineString3d line(
    1, {lanelet::Point3d(2, 0.0, 0.0, 5.0), lanelet::Point3d(3, 1.2, 0.0, 5.0)});
  lanelet::Point3d green(4, 0.2, 0.0, 5.0);
  green.attributes()["color"] = "green";
  lanelet::Point3d red(5, 1.0, 0.0, 5.0);
  red.attributes()["color"] = "red";
  lanelet::Point3d arrow(6, 1.0, 0.0, 5.0);
  arrow.attributes()["color"] = "green";
  arrow.attributes()["arrow"] = "right";
  const lanelet::LineString3d bulbs(7, {green, red, arrow});

  lanelet::LaneletMap lanelet_map;
  lanelet_map.add(lanelet::autoware::AutowareTrafficLight::make(10, {}, {line}, {}, {bulbs}));
  const auto light = awviz_plugin::convert_traffic_lights(lanelet_map, "map").lights.at(1);

  ASSERT_EQ(light.bulbs.size(), 3u);
  EXPECT_NEAR(light.origin.x() + light.bulbs[0].x, 0.2, 1e-6);
  EXPECT_NEAR(light.origin.z() + light.bulbs[0].z, 5.0, 1e-6);
  EXPECT_NEAR(light.bulbs[0].z, light.height / 2.0, 1e-6);
  EXPECT_LT(light.bulbs[1].x, light.width);
  EXPECT_LT(light.bulbs[2].z, 0.0);
}

TEST(TrafficLightsTest, StandardBulbs)
{
  // Green, yellow and red from the left
  const auto light = convert_light(lanelet::LineString3d(
    1, {lanelet::Point3d(2, 0.0, 0.0, 5.0), lanelet::Point3d(3, 1.2, 0.0, 5.0)}));
  ASSERT_EQ(light.bulbs.size(), 3u);
  EXPECT_EQ(light.bulbs[0].color, TrafficLightElement::GREEN);
  EXPECT_EQ(light.bulbs[2].color, TrafficLightElement::RED);
  EXPECT_LT(light.bulbs[0].x, light.bulbs[2].x);

  // Red is above green
  lanelet::LineString3d line(
    1, {lanelet::Point3d(2, 0.0, 0.0, 3.0), lanelet::Point3d(3, 0.4, 0.0, 3.0)});
  line.attributes()["subtype"] = "red_green";
  const auto pedestrian = convert_light(line);
  EXPECT_TRUE(pedestrian.is_pedestrian);
  ASSERT_EQ(pedestrian.bulbs.size(), 2u);
  EXPECT_EQ(pedestrian.bulbs[0].color, TrafficLightElement::RED);
  EXPECT_GT(pedestrian.bulbs[0].z, pedestrian.bulbs[1].z);
}

TEST(TrafficLightsTest, CrosswalkLights)
{
  // Both traffic lights are drawn in the same direction without the subtype for pedestrians
  const lanelet::LineString3d south(
    1, {lanelet::Point3d(2, 0.0, 0.0, 3.0), lanelet::Point3d(3, 0.4, 0.0, 3.0)});
  const lanelet::LineString3d north(
    4, {lanelet::Point3d(5, 0.0, 10.0, 3.0), lanelet::Point3d(6, 0.4, 10.0, 3.0)});
  const auto element = lanelet::autoware::AutowareTrafficLight::make(10, {}, {south, north});

  lanelet::Lanelet crosswalk(
    7,
    lanelet::LineString3d(
      8, {lanelet::Point3d(9, -1.0, 1.0, 0.0), lanelet::Point3d(11, -1.0, 9.0, 0.0)}),
    lanelet::LineString3d(
      12, {lanelet::Point3d(13, 1.0, 1.0, 0.0), lanelet::Point3d(14, 1.0, 9.0, 0.0)}));
  crosswalk.attributes()["subtype"] = "crosswalk";
  crosswalk.addRegulatoryElement(element);
  lanelet::LaneletMap lanelet_map;
  lanelet_map.add(crosswalk);

  const auto map = awviz_plugin::convert_traffic_lights(lanelet_map, "map");
  for (const auto id : {1, 4}) {
    const auto & light = map.lights.at(id);
    EXPECT_TRUE(light.is_pedestrian);
    EXPECT_EQ(light.bulbs.size(), 2u);
  }
  // The south one is turned to the north
  EXPECT_NEAR(map.lights.at(1).right.x(), -1.0, 1e-6);
  EXPECT_NEAR(map.lights.at(1).origin.x(), 0.4, 1e-6);
  EXPECT_NEAR(map.lights.at(4).right.x(), 1.0, 1e-6);
}

TEST(TrafficLightsTest, ConvertPolygon)
{
  const auto light = convert_light(lanelet::Polygon3d(
    1, {lanelet::Point3d(2, 0.0, 0.0, 5.0), lanelet::Point3d(3, 1.2, 0.0, 5.0),
        lanelet::Point3d(4, 1.2, 0.0, 5.5), lanelet::Point3d(5, 0.0, 0.0, 5.5)}));
  EXPECT_NEAR(light.origin.z(), 5.0, 1e-6);
  EXPECT_NEAR(light.width, 1.2, 1e-6);
  EXPECT_NEAR(light.height, 0.5, 1e-6);
}

TEST(TrafficLightsTest, InvalidHousing)
{
  // The standard size is used
  lanelet::LineString3d line(1, {lanelet::Point3d(2, 0.0, 0.0, 5.0)});
  line.attributes()["height"] = "nan";
  const auto light = convert_light(line);
  EXPECT_GT(light.width, 0.1);
  EXPECT_GT(light.height, 0.1);
}

TEST(TrafficLightsTest, LitLamps)
{
  const auto map = make_map();
  awviz_plugin::TrafficLightShapes shapes;
  EXPECT_TRUE(shapes.add(
    map, 10,
    Elements{
      make_element(TrafficLightElement::RED, TrafficLightElement::CIRCLE),
      make_element(TrafficLightElement::GREEN, TrafficLightElement::LEFT_ARROW)}));
  EXPECT_EQ(shapes.lamps(1).size(), 4u);
  EXPECT_EQ(get_lit_lamps(shapes), (std::vector<size_t>{2, 3}));
}

TEST(TrafficLightsTest, UnlitLamps)
{
  const auto map = make_map();
  awviz_plugin::TrafficLightShapes shapes;
  EXPECT_TRUE(shapes.add(
    map, 10,
    Elements{
      make_element(
        TrafficLightElement::RED, TrafficLightElement::CIRCLE, TrafficLightElement::SOLID_OFF),
      make_element(TrafficLightElement::UNKNOWN, TrafficLightElement::UNKNOWN)}));
  EXPECT_EQ(shapes.lamps(1).size(), 4u);
  EXPECT_TRUE(get_lit_lamps(shapes).empty());
}

TEST(TrafficLightsTest, SharedTrafficLight)
{
  // Signals of groups are merged
  const auto map = make_map();
  awviz_plugin::TrafficLightShapes shapes;
  const auto red = make_element(TrafficLightElement::RED, TrafficLightElement::CIRCLE);
  const auto left = make_element(TrafficLightElement::GREEN, TrafficLightElement::LEFT_ARROW);
  shapes.add(map, 10, Elements{red});
  shapes.add(map, 11, Elements{red, left});
  EXPECT_EQ(shapes.lamps(1).size(), 4u);
  EXPECT_EQ(get_lit_lamps(shapes), (std::vector<size_t>{2, 3}));
}

TEST(TrafficLightsTest, SignalsWithoutBulbs)
{
  // Lamps are added below the housing without overlapping
  const auto map = make_map();
  awviz_plugin::TrafficLightShapes shapes;
  const auto right = make_element(TrafficLightElement::GREEN, TrafficLightElement::RIGHT_ARROW);
  const auto up_right =
    make_element(TrafficLightElement::GREEN, TrafficLightElement::UP_RIGHT_ARROW);
  shapes.add(map, 10, Elements{right, right, up_right});
  const auto lamps = shapes.lamps(1);
  ASSERT_EQ(lamps.size(), 6u);
  EXPECT_LT(lamps[4].bulb.z, 0.0);
  EXPECT_LT(lamps[5].bulb.z, lamps[4].bulb.z);
}

template <typename DisplayT>
struct TestDisplay : public DisplayT
{
  using DisplayT::add_signals;
};

TEST(TrafficLightsTest, FindGroups)
{
  const auto map = make_map();

  autoware_perception_msgs::msg::TrafficSignalArray signals;
  signals.signals.resize(2);
  signals.signals[0].traffic_signal_id = 10;
  signals.signals[0].elements = {
    make_element<TrafficSignalElement>(TrafficSignalElement::RED, TrafficSignalElement::CIRCLE)};
  signals.signals[1].traffic_signal_id = 12;
  awviz_plugin::TrafficLightShapes signal_shapes;
  const TestDisplay<awviz_plugin::TrafficSignalArrayDisplay> signal_display;
  EXPECT_EQ(signal_display.add_signals(signals, map, signal_shapes), 1u);
  EXPECT_EQ(get_lit_lamps(signal_shapes).size(), 1u);

  autoware_perception_msgs::msg::TrafficLightGroupArray groups;
  groups.traffic_light_groups.resize(2);
  groups.traffic_light_groups[0].traffic_light_group_id = 10;
  groups.traffic_light_groups[0].elements = {
    make_element(TrafficLightElement::RED, TrafficLightElement::CIRCLE)};
  groups.traffic_light_groups[1].traffic_light_group_id = 12;
  awviz_plugin::TrafficLightShapes group_shapes;
  const TestDisplay<awviz_plugin::TrafficLightGroupArrayDisplay> group_display;
  EXPECT_EQ(group_display.add_signals(groups, map, group_shapes), 1u);
  EXPECT_EQ(get_lit_lamps(group_shapes).size(), 1u);
}

int main(int argc, char ** argv)
{
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
