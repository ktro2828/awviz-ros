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

#include <awviz_common/bag_reader.hpp>
#include <awviz_common/viewer.hpp>
#include <rerun/third_party/cxxopts.hpp>

#include <exception>
#include <iostream>
#include <string>
#include <vector>

int main(int argc, char ** argv)
{
  cxxopts::Options options("awviz", "A 3D ROS viewer for Autoware powered by Rerun.");
  // clang-format off
  options.add_options()
    ("h,help", "Print usage.")
    ("bag", "Bag to display, e.g. foo.mcap. Topics are subscribed if it is omitted.",
      cxxopts::value<std::string>())
  ;
  options.parse_positional({"bag"});
  options.positional_help("[bag]").show_positional_help();
  // clang-format on

  // Exclude ROS arguments (e.g. `--ros-args -p use_sim_time:=true`), which are handled by rclcpp.
  const auto non_ros_args = rclcpp::remove_ros_arguments(argc, argv);
  std::vector<const char *> non_ros_argv;
  non_ros_argv.reserve(non_ros_args.size());
  for (const auto & arg : non_ros_args) {
    non_ros_argv.push_back(arg.c_str());
  }

  cxxopts::ParseResult args;
  try {
    args = options.parse(static_cast<int>(non_ros_argv.size()), non_ros_argv.data());
  } catch (const std::exception & e) {
    std::cerr << e.what() << std::endl;
    return 1;
  }

  if (args.count("help")) {
    std::cout << options.help() << std::endl;
    exit(0);
  }

  if (!args.unmatched().empty()) {
    std::cerr << "Only one bag can be specified. Specify the directory to load a split bag."
              << std::endl;
    return 1;
  }

  if (args.count("bag")) {
    try {
      // Open the bag first not to launch the viewer if the path is invalid.
      awviz_common::BagReader reader(args["bag"].as<std::string>());
      awviz_common::ViewerApp app;
      app.run(reader);
    } catch (const std::exception & e) {
      std::cerr << "Failed to load the bag: " << e.what() << std::endl;
      return 1;
    }
    return 0;
  }

  rclcpp::init(argc, argv);
  awviz_common::ViewerApp app;
  app.run();
}
