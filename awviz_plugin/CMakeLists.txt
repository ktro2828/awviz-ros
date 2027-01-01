cmake_minimum_required(VERSION 3.14)
project(awviz_plugin VERSION 0.3.0)

# -------- default to C++17 --------
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

# -------- create compile_commands.json --------
if(NOT CMAKE_EXPORT_COMPILE_COMMANDS)
  set(CMAKE_EXPORT_COMPILE_COMMANDS ON)
endif()

# -------- comple options --------
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# -------- find dependencies --------
find_package(ament_cmake_auto REQUIRED)
find_package(rerun_sdk REQUIRED)
find_package(assimp REQUIRED)
ament_auto_find_build_dependencies()

# -------- link targets --------
file(GLOB_RECURSE awviz_plugin_SOURCES
  ${CMAKE_CURRENT_SOURCE_DIR}/src/*.cpp
)
add_library(${PROJECT_NAME} SHARED ${awviz_plugin_SOURCES})
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(${PROJECT_NAME} awviz_common::awviz_common rerun_sdk assimp::assimp)
ament_target_dependencies(
  ${PROJECT_NAME}
  rclcpp
  ament_index_cpp
  cv_bridge
  sensor_msgs
  lanelet2_core
  autoware_lanelet2_extension
  autoware_lanelet2_utils
  autoware_map_msgs
  autoware_object_recognition_utils
  autoware_perception_msgs
  autoware_planning_msgs
  std_msgs
  urdf
)

# -------- export plugin description --------
pluginlib_export_plugin_description_file(awviz_common plugin_description.xml)

# -------- export targets --------
install(
  TARGETS ${PROJECT_NAME}
  EXPORT ${PROJECT_NAME}Export
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
ament_export_libraries(${PROJECT_NAME})
ament_export_targets(${PROJECT_NAME}Export)

# -------- for testing --------
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_lint_cmake_FOUND TRUE)
  set(ament_cmake_uncrustify_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  ament_auto_add_gtest(test_mesh test/robot_description/test_mesh.cpp)
  target_link_libraries(test_mesh ${PROJECT_NAME})
  ament_auto_add_gtest(test_traffic_lights test/test_traffic_lights.cpp)
  target_link_libraries(test_traffic_lights ${PROJECT_NAME})

  # NOTE: Plugins are found in the install space of these packages. Specify them explicitly, because
  # they can be missing in the environment running tests.
  get_filename_component(awviz_common_prefix "${awviz_common_DIR}/../../.." ABSOLUTE)
  foreach(test_name test_plugin_description test_ros_subscriber test_visualization_manager)
    ament_auto_add_gtest(${test_name} test/${test_name}.cpp
      APPEND_ENV "AMENT_PREFIX_PATH=${awviz_common_prefix}:${CMAKE_INSTALL_PREFIX}")
    target_link_libraries(${test_name} ${PROJECT_NAME})
  endforeach()
endif()

ament_auto_package()
