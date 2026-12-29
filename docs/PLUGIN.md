# Plugin Support & Development

Display plugins are responsible for logging ROS messages in the recording stream. `awviz` subscribes the topics and passes the messages to them.

## Display Lifecycle (Plugin Developers)

A display instance follows a simple lifecycle. Implementations should assume the following order:

1. **Created**: Constructor runs. Do not access Rerun resources here.
2. **Initialized**: `initialize(stream)` is called. You may store the stream.
3. **Configured**: `set_property(topic)` is called. The topic name is ready, and `handle(msg)` is called with each serialized message.

### Key Rules

- `handle()` is only called after `initialize()` and `set_property()` have completed.
- `RosTopicDisplay` deserializes the message in `handle()`, and passes it to `log_message()`.
- Exceptions thrown by `log_message()` are reported as errors, and the display continues to receive messages.
- Displays don't have the ROS node. Use `logger()` to output logs.

### Recommended Pattern

- Keep heavy initialization out of the constructor.
- Call `log_timestamp()` first in `log_message()`, and then get the entity path by the following functions. They return `std::nullopt` if the frame ID is empty.
  - `entity_in_frame(frame_id)` for data in a coordinate frame, e.g. point clouds.
  - `image_entity_in_frame(frame_id)` for images. Set the camera parameters by `frame_logger_->set_pinhole(frame_id, pinhole)`.
  - `property_.entity()` for data without any frame, e.g. scalars.
- Override `qos()` if the topic needs a QoS profile other than `rclcpp::SensorDataQoS`, e.g. `transient_local` for latched topics.

## Entity Paths and Coordinate Frames

### Entity Paths

Data of each topic is logged to the entity path with the same name as the topic, e.g. `/sensing/points`.
The entity path doesn't depend on the TF tree. Instead, the frame ID of the data is logged as `rerun::CoordinateFrame`.

Transforms are logged to `/tf/<child frame ID>` with the names of their parent and child, and Rerun resolves the tree.
The leading slash of frame IDs is ignored in the same way as `tf2`.

### Fixed Frame

The origin of the 3D view is the fixed frame, which is selected in the following order:

1. The root of the TF tree containing `map`.
2. The root of the first TF tree if there is no `map`.
3. The frame of the first data if there is no transform. Links of `robot_description` are used only if there is no other data.

Data is not displayed in the 3D view while its frame is not connected to the fixed frame.

### Images

Images are logged to their own topics together with the pinhole of the camera, which is the latest `CameraInfo` with the same frame ID.
They are displayed only in the 2D view until `CameraInfo` is received, and the 3D view shows an error icon for them.

### Robot Description

URDF is displayed if the name of the topic is `robot_description`, in any namespace.
Visual geometries are logged to `<topic>/<link>/<type>_<index>`, e.g. `/robot_description/base_link/mesh_0`, in the frame of the link.
If a mesh file has multiple textures, it is split into `mesh_0`, `mesh_0_1` and so on.

- The poses of links are received from TF, so that `robot_state_publisher` is needed.
- Meshes are loaded in the same way as RViz. `package://` is resolved on the machine running `awviz`, so that the package needs to be sourced there.
- The color of the material in URDF is used for the whole mesh if it is specified, otherwise colors and textures in the mesh file are used.
- Collision geometries, textures of materials in URDF and `frame_prefix` of `robot_state_publisher` are not supported.

### Traffic Lights

`TrafficLightGroupArray` and `TrafficSignalArray` have only the IDs of traffic lights, so that their positions are taken from the vector map.

- Signals are not displayed until `LaneletMapBin` is received. The latest map is used if there are multiple maps.
- Traffic lights look like Japanese ones. Lit lamps are bright, and arrows are displayed only while they are lit. All lamps are unlit if the signal is unknown.
- Only traffic lights in the latest message are displayed. If the map doesn't have the lamp for the signal, it is added below the housing.
- Traffic lights of crosswalks are displayed as ones for pedestrians, and always face the crosswalk.
- The bottom edge of the other traffic lights in the map must be from the left to the right seen from its front.
- `TrafficSignalArray` is deprecated in `autoware_perception_msgs`, and Autoware publishes `TrafficLightGroupArray`.

## ROS Message Support

`awviz_plugin` exports built-in display plugins.
Even if there are ROS messages that are not supported by built-in plugins, we can define custom plugins.

### ROS Built-in Messages

| ROS Package   | Message Type      | Plugin Type                             |
| :------------ | :---------------- | :-------------------------------------- |
| `sensor_msgs` | `CameraInfo`      | `awviz_plugin::CameraInfoDisplay`       |
|               | `CompressedImage` | `awviz_plugin::CompressedImageDisplay`  |
|               | `Image`           | `awviz_plugin::ImageDisplay`            |
|               | `PointCloud2`     | `awviz_plugin::PointCloud2Display`      |
|               | `NavSatFix`       | `awviz_plugin::NavSatFixDisplay`        |
| `std_msgs`    | `String` (URDF)   | `awviz_plugin::RobotDescriptionDisplay` |

### Autoware Messages

| ROS Package                | Message Type             | Plugin Type                                   |
| :------------------------- | :----------------------- | :-------------------------------------------- |
| `autoware_map_msgs`        | `LaneletMapBin`          | `awviz_plugin::LaneletDisplay`                |
| `autoware_perception_msgs` | `DetectedObjects`        | `awviz_plugin::DetectedObjectsDisplay`        |
|                            | `TrackedObjects`         | `awviz_plugin::TrackedObjectsDisplay`         |
|                            | `PredictedObjects`       | `awviz_plugin::PredictedObjectsDisplay`       |
|                            | `TrafficLightGroupArray` | `awviz_plugin::TrafficLightGroupArrayDisplay` |
|                            | `TrafficSignalArray`     | `awviz_plugin::TrafficSignalArrayDisplay`     |
| `autoware_planning_msgs`   | `Trajectory`             | `awviz_plugin::TrajectoryDisplay`             |

## Custom Plugin Definition

`awviz` allows us to define custom display plugins powered by `pluginlib`.  
`pluginlib` is a C++ library for loading and unloading plugins from within a ROS package.
Plugins are dynamically loadable classes that are loaded from a runtime library.

### Example

As an example, let's create a plugin to display a custom ROS message `my_custom_msgs::msg::Foo` as below:

```msg
builtin_interfaces/Time stamp
float32 data
```

#### 1. Package Configuration

Then create your ROS packages named `my_custom_plugin`.  
The package structure is as follows:

```bash
my_custom_plugin
├── CMakeLists.txt
├── include
│   └── my_custom_plugin
│       └── foo_display.hpp
├── package.xml
├── plugin_description.xml
└── src
    └── foo_display.cpp
```

#### 2. Plugin Implementation

Edit `include/my_custom_plugin/foo_display.hpp` and declare the inheritance of `awviz_common::RosTopicDisplay`:

```cpp
#ifndef MY_CUSTOM_PLUGIN__FOO_DISPLAY_HPP_
#define MY_CUSTOM_PLUGIN__FOO_DISPLAY_HPP_

#include <awviz_common/display.hpp>
#include <my_custom_msgs/msg/foo.hpp>

namespace my_custom_plugin
{
    class FooDisplay : public awviz_common::RosTopicDisplay<my_custom_msgs::msg::Foo>
    {
    public:
        // Construct object.
        FooDisplay();

    protected:
        // Callback to log subscribed message to the recording stream.
        void log_message(my_custom_msgs::msg::Foo::ConstSharedPtr msg) override;
    };
}  // namespace my_custom_plugin

#endif  // MY_CUSTOM_PLUGIN__FOO_DISPLAY_HPP_
```

Edit `src/foo_display.cpp` and write implementations:

```cpp
#include "my_custom_plugin/foo_display.hpp"

namespace my_custom_plugin
{
FooDisplay::FooDisplay() : awviz_common::RosTopicDisplay<my_custom_msgs::msg::Foo>()
{
}

void FooDisplay::log_message(my_custom_msgs::msg::Foo::ConstSharedPtr msg)
{
    log_timestamp(rclcpp::Time(msg->stamp.sec, msg->stamp.nanosec));
    stream_->log(property_.entity(), rerun::Scalars(static_cast<double>(msg->data)));
}
}  // namespace my_custom_plugin

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(my_custom_plugin::FooDisplay, awviz_common::Display);
```

If the message has a frame ID, get the entity path by `entity_in_frame()` to display it at the correct position.
For example, `geometry_msgs::msg::PointStamped` can be displayed as below:

```cpp
void PointDisplay::log_message(geometry_msgs::msg::PointStamped::ConstSharedPtr msg)
{
    log_timestamp(rclcpp::Time(msg->header.stamp.sec, msg->header.stamp.nanosec));

    const auto entity_path = entity_in_frame(msg->header.frame_id);
    if (!entity_path) {
        log_warning_for_missing_entity(msg->header.frame_id);
        return;
    }

    const rerun::Position3D position(
        static_cast<float>(msg->point.x), static_cast<float>(msg->point.y),
        static_cast<float>(msg->point.z));
    stream_->log(entity_path.value(), rerun::Points3D(position));
}
```

#### 3. Plugin Declaration XML

Edit `plugin_description.xml` with the following code:

```xml
<library path="my_custom_plugin">
    <class name="my_custom_plugin/FooDisplay" type="my_custom_plugin::FooDisplay"
        base_class_type="awviz_common::Display">
        <description>Some description of the plugin.</description>
        <message_type>my_custom_msgs/msg/Foo</message_type>
    </class>
</library>
```

XML tag and attribute represent followings:

- `library`: The Name of the library.
- `class`: A plugin declaration that we want to export.
  - `name`: There used to be a name attribute, but it is no longer required.
  - `type`: The fully qualified type of the plugin. Now, that is `my_custom_plugin::FooDisplay`.
  - `base_class_type`: The fully qualified base class type for the plugin. Use `awviz_common::Display`.
  - `description`: A description of the plugin and what it does.
  - `message_type`: A ROS message type that the plugin displays. Now, that is `my_custom_msgs/msg/Foo`.
  - `topic_name`: (Optional) The plugin is used only for topics with this name in any namespace, and preferred to other plugins of the same message type. It is useful for general message types, e.g. `robot_description` of `std_msgs/msg/String`.

#### 4. CMake Plugin Declaration

Add the dependencies to `package.xml`:

```xml
<buildtool_depend>ament_cmake_auto</buildtool_depend>

<depend>awviz_common</depend>
<depend>my_custom_msgs</depend>
<depend>pluginlib</depend>
<depend>rclcpp</depend>
```

Edit `CMakeLists.txt` to export the plugin and its description:

```cmake
cmake_minimum_required(VERSION 3.14)
project(my_custom_plugin)

# -------- find dependencies --------
find_package(ament_cmake_auto REQUIRED)
find_package(rerun_sdk REQUIRED)
ament_auto_find_build_dependencies()

# -------- link targets --------
add_library(${PROJECT_NAME} SHARED ${CMAKE_CURRENT_SOURCE_DIR}/src/foo_display.cpp)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(${PROJECT_NAME} awviz_common::awviz_common rerun_sdk)
ament_target_dependencies(${PROJECT_NAME} rclcpp my_custom_msgs)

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

ament_auto_package()
```

## Migration from v0.3 to v0.4

Displays no longer have the ROS node, so that they don't depend on where messages come from.
Plugins that only override `log_message()` and `qos()` without using `node_` just need to be rebuilt. Update the others as below:

| v0.3                                            | v0.4                                                                           |
| :---------------------------------------------- | :----------------------------------------------------------------------------- |
| `initialize(node, stream)`                      | `initialize(stream)`                                                           |
| `node_->get_logger()`                           | `logger()`                                                                     |
| Other uses of `node_`, e.g. parameters          | Removed without replacement                                                    |
| `subscribe()`, `unsubscribe()`, `subscription_` | Removed. `awviz` subscribes the topic                                          |
| `start()`, `end()`, `DisplayState::kRunning`    | Removed. Move the setup to `set_property()`, and the cleanup to the destructor |
| Direct subclass of `Display`                    | Implement `handle(serialized_message)`                                         |

`/tf` and `/tf_static` are no longer passed to plugins, because they are handled by `awviz_common`.

## Migration from v0.1 to v0.2

### For Users

- Install the Rerun viewer v0.47.0.
- Entity paths no longer contain the TF tree, e.g. `/map/base_link/sensing/points` is now `/sensing/points`. Update saved blueprints that refer to the old paths.
- Each image topic has its own 2D view, and `CameraInfo` without images is no longer drawn.

### For Plugin Developers

Rebuild your plugins, and update them as below:

| v0.1                                       | v0.2                              |
| :----------------------------------------- | :-------------------------------- |
| `set_property(topic, entity_roots)`        | `set_property(topic)`             |
| `resolve_entity_path(frame_id)`            | `entity_in_frame(frame_id)`       |
| `resolve_entity_path(frame_id, false)`     | `image_entity_in_frame(frame_id)` |
| `property_.entity(frame_id)`               | `entity_in_frame(frame_id)`       |
| `property_.entity_without_topic(frame_id)` | `image_entity_in_frame(frame_id)` |

- `resolve_entity_path()` still works in v0.2, but it is deprecated and will be removed.
- `TfTree`, `TfTreeUpdater`, `EntityPathResolver` and `TransformLogger` were removed. Use `FrameLogger` instead.
