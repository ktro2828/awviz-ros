# Getting Started {#mainpage}

AWViz-ROS features a ROS viewer for [Autoware](https://autoware.org) powered by [Rerun](https://rerun.io).

![AWViz viewer sample](@ref awviz-viewer.png)

Vehicle, vector map, traffic lights, point cloud, objects, trajectory and camera images of a generated scene.

Vehicle and sensor models: [sample_vehicle_launch](https://github.com/autowarefoundation/sample_vehicle_launch) by The Autoware Foundation and [sensor_component_description](https://github.com/tier4/sensor_component_description) by TIER IV, Inc., [Apache-2.0](https://www.apache.org/licenses/LICENSE-2.0) (VLP-16: BSD).

Car model in the camera images: [Car Concept](https://github.com/KhronosGroup/glTF-Sample-Assets/tree/main/Models/CarConcept) by Eric Chadwick, © 2024 Darmstadt Graphics Group GmbH, [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/), recolored.

## Build & Run

There are two ways to set up the environment:

- With pixi: installs everything including ROS 2 Jazzy and the Rerun viewer into the repository. No ROS 2 installation is needed.
- With rosdep: uses ROS 2 Humble or Jazzy installed on your system.

First of all, download the repository.

```shell
git clone https://github.com/ktro2828/awviz-ros.git && cd awviz-ros
```

### With pixi

Install [pixi](https://pixi.sh/latest/installation/), and run the following command. It installs the dependencies, builds the packages, and runs `awviz`.

```shell
pixi run awviz
```

Options of `awviz` can be added at the end, e.g. `pixi run awviz -h`.

| Command          | Description                 |
| :--------------- | :-------------------------- |
| `pixi run build` | Build all packages          |
| `pixi run test`  | Build and test all packages |
| `pixi run awviz` | Build and run `awviz`       |
| `pixi run lint`  | Run `pre-commit`            |
| `pixi shell`     | Open a shell with ROS 2     |

The packages are installed into `install/pixi`.
To use them in `pixi shell`, run `source install/pixi/setup.bash`.

### With rosdep

The following are required:

- ROS 2 Humble or Jazzy
- Rerun viewer v0.47.0

`awviz` launches the Rerun viewer, which needs to be installed separately.
Use the same version as the SDK used in `awviz_common`.

```shell
# install the Rerun viewer
pip install rerun-sdk==0.47.0

# install dependencies
rosdep update
rosdep install -y --from-paths . --ignore-src --rosdistro $ROS_DISTRO

# build awviz packages
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash

# run awviz, and see `awviz -h` for the usage
awviz
```

`awviz` finds topics of the supported message types and displays them automatically, including topics that are published later.

### Display Bags

`awviz` can also display a bag without playing it by `ros2 bag play`. Specify its directory or file, and MCAP and SQLite3 are supported. Compressed bags must be specified by the directory.

```shell
awviz path/to/bag.mcap
```

All messages are loaded into the viewer as fast as possible, and the timeline of the viewer can be used to play them. The viewer discards old data if the bag is larger than its memory limit.

- Latched topics, e.g. `/tf_static` and the vector map, are loaded before the others. If the vector map changes in the bag, traffic lights are displayed with the last one.
- If the bag is split into multiple files, specify the directory. Latched topics are usually recorded only in the first file, and some SQLite3 files can't be loaded alone.

## How Data Is Displayed

| ROS                                 | Entity path in Rerun                      |
| :---------------------------------- | :---------------------------------------- |
| Message of a topic                  | Name of the topic, e.g. `/sensing/points` |
| Transform in `/tf` and `/tf_static` | `/tf/<child frame ID>`                    |

- The 3D view uses a fixed frame like RViz. It is the root of the TF tree containing `map`, or the root of the first TF tree if there is no `map`.
- Data is displayed in the 3D view once its frame is connected to the fixed frame, even if the transform is received after the data.
- Images are displayed in the 3D view only if `CameraInfo` with the same frame ID is received. The 2D view doesn't need it.
- The robot in `robot_description` is displayed with the poses received from `robot_state_publisher`.

For the detail, please refer to "Entity Paths and Coordinate Frames" in [Plugin Support & Development](PLUGIN.md).
If you are upgrading from an older version, please refer to "Migration from v0.3 to v0.4" and "Migration from v0.1 to v0.2" in the same page.

## Plugin Customization

Some ROS messages are already covered by built-in plugins defined in `awviz_plugin`.
For the detail of supported ROS messages and plugin customization, please refer to [Plugin Support & Development](PLUGIN.md).

## Contribution

Please refer to [Contributing Guidelines](CONTRIBUTING.md).
