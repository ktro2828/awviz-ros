# AWViz-ROS

AWViz-ROS features a ROS viewer for [Autoware](https://autoware.org) powered by [Rerun](https://rerun.io).

<div align="center">
    <img src="./docs/images/awviz-viewer.png" alt="awviz-viewer">
    <p><em>Vector map, point cloud, objects, trajectory and camera images of a generated scene</em></p>
    <p><sub>Car model: <a href="https://github.com/KhronosGroup/glTF-Sample-Assets/tree/main/Models/CarConcept">Car Concept</a> by Eric Chadwick, © 2024 Darmstadt Graphics Group GmbH, <a href="https://creativecommons.org/licenses/by/4.0/">CC BY 4.0</a>, recolored</sub></p>
</div>

## Build & Run

### Requirements

- ROS 2 Humble or Jazzy
- Rerun viewer v0.47.0

`awviz` launches the Rerun viewer, which needs to be installed separately.
Use the same version as the SDK used in `awviz_common`.

```shell
pip install rerun-sdk==0.47.0
```

### Build

```shell
# download repository
git clone https://github.com/ktro2828/awviz-ros.git && cd awviz-ros

# install dependencies
rosdep update
rosdep install -y --from-paths . --ignore-src --rosdistro $ROS_DISTRO

# build awviz packages
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

### Run

```shell
# run awviz, and see `awviz -h` for the usage
awviz
```

`awviz` finds topics of the supported message types and displays them automatically, including topics that are published later.

## How Data Is Displayed

| ROS                                 | Entity path in Rerun                      |
| :---------------------------------- | :---------------------------------------- |
| Message of a topic                  | Name of the topic, e.g. `/sensing/points` |
| Transform in `/tf` and `/tf_static` | `/tf/<child frame ID>`                    |

- The 3D view uses a fixed frame like RViz. It is the root of the TF tree containing `map`, or the root of the first TF tree if there is no `map`.
- Data is displayed in the 3D view once its frame is connected to the fixed frame, even if the transform is received after the data.
- Images are displayed in the 3D view only if `CameraInfo` with the same frame ID is received. The 2D view doesn't need it.

For the detail, please refer to [Entity Paths and Coordinate Frames](./docs/PLUGIN.md#entity-paths-and-coordinate-frames).
If you are upgrading from v0.1, please refer to [Migration from v0.1 to v0.2](./docs/PLUGIN.md#migration-from-v01-to-v02).

## Plugin Customization

Some ROS messages are already covered by built-in plugins defined in `awviz_plugin`.
For the detail of supported ROS messages and plugin customization, please refer to [docs/PLUGIN.md](./docs/PLUGIN.md).

## Contribution

Please refer to [docs/CONTRIBUTING.md](./docs/CONTRIBUTING.md).

## API Reference

Please refer to [AWViz-ROS C++ API Reference](https://ktro2828.github.io/awviz-ros/).
