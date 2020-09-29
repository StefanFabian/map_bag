# Map Bag

An efficient representation of complex 3D environments for ground-bound robots.

A map bag consists of multiple individual 2.5D elevation maps that may partly overlap.
This makes it possible to represent large areas and multi-story buildings without losing the memory advantages of 2D/2.5D representations.

Besides the elevation, maps can hold additional layers, either written directly or derived from other layers, e.g. the step height or the distance to obstacles.
The repository also contains a mapper that builds map bags from lidar and depth camera point clouds, and the tools to synchronize, store and visualize them in ROS 2.

| Package               | Description                                                                  |
|-----------------------|------------------------------------------------------------------------------|
| `map_bag`             | Core library with the representation, layers, sensor integration and file IO |
| `map_bag_msgs`        | Message and service definitions                                              |
| `map_bag_ros`         | Mapping node, publisher, subscriber, message conversions and tools           |
| `map_bag_rviz_plugin` | RViz display for map bags                                                    |

## Installation

Map Bag is developed on ROS 2 Jazzy and Lyrical.
Clone it and [hector_math](https://github.com/tu-darmstadt-ros-pkg/hector_math) into the `src` folder of your workspace:

```bash
cd ~/ros2_ws/src
git clone https://github.com/tu-darmstadt-ros-pkg/hector_math.git -b $ROS_DISTRO
git clone https://github.com/StefanFabian/map_bag.git
```

Install the dependencies and build:

```bash
cd ~/ros2_ws
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-up-to map_bag_ros map_bag_rviz_plugin --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

## Mapping

The mapping node integrates `sensor_msgs/PointCloud2` messages from one or more sensors.
It does not localize the robot. The transform from the map frame to the sensor frames has to be available on tf.

Sensors and integration settings are configured in a YAML file:

```yaml
map_frame: map
resolution: 0.05 # Cell resolution in meters
force_single_map: false # Set to true if you only need one map, e.g. on a single floor

sensors:
  front_lidar:
    type: lidar # lidar, depth_camera or tof_depth_camera
    topic: front_lidar/points
    # Field of view in radians, used to clear obstacles that are no longer there
    horizontal_fov_min: 0.0
    horizontal_fov_max: 6.283185
    vertical_fov_min: -0.122173
    vertical_fov_max: 0.907571
    points_per_scan: 20000
```

See [example_single_map.yaml](map_bag_ros/config/example_single_map.yaml) for an example with multiple sensors and noise models.
Launch the mapper with your config:

```bash
ros2 launch map_bag_ros mapping_node.launch.yaml config:=/path/to/your/config.yaml
```

The map bag is published in the namespace `map_bag`. To view it in RViz, add the `MapBag` display and set its topic to `/map_bag`.

Use these services to save or reset the map:

```bash
ros2 service call /save_map_bag map_bag_msgs/srv/SaveMapBag "{file_path: /tmp/office.mapbag}"
ros2 service call /mapping_node/reset std_srvs/srv/Trigger
```

### Tools

| Command                                                          | Description                                                                       |
|------------------------------------------------------------------|-----------------------------------------------------------------------------------|
| `ros2 run map_bag_ros map_bag_saver /map_bag office.mapbag`      | Saves a published map bag. Use `--csv` to export a single map as CSV              |
| `ros2 run map_bag_ros map_bag_viewer office.mapbag`              | Loads a map bag and publishes it on `/map_bag`                                    |
| `ros2 run map_bag_ros bag_processor my_rosbag --config cfg.yaml` | Builds a map bag from the point clouds in a rosbag and publishes it on `/map_bag` |

`.mapbag` files only contain the elevation. Other layers are not (yet) saved.

## Using the library

Maps are modified using a writer. The changes are applied when the writer is destroyed, which also updates derived layers and notifies listeners.

```cpp
#include <map_bag/layers/default/obstacle_distance_layer.hpp>
#include <map_bag/layers/default/step_layer.hpp>
#include <map_bag/map_bag.hpp>

auto bag = std::make_shared<map_bag::MapBag>( 0.05 ); // 5 cm resolution
bag->addLayer( std::make_shared<map_bag::StepMapBagLayer>() );
bag->addLayer( std::make_shared<map_bag::ObstacleDistanceMapBagLayer>( 0.1f ) ); // Steps >= 10 cm are obstacles

{
  auto writer = bag->lockForWrite();
  // 100 x 100 cells centered at the origin
  auto map = std::make_shared<map_bag::Map>( 100, 100, hector_math::Vector3d::Zero(), 0.05 );
  auto &elevation = writer->addMap( map ).getLayer( "elevation" );
  elevation.block( 0, 0, 100, 100 ).setConstant( 0.2f );
}

auto lock = bag->lockForRead();
float z = bag->getElevationAt( hector_math::Vector3d( 1.0, 0.5, 0.0 ) );
```

To share a map bag between nodes, use the publisher and subscriber in `map_bag_ros`.
After the initial transfer, only the changed regions are sent.

```cpp
// Publishes the elevation and step layers
map_bag_ros::MapBagPublisher publisher( *node, "map_bag", bag, { "elevation", "step" } );

// In the other node. map() returns a nullptr until the map bag was received.
map_bag_ros::MapBagSubscriber subscriber( *node, "map_bag" );
map_bag::MapBag::SharedPtr synced_bag = subscriber.map();
```

Layers can be compressed for transport, see [Layer Compression](COMPRESSION_METHODS.md).

## Concepts

### Map

A map is always parallel to the x-y-plane. It consists of rows in x-direction and columns in y-direction, and its origin is the center of the map.
The cells are snapped such that each cell center is at $(r/2, r/2) + i \cdot (r, 0) + j \cdot (0, r)$ with $i, j \in \mathbb{Z}$, where $r$ is the resolution of the map.
This ensures that the cells of all maps in a map bag are aligned.

![A map with 4 rows and 5 columns](./docs/images/map.drawio.svg)

Unknown values are encoded as quiet NaN (Not a Number). Use `map_bag::IsUnknownValue` to check for them.
You can change the value by defining the `MAP_BAG_UNKNOWN_VALUE` preprocessor macro when building the library.
If it is compiled for finite floating point numbers only (e.g. with `-ffast-math`), the default is `-1337133713371337.0f`.
Please note that this configuration is not tested.

### Layers

A layer stores one value for each of its cells. Each map has a writable `elevation` layer.
Layers are added to the map bag as a `MapBagLayer`, which creates the layer for each map. This ensures that all maps contain the same layers.

* **Writable layers** are modified using a writer.
* **Derived layers** are computed from other layers and updated whenever these change.

The resolution of a layer is the resolution of the map multiplied by a power of two.
For example, if the map has a resolution of 0.05 m, a layer can have 0.05 m, 0.1 m, 0.2 m and so on.

The following derived layers are included:

| Layer               | Description                                                               |
|---------------------|---------------------------------------------------------------------------|
| `step`              | Largest height difference to the cells in a window                        |
| `obstacle_distance` | Distance to the closest obstacle in the `step` layer                      |
| `mean`              | Mean filter                                                               |
| Subsampled          | Lower resolution version of a layer using the min, max, average or median |

To add your own, inherit from `DerivedMapLayer` and `DerivedMapBagLayer`. The [step layer](map_bag/include/map_bag/layers/default/step_layer.hpp) is a simple example.

### Overview

```mermaid
classDiagram
  MapBag *-- "*" Map
  MapBag *-- "*" MapBagLayer
  Map *-- "*" MapLayer
  MapBagLayer ..> MapLayer : creates for each map
  WritableMapLayer --|> MapLayer
  DerivedMapLayer --|> MapLayer
  MapBagWriter --> MapBag
  MapBagWriter *-- "*" MapWriter
  MapWriter --> Map
  MapWriter *-- "*" MapLayerWriter
  MapLayerWriter --> WritableMapLayer
```

## License

This project is licensed under the [MIT](LICENSE) License.
It includes [mdspan](map_bag/include/map_bag/third_party/mdspan.hpp), which is licensed under [Apache-2.0 WITH LLVM-exception](map_bag/include/map_bag/third_party/mdspan.LICENSE).
