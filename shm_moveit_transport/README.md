# shm_moveit_transport

A MoveIt occupancy-map updater that receives `PointCloud2` data through
`shm_sensor_transport` and publishes optional filtered clouds through the same
transport.

## MoveIt configuration

Load [config/sensors_3d.yaml](config/sensors_3d.yaml) as part of the MoveIt node's
parameters. Change `sensor_plugin` to
`shm_moveit_transport/PointCloudOctomapUpdater` in an existing point-cloud updater
configuration to select this plugin.

```yaml
sensors:
  - depth_camera

depth_camera:
  sensor_plugin: shm_moveit_transport/PointCloudOctomapUpdater
  point_cloud_topic: /camera/depth/points
  max_range: 5.0
  point_subsample: 1
  padding_offset: 0.03
  padding_scale: 1.0
  max_update_rate: 10.0
  filtered_cloud_topic: filtered_points
  filtered_cloud_slot_count: 1
  ns: perception
```

The OctoMap frame and resolution remain MoveIt monitor settings, commonly
`octomap_frame` and `octomap_resolution`.

| Parameter | Meaning |
| --- | --- |
| `point_cloud_topic` | Base topic for the input SHM point cloud. |
| `max_range` | Maximum sensor range in metres. Longer rays clear free space up to this distance. |
| `point_subsample` | Positive row and column sampling stride. `1` processes every point. |
| `padding_offset` | Padding in metres for excluded robot and attached-object shapes. |
| `padding_scale` | Scale factor for excluded shapes. |
| `max_update_rate` | Maximum delivered cloud rate in Hz. `0` disables throttling. Uses the SHM subscriber's steady-clock rate limiter. |
| `filtered_cloud_topic` | Base topic for filtered SHM output. An empty string disables output. |
| `filtered_cloud_slot_count` | Positive number of slots in the filtered-output ring. Optional; defaults to `1`. |
| `ns` | Optional prefix for the filtered output topic, matching MoveIt's updater convention. Does not prefix the input topic. |

Provide the seven cloud-processing parameters explicitly, as in the example.
`ns` is optional and defaults to an empty string. `filtered_cloud_slot_count`
defaults to `1`. Input and output base topics must resolve to different topics.

## Publishing point clouds

Use the sensor adapter's publisher in the producer process:

```cpp
#include <shm_sensor_transport/shm_publisher.hpp>

shm_sensor_transport::ShmPublisherOptions options;
options.allow_resize = true;
auto publisher = std::make_unique<shm_sensor_transport::ShmPointCloud2Publisher>(
  node.get(), "/camera/depth/points", options);

// cloud is a populated sensor_msgs::msg::PointCloud2.
publisher->publish(cloud);
```

An existing ROS `PointCloud2` stream can also be connected through the sensor
repository's point-cloud relay. Input clouds must contain the standard contiguous
`FLOAT32` x, y, z fields and tightly packed rows used by MoveIt's point-cloud
updater. Additional fields such as intensity or RGB are accepted.

## Receiving filtered clouds

For the configuration above, the filtered output base topic is
`perception/filtered_points` in the MoveIt node's namespace:

```cpp
#include <shm_sensor_transport/shm_subscriber.hpp>

auto subscriber = std::make_unique<shm_sensor_transport::ShmPointCloud2Subscriber>(
  node.get(), "perception/filtered_points",
  [](std::unique_ptr<sensor_msgs::msg::PointCloud2> cloud, const auto &) {
    // Use the owned, filtered cloud.
  });
```

Filtered output preserves the input `width`, `height`, fields, strides, timestamp,
frame, and payload byte count. Robot-filtered, range-clipped, non-finite, and
subsampled points have all three XYZ values set to NaN. Other fields, including
RGB and intensity, retain their input values. The cloud has `is_dense: false`.

Range clipping uses MoveIt's `ShapeMask`; when no exclusion shapes are registered,
its empty-shape path skips range clipping. The output allocation grows automatically
if a larger input layout arrives. With a fixed input layout, each output uses the
same payload size.

The sensor repository's **SHM PointCloud2** RViz display can display this output.

## Transport behavior

Base topics resolve to hidden metadata topics ending in `/_shm`. ROS carries cloud
metadata and the shared-memory descriptor; point bytes remain in shared memory.
Each received cloud is copied into owned storage before it waits for TF, so
subsequent ring-buffer writes cannot modify a queued cloud.

Input metadata uses sensor-data QoS and accepts best-effort or reliable producers.
Output metadata uses the sensor adapter's reliable, volatile QoS, compatible with
its default subscriber. The filtered-output ring has one slot by default;
`filtered_cloud_slot_count` selects a larger ring when readers need more retention.
Its slot capacity grows when a larger input cloud arrives.

The publisher and MoveIt process must access the same shared-memory namespace.
The producer chooses its ring-buffer capacity. An overwritten snapshot is dropped;
processing resumes with a subsequent valid snapshot. Stopping the updater closes
its input and filtered-output transport, and restarting it creates fresh transport
instances.
