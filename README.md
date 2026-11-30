# ROS 2 SHM MoveIt Transport

Shared-memory point-cloud transport for MoveIt 2 OctoMap perception.

The `shm_moveit_transport/PointCloudOctomapUpdater` plugin receives point clouds
through shared memory and integrates them into MoveIt's occupancy map. It uses
MoveIt's robot self-filter, TF message filtering, and OctoMap raycasting. Optional
filtered point clouds are published through shared memory as well.

Configure it in `sensors_3d.yaml` using the same parameters as MoveIt's point-cloud
updater:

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
  filtered_cloud_topic: /camera/depth/filtered_points
  filtered_cloud_slot_count: 1
```

See the [package README](shm_moveit_transport/README.md) for parameter details and
publisher/subscriber examples.

The repository includes [ROS 2 SHM Sensor Transport](https://github.com/Maik13579/ros2_shm_sensor_transport)
as a top-level Git submodule. Its nested
[ROS 2 SHM Transport](https://github.com/Maik13579/ros2_shm_transport) submodule
provides the shared-memory implementation. The ROS package depends on the sensor
adapter through normal package dependencies.
