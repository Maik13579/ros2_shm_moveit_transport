// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#if __has_include(<moveit/occupancy_map_monitor/occupancy_map_updater.hpp>)
#include <moveit/occupancy_map_monitor/occupancy_map_updater.hpp>
#else
#include <moveit/occupancy_map_monitor/occupancy_map_updater.h>
#endif
#if __has_include(<tf2_ros/message_filter.hpp>)
#include <tf2_ros/message_filter.hpp>
#include <tf2_ros/transform_listener.hpp>
#else
#include <tf2_ros/message_filter.h>
#include <tf2_ros/transform_listener.h>
#endif
#include <shm_sensor_transport/shm_publisher.hpp>
#include <shm_sensor_transport/shm_subscriber.hpp>

namespace point_containment_filter
{
class ShapeMask;
}

namespace shm_moveit_transport
{

/// MoveIt occupancy-map plugin with SHM input and optional SHM filtered output.
class PointCloudOctomapUpdater : public occupancy_map_monitor::OccupancyMapUpdater
{
public:
  PointCloudOctomapUpdater();
  ~PointCloudOctomapUpdater() override;

  bool initialize(const rclcpp::Node::SharedPtr & node) override;
  bool setParams(const std::string & name_space) override;
  void start() override;
  void stop() override;
  occupancy_map_monitor::ShapeHandle excludeShape(const shapes::ShapeConstPtr & shape) override;
  void forgetShape(occupancy_map_monitor::ShapeHandle handle) override;

private:
  using Cloud = sensor_msgs::msg::PointCloud2;
  bool getShapeTransform(occupancy_map_monitor::ShapeHandle handle, Eigen::Isometry3d & tf) const;
  static bool validCloud(const Cloud & cloud);
  void cloudMsgCallback(const Cloud::ConstSharedPtr & cloud);

  rclcpp::Node::SharedPtr node_;
  rclcpp::Logger logger_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  std::unique_ptr<tf2_ros::MessageFilter<Cloud>> point_cloud_filter_;
  std::unique_ptr<point_containment_filter::ShapeMask> shape_mask_;
  std::unique_ptr<shm_sensor_transport::ShmPointCloud2Subscriber> subscriber_;
  std::unique_ptr<shm_sensor_transport::ShmPointCloud2Publisher> filtered_cloud_publisher_;
  rclcpp::CallbackGroup::SharedPtr callback_group_;
  std::mutex processing_mutex_;
  std::atomic<bool> active_{false};
  bool configured_{false};

  std::string point_cloud_topic_;
  std::string filtered_cloud_topic_;
  std::string ns_;
  double scale_{1.0};
  double padding_{0.0};
  double max_range_{0.0};
  double max_update_rate_{0.0};
  unsigned int point_subsample_{1};
  int filtered_cloud_slot_count_{1};
  std::vector<int> mask_;
  octomap::KeyRay key_ray_;
};

}  // namespace shm_moveit_transport
