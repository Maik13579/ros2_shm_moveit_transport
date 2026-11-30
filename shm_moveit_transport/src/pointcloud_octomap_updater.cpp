// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0

#include "shm_moveit_transport/pointcloud_octomap_updater.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <utility>

#if __has_include(<moveit/occupancy_map_monitor/occupancy_map_monitor.hpp>)
#include <moveit/occupancy_map_monitor/occupancy_map_monitor.hpp>
#include <moveit/point_containment_filter/shape_mask.hpp>
#else
#include <moveit/occupancy_map_monitor/occupancy_map_monitor.h>
#include <moveit/point_containment_filter/shape_mask.h>
#endif
#if __has_include(<tf2_ros/create_timer_ros.hpp>)
#include <tf2_ros/create_timer_ros.hpp>
#else
#include <tf2_ros/create_timer_ros.h>
#endif
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/version.h>

namespace shm_moveit_transport
{
namespace
{
template<typename T>
bool readRequired(
  rclcpp::Node & node, const std::string & prefix, const std::string & key,
  T & value)
{
  if (node.get_parameter(prefix + "." + key, value)) {
    return true;
  }
  RCLCPP_ERROR(node.get_logger(), "Missing parameter '%s.%s'", prefix.c_str(), key.c_str());
  return false;
}
}  // namespace


PointCloudOctomapUpdater::PointCloudOctomapUpdater()
: OccupancyMapUpdater("ShmPointCloudUpdater"),
  logger_(rclcpp::get_logger("shm_moveit_transport.pointcloud_octomap_updater"))
{
  monitor_ = nullptr;
}

PointCloudOctomapUpdater::~PointCloudOctomapUpdater()
{
  stop();
}

bool PointCloudOctomapUpdater::initialize(const rclcpp::Node::SharedPtr & node)
{
  if (!node || !monitor_) {
    return false;
  }
  node_ = node;
  callback_group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(node_->get_clock());
#if RCLCPP_VERSION_GTE(29, 6, 0)
  auto timer = std::make_shared<tf2_ros::CreateTimerROS>(*node_);
#else
  auto timer = std::make_shared<tf2_ros::CreateTimerROS>(
    node_->get_node_base_interface(), node_->get_node_timers_interface());
#endif
  tf_buffer_->setCreateTimerInterface(timer);
  // TF and cloud delivery use the existing node executor. MessageFilter waits
  // asynchronously, so a separate TF spin thread is unnecessary.
  tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_, node_, false);
  shape_mask_ = std::make_unique<point_containment_filter::ShapeMask>();
  shape_mask_->setTransformCallback(
    [this](occupancy_map_monitor::ShapeHandle shape, Eigen::Isometry3d & tf) {
      return getShapeTransform(shape, tf);
    });
  return true;
}

bool PointCloudOctomapUpdater::setParams(const std::string & name_space)
{
  if (!node_ || active_) {
    return false;
  }
  configured_ = false;
  std::int64_t subsample = 1;
  std::int64_t output_slots = 1;
  node_->get_parameter_or(name_space + ".filtered_cloud_slot_count", output_slots, std::int64_t{1});
  node_->get_parameter_or(name_space + ".ns", ns_, std::string());
  if (!readRequired(
      *node_, name_space, "point_cloud_topic",
      point_cloud_topic_) || !readRequired(*node_, name_space, "max_range", max_range_) ||
    !readRequired(*node_, name_space, "padding_offset", padding_) || !readRequired(
      *node_,
      name_space, "padding_scale", scale_) ||
    !readRequired(*node_, name_space, "point_subsample", subsample) || !readRequired(
      *node_,
      name_space, "max_update_rate", max_update_rate_) ||
    !readRequired(*node_, name_space, "filtered_cloud_topic", filtered_cloud_topic_))
  {
    return false;
  }
  if (point_cloud_topic_.empty() || !(max_range_ > 0.0) ||
    !std::isfinite(padding_) || !std::isfinite(scale_) || scale_ <= 0.0 ||
    !std::isfinite(max_update_rate_) || subsample <= 0 || subsample > UINT32_MAX ||
    output_slots <= 0 || output_slots > std::numeric_limits<int>::max())
  {
    RCLCPP_ERROR(logger_, "Invalid point-cloud updater parameters in '%s'", name_space.c_str());
    return false;
  }
  const auto output = ns_.empty() ? filtered_cloud_topic_ : ns_ + "/" + filtered_cloud_topic_;
  if (!filtered_cloud_topic_.empty() &&
    node_->get_node_topics_interface()->resolve_topic_name(point_cloud_topic_) ==
    node_->get_node_topics_interface()->resolve_topic_name(output))
  {
    RCLCPP_ERROR(logger_, "Input and filtered output topics must differ");
    return false;
  }
  point_subsample_ = static_cast<unsigned int>(subsample);
  filtered_cloud_slot_count_ = static_cast<int>(output_slots);
  configured_ = true;
  return true;
}

void PointCloudOctomapUpdater::start()
{
  if (subscriber_) {
    return;
  }
  if (!configured_) {
    throw std::logic_error("configure the SHM OctoMap updater before starting it");
  }
  if (!filtered_cloud_topic_.empty()) {
    shm_sensor_transport::ShmPublisherOptions options;
    options.allow_resize = true;
    options.slot_count = filtered_cloud_slot_count_;
    const auto topic = ns_.empty() ? filtered_cloud_topic_ : ns_ + "/" + filtered_cloud_topic_;
    filtered_cloud_publisher_ =
      std::make_unique<shm_sensor_transport::ShmPointCloud2Publisher>(node_.get(), topic, options);
  }
  if (!monitor_->getMapFrame().empty()) {
#if RCLCPP_VERSION_GTE(30, 0, 0)
    tf2_ros::MessageFilter<Cloud>::RequiredInterfaces interfaces{
      node_->get_node_logging_interface(), node_->get_node_clock_interface()};
    point_cloud_filter_ = std::make_unique<tf2_ros::MessageFilter<Cloud>>(
      *tf_buffer_, monitor_->getMapFrame(), 5, std::move(interfaces));
#else
    point_cloud_filter_ = std::make_unique<tf2_ros::MessageFilter<Cloud>>(
      *tf_buffer_, monitor_->getMapFrame(), 5, node_);
#endif
    point_cloud_filter_->registerCallback(
      [this](const Cloud::ConstSharedPtr & cloud) {cloudMsgCallback(cloud);});
  }
  shm_sensor_transport::ShmSubscriberOptions options;
  options.qos = rclcpp::SensorDataQoS();
  options.rate_limit_hz = max_update_rate_;
  options.subscription_options.callback_group = callback_group_;
  active_ = true;
  subscriber_ = std::make_unique<shm_sensor_transport::ShmPointCloud2Subscriber>(
    node_.get(), point_cloud_topic_,
    [this](std::unique_ptr<Cloud> message, const auto &) {
      if (!active_) {
        return;
      }
      if (!validCloud(*message)) {
        RCLCPP_WARN_THROTTLE(logger_, *node_->get_clock(), 5000, "Rejected invalid XYZ cloud");
        return;
      }
      Cloud::ConstSharedPtr cloud(std::move(message));
      if (point_cloud_filter_) {
        point_cloud_filter_->add(cloud);
      } else {
        cloudMsgCallback(cloud);
      }
    }, options);
  RCLCPP_INFO(logger_, "Listening to SHM cloud '%s'", subscriber_->metadata_topic().c_str());
}

void PointCloudOctomapUpdater::stop()
{
  active_ = false;
  if (subscriber_) {
    subscriber_->close();
    subscriber_.reset();
  }
  point_cloud_filter_.reset();
  std::lock_guard<std::mutex> guard(processing_mutex_);
  filtered_cloud_publisher_.reset();
}

occupancy_map_monitor::ShapeHandle PointCloudOctomapUpdater::excludeShape(
  const shapes::ShapeConstPtr & shape)
{
  return shape_mask_ ? shape_mask_->addShape(shape, scale_, padding_) : 0;
}

void PointCloudOctomapUpdater::forgetShape(occupancy_map_monitor::ShapeHandle handle)
{
  if (shape_mask_) {
    shape_mask_->removeShape(handle);
  }
}

bool PointCloudOctomapUpdater::getShapeTransform(
  occupancy_map_monitor::ShapeHandle handle, Eigen::Isometry3d & tf) const
{
  const auto found = transform_cache_.find(handle);
  if (found == transform_cache_.end()) {
    return false;
  }
  tf = found->second;
  return true;
}

bool PointCloudOctomapUpdater::validCloud(const Cloud & cloud)
{
  if (cloud.header.frame_id.empty() || cloud.width == 0 || cloud.height == 0 ||
    cloud.point_step == 0 ||
    static_cast<std::uint64_t>(cloud.width) * cloud.point_step != cloud.row_step ||
    static_cast<std::uint64_t>(cloud.row_step) * cloud.height > cloud.data.size())
  {
    return false;
  }
  std::uint32_t offsets[3]{};
  const char * names[] = {"x", "y", "z"};
  for (int axis = 0; axis < 3; ++axis) {
    const auto field = std::find_if(
      cloud.fields.begin(), cloud.fields.end(),
      [&](const auto & candidate) {return candidate.name == names[axis];});
    if (field == cloud.fields.end() || field->datatype != sensor_msgs::msg::PointField::FLOAT32 ||
      field->count != 1 || field->offset > cloud.point_step || cloud.point_step - field->offset < 4)
    {
      return false;
    }
    offsets[axis] = field->offset;
  }
  return offsets[1] == offsets[0] + 4 && offsets[2] == offsets[0] + 8;
}

}  // namespace shm_moveit_transport

PLUGINLIB_EXPORT_CLASS(
  shm_moveit_transport::PointCloudOctomapUpdater, occupancy_map_monitor::OccupancyMapUpdater)
