// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0

#include "test_support.hpp"

#include <limits>
#if __has_include(<tf2_ros/static_transform_broadcaster.hpp>)
#include <tf2_ros/static_transform_broadcaster.hpp>
#else
#include <tf2_ros/static_transform_broadcaster.h>
#endif

namespace shm_moveit_transport_test
{

TEST_F(OctomapUpdater, LoadsFromTheMoveItSensorConfiguration)
{
  auto & harness = make({}, true, true);
  harness.monitor->startMonitor();
  auto pub = publisher(harness);
  ASSERT_TRUE(until([&]() {return pub->metadata_publisher()->get_subscription_count() > 0;}));
  auto cloud = makeCloud({{1.0F, 0, 0}});
  cloud.header.stamp = producer->now();
  ASSERT_TRUE(pub->publish(cloud));
  ASSERT_TRUE(until([&]() {return harness.updates == 1;}));
  EXPECT_TRUE(harness.occupied(1.0));
  const auto topics = producer->get_topic_names_and_types();
  EXPECT_EQ(
    topics.count(producer->get_node_topics_interface()->resolve_topic_name(harness.input)),
    0U);
}

TEST_F(OctomapUpdater, MatchesMoveItRaycastingAndRobotFiltering)
{
  Config config;
  config.padding = 0.05;
  config.scale = 1.5;
  auto & shm = make(config);
  auto & standard = make(config, false);
  shapes::ShapeConstPtr sphere = std::make_shared<shapes::Sphere>(0.2);
  for (auto * harness : {&shm, &standard}) {
    const auto handle = harness->monitor->excludeShape(sphere);
    ASSERT_NE(handle, 0U);
    auto transform = Eigen::Isometry3d::Identity();
    transform.translation().x() = 1.0;
    harness->transforms.emplace(handle, transform);
    harness->monitor->startMonitor();
  }
  std::unique_ptr<Cloud> shm_filtered;
  Cloud::ConstSharedPtr normal_filtered;
  shm_sensor_transport::ShmPointCloud2Subscriber filtered_sub(
    producer.get(), shm.output,
    [&](std::unique_ptr<Cloud> cloud, const auto &) {shm_filtered = std::move(cloud);});
  auto normal_sub = producer->create_subscription<Cloud>(
    standard.output, rclcpp::SensorDataQoS(),
    [&](Cloud::ConstSharedPtr cloud) {normal_filtered = std::move(cloud);});
  auto shm_pub = publisher(shm);
  auto normal_pub = producer->create_publisher<Cloud>(standard.input, rclcpp::SensorDataQoS());
  ASSERT_TRUE(
    until(
      [&]() {
        const bool shm_ready = shm_pub->metadata_publisher()->get_subscription_count() > 0;
        const bool normal_ready = normal_pub->get_subscription_count() > 0;
        const bool filtered_ready = filtered_sub.subscription()->get_publisher_count() > 0;
        const bool normal_filtered_ready = normal_sub->get_publisher_count() > 0;
        return shm_ready && normal_ready && filtered_ready && normal_filtered_ready;
      }));
  const auto nan = std::numeric_limits<float>::quiet_NaN();
  auto cloud = makeCloud(
    {{0.3F, 0, 0}, {1.0F, 0, 0}, {1.3F, 0, 0},
      {2.0F, 0, 0}, {4.0F, 0, 0}, {nan, 0, 0}});
  tf2_ros::StaticTransformBroadcaster broadcaster(producer);
  geometry_msgs::msg::TransformStamped transform;
  transform.header.frame_id = "map";
  transform.child_frame_id = standard.input + "_camera";
  transform.transform.rotation.w = 1.0;
  broadcaster.sendTransform(transform);
  cloud.header.frame_id = transform.child_frame_id;
  cloud.header.stamp = producer->now();
  ASSERT_TRUE(shm_pub->publish(cloud));
  normal_pub->publish(cloud);
  ASSERT_TRUE(until([&]() {return shm_filtered && normal_filtered;}));
  EXPECT_EQ(shm.snapshot(), standard.snapshot());
  EXPECT_EQ(finitePoints(*shm_filtered), finitePoints(*normal_filtered));
  EXPECT_EQ(shm_filtered->header, cloud.header);
  EXPECT_EQ(shm_filtered->width, cloud.width);
  EXPECT_EQ(shm_filtered->height, cloud.height);
  EXPECT_EQ(shm_filtered->data.size(), cloud.data.size());
  EXPECT_EQ(finitePoints(*shm_filtered).size(), 2U);
  EXPECT_FALSE(shm.occupied(1.0));
  EXPECT_TRUE(shm.occupied(2.0));
  EXPECT_FALSE(shm.occupied(4.0));
  for (auto * harness : {&shm, &standard}) {
    harness->monitor->forgetShape(harness->transforms.begin()->first);
  }
  shm_filtered.reset();
  normal_filtered.reset();
  ASSERT_TRUE(shm_pub->publish(cloud));
  normal_pub->publish(cloud);
  ASSERT_TRUE(until([&]() {return shm_filtered && normal_filtered;}));
  EXPECT_EQ(shm.snapshot(), standard.snapshot());
  EXPECT_EQ(finitePoints(*shm_filtered), finitePoints(*normal_filtered));
  EXPECT_GE(finitePoints(*shm_filtered).size(), 4U);
}

TEST_F(OctomapUpdater, OrganizedSubsamplingMatchesMoveIt)
{
  Config config;
  config.subsample = 2;
  auto & shm = make(config);
  auto & standard = make(config, false);
  shm.monitor->startMonitor();
  standard.monitor->startMonitor();
  std::unique_ptr<Cloud> filtered;
  shm_sensor_transport::ShmPointCloud2Subscriber sub(
    producer.get(), shm.output,
    [&](std::unique_ptr<Cloud> cloud, const auto &) {filtered = std::move(cloud);});
  auto shm_pub = publisher(shm);
  auto normal_pub = producer->create_publisher<Cloud>(standard.input, rclcpp::SensorDataQoS());
  ASSERT_TRUE(
    until(
      [&]() {
        const bool shm_ready = shm_pub->metadata_publisher()->get_subscription_count() > 0;
        const bool normal_ready = normal_pub->get_subscription_count() > 0;
        const bool filtered_ready = sub.subscription()->get_publisher_count() > 0;
        return shm_ready && normal_ready && filtered_ready;
      }));
  std::vector<std::array<float, 3>> points;
  for (int i = 0; i < 9; ++i) {
    points.push_back({1.0F, static_cast<float>(i) / 10.0F, 0.0F});
  }
  auto cloud = makeCloud(points);
  cloud.width = 3;
  cloud.height = 3;
  cloud.row_step = 3 * cloud.point_step;
  tf2_ros::StaticTransformBroadcaster broadcaster(producer);
  geometry_msgs::msg::TransformStamped transform;
  transform.header.frame_id = "map";
  transform.child_frame_id = standard.input + "_camera";
  transform.transform.rotation.w = 1.0;
  broadcaster.sendTransform(transform);
  cloud.header.frame_id = transform.child_frame_id;
  cloud.header.stamp = producer->now();
  ASSERT_TRUE(shm_pub->publish(cloud));
  normal_pub->publish(cloud);
  ASSERT_TRUE(until([&]() {return filtered && standard.updates == 1;}));
  EXPECT_EQ(shm.snapshot(), standard.snapshot());
  EXPECT_EQ(filtered->width, 3U);
  EXPECT_EQ(filtered->height, 3U);
  EXPECT_EQ(finitePoints(*filtered).size(), 4U);
  sensor_msgs::PointCloud2ConstIterator<float> xyz(*filtered, "x");
  for (int i = 0; i < 9; ++i, ++xyz) {
    EXPECT_EQ(std::isfinite(xyz[0]), i == 0 || i == 2 || i == 6 || i == 8);
  }
}

TEST_F(OctomapUpdater, FilteredOutputUsesShmAndResizes)
{
  Config config;
  config.prefix = "debug";
  config.output_slots = 3;
  auto & harness = make(config);
  harness.monitor->startMonitor();
  std::vector<std::unique_ptr<Cloud>> received;
  std::vector<std::uint32_t> slots;
  shm_sensor_transport::ShmPointCloud2Subscriber sub(
    producer.get(), harness.output,
    [&](std::unique_ptr<Cloud> cloud, const auto & metadata) {
      slots.push_back(metadata.payload.slot_index);
      received.push_back(std::move(cloud));
    });
  auto pub = publisher(harness);
  ASSERT_TRUE(
    until(
      [&]() {
        const bool input_ready = pub->metadata_publisher()->get_subscription_count() > 0;
        const bool output_ready = sub.subscription()->get_publisher_count() > 0;
        return input_ready && output_ready;
      }));
  auto first = makeCloud({{std::numeric_limits<float>::quiet_NaN(), 0, 0}});
  first.header.stamp = producer->now();
  ASSERT_TRUE(pub->publish(first));
  ASSERT_TRUE(until([&]() {return received.size() == 1;}));
  auto larger = makeCloud(std::vector<std::array<float, 3>>(100, {2.0F, 0, 0}));
  larger.header.stamp = producer->now();
  ASSERT_TRUE(pub->publish(larger));
  ASSERT_TRUE(until([&]() {return received.size() == 2;}));
  EXPECT_EQ(received[0]->width, 1U);
  EXPECT_TRUE(finitePoints(*received[0]).empty());
  EXPECT_EQ(received[1]->width, 100U);
  EXPECT_EQ(received[1]->header, larger.header);
  for (std::size_t count = 3; count <= 5; ++count) {
    ASSERT_TRUE(pub->publish(larger));
    ASSERT_TRUE(until([&]() {return received.size() == count;}));
  }
  EXPECT_EQ(slots, (std::vector<std::uint32_t>{0, 0, 1, 2, 0}));
  EXPECT_EQ(
    producer->get_topic_names_and_types().count(
      producer->get_node_topics_interface()->resolve_topic_name(harness.output)), 0U);
}

TEST_F(OctomapUpdater, OrganizedOutputPreservesAttributesAndDefaultsToOneSlot)
{
  auto & harness = make();
  const auto handle = harness.monitor->excludeShape(std::make_shared<shapes::Sphere>(0.1));
  auto transform = Eigen::Isometry3d::Identity();
  transform.translation().x() = 1.0;
  harness.transforms.emplace(handle, transform);
  harness.monitor->startMonitor();
  std::vector<std::unique_ptr<Cloud>> received;
  std::vector<std::uint32_t> slots;
  shm_sensor_transport::ShmPointCloud2Subscriber sub(
    producer.get(), harness.output,
    [&](std::unique_ptr<Cloud> cloud, const auto & metadata) {
      slots.push_back(metadata.payload.slot_index);
      received.push_back(std::move(cloud));
    });
  auto pub = publisher(harness);
  ASSERT_TRUE(
    until(
      [&]() {
        const bool input_ready = pub->metadata_publisher()->get_subscription_count() > 0;
        const bool output_ready = sub.subscription()->get_publisher_count() > 0;
        return input_ready && output_ready;
      }));
  const auto nan = std::numeric_limits<float>::quiet_NaN();
  auto cloud = makeCloud(
    {{0.5F, 0, 0}, {1.0F, 0, 0}, {2.0F, 0, 0},
      {nan, 0, 0}, {4.0F, 0, 0}, {1.5F, 0, 0}});
  cloud.width = 3;
  cloud.height = 2;
  cloud.row_step = 3 * cloud.point_step;
  cloud.header.stamp = producer->now();
  sensor_msgs::msg::PointField intensity;
  intensity.name = "intensity";
  intensity.offset = 12;
  intensity.datatype = sensor_msgs::msg::PointField::FLOAT32;
  intensity.count = 1;
  cloud.fields.push_back(intensity);
  sensor_msgs::PointCloud2Iterator<float> values(cloud, "intensity");
  for (int i = 0; i < 6; ++i, ++values) {
    *values = static_cast<float>(20 + i);
  }
  for (std::size_t count = 1; count <= 2; ++count) {
    ASSERT_TRUE(pub->publish(cloud));
    ASSERT_TRUE(until([&]() {return received.size() == count;}));
  }
  EXPECT_EQ(slots, (std::vector<std::uint32_t>{0, 0}));
  const auto & output = *received.back();
  EXPECT_EQ(output.header, cloud.header);
  EXPECT_EQ(output.width, cloud.width);
  EXPECT_EQ(output.height, cloud.height);
  EXPECT_EQ(output.row_step, cloud.row_step);
  EXPECT_EQ(output.point_step, cloud.point_step);
  EXPECT_EQ(output.fields, cloud.fields);
  EXPECT_EQ(output.data.size(), cloud.data.size());
  EXPECT_FALSE(output.is_dense);
  sensor_msgs::PointCloud2ConstIterator<float> xyz(output, "x");
  sensor_msgs::PointCloud2ConstIterator<float> attribute(output, "intensity");
  for (int i = 0; i < 6; ++i, ++xyz, ++attribute) {
    const bool keep = i == 0 || i == 2 || i == 5;
    EXPECT_EQ(std::isfinite(xyz[0]), keep);
    if (!keep) {
      EXPECT_TRUE(std::isnan(xyz[0]) && std::isnan(xyz[1]) && std::isnan(xyz[2]));
    }
    EXPECT_FLOAT_EQ(*attribute, static_cast<float>(20 + i));
  }
}

TEST_F(OctomapUpdater, EmptyFilteredTopicCreatesNoOutputPublisher)
{
  Config config;
  config.filtered = false;
  auto & harness = make(config);
  harness.monitor->startMonitor();
  auto pub = publisher(harness);
  ASSERT_TRUE(until([&]() {return pub->metadata_publisher()->get_subscription_count() > 0;}));
  ASSERT_TRUE(pub->publish(makeCloud({{1.0F, 0, 0}})));
  ASSERT_TRUE(until([&]() {return harness.updates == 1;}));
  EXPECT_TRUE(producer->get_publishers_info_by_topic(harness.output + "/_shm").empty());
}

TEST_F(OctomapUpdater, QueuedTfCloudOwnsItsBytesAfterTheRingSlotIsOverwritten)
{
  Config config;
  config.rate = 0.01;
  auto & harness = make(config);
  harness.monitor->startMonitor();
  auto pub = publisher(harness, 1);
  ASSERT_TRUE(until([&]() {return pub->metadata_publisher()->get_subscription_count() > 0;}));
  auto first = makeCloud({{1.0F, 0, 0}});
  first.header.frame_id = "delayed_camera";
  first.header.stamp = producer->now();
  ASSERT_TRUE(pub->publish(first));
  pump();
  EXPECT_EQ(harness.updates, 0);
  auto overwrite = makeCloud({{2.0F, 0, 0}});
  overwrite.header = first.header;
  ASSERT_TRUE(pub->publish(overwrite));
  pump();
  tf2_ros::StaticTransformBroadcaster broadcaster(producer);
  geometry_msgs::msg::TransformStamped tf;
  tf.header.frame_id = "map";
  tf.child_frame_id = first.header.frame_id;
  tf.transform.rotation.w = 1;
  tf.transform.translation.x = 0.5;
  broadcaster.sendTransform(tf);
  ASSERT_TRUE(until([&]() {return harness.updates == 1;}));
  EXPECT_TRUE(harness.occupied(1.5));
  EXPECT_FALSE(harness.occupied(2.5));
}

TEST_F(OctomapUpdater, StopAndRestartResetTheBuiltInSubscriberRateLimit)
{
  Config config;
  config.rate = 0.01;
  auto & harness = make(config);
  harness.monitor->startMonitor();
  harness.monitor->startMonitor();
  auto pub = publisher(harness);
  ASSERT_TRUE(until([&]() {return pub->metadata_publisher()->get_subscription_count() == 1;}));
  ASSERT_TRUE(pub->publish(makeCloud({{1.0F, 0, 0}})));
  ASSERT_TRUE(until([&]() {return harness.updates == 1;}));
  ASSERT_TRUE(pub->publish(makeCloud({{2.0F, 0, 0}})));
  pump();
  EXPECT_EQ(harness.updates, 1);
  harness.monitor->stopMonitor();
  harness.monitor->stopMonitor();
  ASSERT_TRUE(until([&]() {return pub->metadata_publisher()->get_subscription_count() == 0;}));
  ASSERT_TRUE(pub->publish(makeCloud({{2.0F, 0, 0}})));
  pump();
  EXPECT_EQ(harness.updates, 1);
  harness.monitor->startMonitor();
  ASSERT_TRUE(until([&]() {return pub->metadata_publisher()->get_subscription_count() == 1;}));
  ASSERT_TRUE(pub->publish(makeCloud({{2.0F, 0, 0}})));
  ASSERT_TRUE(until([&]() {return harness.updates == 2;}));
  EXPECT_TRUE(harness.occupied(2.0));
}

TEST_F(OctomapUpdater, ImmediateStartStopDoesNotNeedBackgroundThreadStartup)
{
  auto & harness = make();
  // No executor spin or sleep between transitions: shutdown must also work
  // when the scheduler has not had a chance to run any subscription callback.
  for (int cycle = 0; cycle < 100; ++cycle) {
    harness.monitor->startMonitor();
    harness.monitor->stopMonitor();
  }
  EXPECT_EQ(harness.updates, 0);
}

TEST_F(OctomapUpdater, InvalidConfigurationIsRejected)
{
  auto & harness = make();
  harness.node->set_parameter(rclcpp::Parameter("cloud.point_subsample", 0));
  EXPECT_FALSE(harness.updater->setParams("cloud"));
  harness.node->set_parameter(rclcpp::Parameter("cloud.point_subsample", 1));
  harness.node->set_parameter(rclcpp::Parameter("cloud.max_range", -1.0));
  EXPECT_FALSE(harness.updater->setParams("cloud"));
  harness.node->set_parameter(rclcpp::Parameter("cloud.max_range", 3.0));
  harness.node->set_parameter(rclcpp::Parameter("cloud.filtered_cloud_topic", harness.input));
  EXPECT_FALSE(harness.updater->setParams("cloud"));
  harness.node->set_parameter(rclcpp::Parameter("cloud.filtered_cloud_topic", ""));
  harness.node->declare_parameter("cloud.filtered_cloud_slot_count", 0);
  EXPECT_FALSE(harness.updater->setParams("cloud"));
  harness.node->set_parameter(rclcpp::Parameter("cloud.filtered_cloud_slot_count", 1));
  harness.node->undeclare_parameter("cloud.max_range");
  EXPECT_FALSE(harness.updater->setParams("cloud"));
}

TEST_F(OctomapUpdater, MalformedCloudIsDroppedAndTheNextCloudIsProcessed)
{
  auto & harness = make();
  harness.monitor->startMonitor();
  auto pub = publisher(harness);
  ASSERT_TRUE(until([&]() {return pub->metadata_publisher()->get_subscription_count() > 0;}));
  auto malformed = makeCloud({{1.0F, 0, 0}});
  malformed.fields.clear();
  ASSERT_TRUE(pub->publish(malformed));
  pump();
  EXPECT_EQ(harness.updates, 0);
  malformed = makeCloud({{1.0F, 0, 0}});
  malformed.data.clear();
  ASSERT_TRUE(pub->publish(malformed));
  pump();
  EXPECT_EQ(harness.updates, 0);
  ASSERT_TRUE(pub->publish(makeCloud({{2.0F, 0, 0}})));
  ASSERT_TRUE(until([&]() {return harness.updates == 1;}));
}

TEST_F(OctomapUpdater, MissingRobotTransformsDoNotModifyTheMap)
{
  auto & harness = make();
  harness.cache_ok = false;
  harness.monitor->startMonitor();
  auto pub = publisher(harness);
  ASSERT_TRUE(until([&]() {return pub->metadata_publisher()->get_subscription_count() > 0;}));
  ASSERT_TRUE(pub->publish(makeCloud({{1.0F, 0, 0}})));
  pump();
  EXPECT_EQ(harness.updates, 0);
  EXPECT_TRUE(harness.snapshot().empty());
  harness.cache_ok = true;
  ASSERT_TRUE(pub->publish(makeCloud({{1.0F, 0, 0}})));
  ASSERT_TRUE(until([&]() {return harness.updates == 1;}));
}

TEST_F(OctomapUpdater, FirstCloudSelectsAnUnspecifiedMapFrame)
{
  Config config;
  config.frame.clear();
  auto & harness = make(config);
  harness.monitor->startMonitor();
  auto pub = publisher(harness);
  ASSERT_TRUE(until([&]() {return pub->metadata_publisher()->get_subscription_count() > 0;}));
  auto cloud = makeCloud({{1.0F, 0, 0}});
  cloud.header.frame_id = "first_camera";
  ASSERT_TRUE(pub->publish(cloud));
  ASSERT_TRUE(until([&]() {return harness.updates == 1;}));
  EXPECT_EQ(harness.monitor->getMapFrame(), "first_camera");
  EXPECT_TRUE(harness.occupied(1.0));
}

}  // namespace shm_moveit_transport_test
