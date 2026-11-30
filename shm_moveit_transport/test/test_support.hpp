// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <functional>
#include <map>
#include <memory>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <gtest/gtest.h>
#include <pluginlib/class_loader.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <shm_sensor_transport/shm_publisher.hpp>
#include <shm_sensor_transport/shm_subscriber.hpp>
#if __has_include(<moveit/occupancy_map_monitor/occupancy_map_monitor.hpp>)
#include <moveit/occupancy_map_monitor/occupancy_map_monitor.hpp>
#else
#include <moveit/occupancy_map_monitor/occupancy_map_monitor.h>
#endif

namespace shm_moveit_transport_test
{
using namespace std::chrono_literals;
using Cloud = sensor_msgs::msg::PointCloud2;
using Updater = occupancy_map_monitor::OccupancyMapUpdater;
using Monitor = occupancy_map_monitor::OccupancyMapMonitor;
using TransformCache = occupancy_map_monitor::ShapeTransformCache;
using Loader = pluginlib::ClassLoader<Updater>;

struct Config
{
  double range{3.0};
  double rate{0.0};
  double padding{0.0};
  double scale{1.0};
  int subsample{1};
  bool filtered{true};
  int output_slots{0};
  std::string prefix;
  std::string frame{"map"};
};

inline Cloud makeCloud(const std::vector<std::array<float, 3>> & points)
{
  Cloud cloud;
  cloud.header.frame_id = "map";
  sensor_msgs::PointCloud2Modifier modifier(cloud);
  modifier.setPointCloud2FieldsByString(1, "xyz");
  modifier.resize(points.size());
  sensor_msgs::PointCloud2Iterator<float> it(cloud, "x");
  for (const auto & point : points) {
    it[0] = point[0];
    it[1] = point[1];
    it[2] = point[2];
    ++it;
  }
  return cloud;
}

inline std::vector<std::array<float, 3>> finitePoints(const Cloud & cloud)
{
  std::vector<std::array<float, 3>> result;
  sensor_msgs::PointCloud2ConstIterator<float> xyz(cloud, "x");
  for (std::size_t i = 0; i < static_cast<std::size_t>(cloud.width) * cloud.height; ++i, ++xyz) {
    if (std::isfinite(xyz[0]) && std::isfinite(xyz[1]) && std::isfinite(xyz[2])) {
      result.push_back({xyz[0], xyz[1], xyz[2]});
    }
  }
  return result;
}

struct Harness
{
  Harness(Loader & loader, int id, const Config & config, bool shm = true, bool automatic = false)
  {
    input = "points_" + std::to_string(id);
    output = "filtered_" + std::to_string(id);
    const std::string plugin = shm ? "shm_moveit_transport/PointCloudOctomapUpdater" :
      "occupancy_map_monitor/PointCloudOctomapUpdater";
    rclcpp::NodeOptions options;
    options.automatically_declare_parameters_from_overrides(true);
    options.parameter_overrides(
      {
        rclcpp::Parameter(
          "sensors", automatic ? std::vector<std::string>{"cloud"} :
          std::vector<std::string>{}),
        rclcpp::Parameter("octomap_frame", config.frame),
        rclcpp::Parameter("cloud.sensor_plugin", plugin),
        rclcpp::Parameter("cloud.point_cloud_topic", input),
        rclcpp::Parameter("cloud.filtered_cloud_topic", config.filtered ? output : ""),
        rclcpp::Parameter("cloud.max_range", config.range),
        rclcpp::Parameter("cloud.padding_offset", config.padding),
        rclcpp::Parameter("cloud.padding_scale", config.scale),
        rclcpp::Parameter("cloud.point_subsample", config.subsample),
        rclcpp::Parameter("cloud.max_update_rate", config.rate),
        rclcpp::Parameter("cloud.ns", config.prefix)});
    node = std::make_shared<rclcpp::Node>(
      "updater_" + std::to_string(id), "/shm_moveit_test",
      options);
    if (config.output_slots != 0) {
      node->declare_parameter("cloud.filtered_cloud_slot_count", config.output_slots);
    }
    auto buffer = std::make_shared<tf2_ros::Buffer>(node->get_clock());
    monitor = std::make_unique<Monitor>(node, buffer, config.frame, 0.1);
    if (!automatic) {
      updater = loader.createSharedInstance(plugin);
      updater->setMonitor(monitor.get());
      EXPECT_TRUE(updater->initialize(node));
      EXPECT_TRUE(updater->setParams("cloud"));
      monitor->addUpdater(updater);
    }
    monitor->setTransformCacheCallback(
      [this](const std::string &, const rclcpp::Time &, TransformCache & cache) {
        cache = transforms;
        return cache_ok.load();
      });
    monitor->getOcTreePtr()->setUpdateCallback([this]() {++updates;});
    if (!config.prefix.empty()) {
      output = config.prefix + "/" + output;
    }
  }
  ~Harness() {monitor->stopMonitor();}

  bool occupied(double x, double y = 0, double z = 0)
  {
    const auto & tree = monitor->getOcTreePtr();
    auto lock = tree->reading();
    const auto cell = tree->search(x, y, z);
    return cell && tree->isNodeOccupied(cell);
  }
  auto snapshot()
  {
    std::map<std::array<unsigned short, 3>, float> result;
    const auto & tree = monitor->getOcTreePtr();
    auto lock = tree->reading();
    for (auto it = tree->begin_leafs(); it != tree->end_leafs(); ++it) {
      auto key = it.getKey();
      result[{key[0], key[1], key[2]}] = it->getLogOdds();
    }
    return result;
  }

  rclcpp::Node::SharedPtr node;
  std::unique_ptr<Monitor> monitor;
  std::shared_ptr<Updater> updater;
  TransformCache transforms;
  std::atomic<bool> cache_ok{true};
  std::atomic<int> updates{0};
  std::string input;
  std::string output;
};

class OctomapUpdater : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}
  void SetUp() override
  {
    loader = std::make_unique<Loader>(
      "moveit_ros_occupancy_map_monitor", "occupancy_map_monitor::OccupancyMapUpdater");
    producer = std::make_shared<rclcpp::Node>("cloud_producer", "/shm_moveit_test");
    executor.add_node(producer);
  }
  void TearDown() override
  {
    for (auto & harness : harnesses) {
      // Detach while callback groups are still alive (including stock plugins).
      executor.remove_node(harness->node);
      harness->monitor->stopMonitor();
    }
    harnesses.clear();
    executor.remove_node(producer);
  }
  Harness & make(const Config & config = {}, bool shm = true, bool automatic = false)
  {
    static int next_id = 0;
    auto harness = std::make_unique<Harness>(*loader, ++next_id, config, shm, automatic);
    executor.add_node(harness->node);
    harnesses.push_back(std::move(harness));
    return *harnesses.back();
  }
  bool until(const std::function<bool()> & condition)
  {
    const auto deadline = std::chrono::steady_clock::now() + 5s;
    do {
      executor.spin_some();
      if (condition()) {
        return true;
      }
      std::this_thread::sleep_for(1ms);
    } while (std::chrono::steady_clock::now() < deadline);
    return false;
  }
  void pump(std::chrono::milliseconds duration = 40ms)
  {
    const auto deadline = std::chrono::steady_clock::now() + duration;
    while (std::chrono::steady_clock::now() < deadline) {
      executor.spin_some();
      std::this_thread::sleep_for(1ms);
    }
  }
  auto publisher(Harness & harness, int slots = 8)
  {
    shm_sensor_transport::ShmPublisherOptions options;
    options.slot_count = slots;
    options.allow_resize = true;
    return std::make_unique<shm_sensor_transport::ShmPointCloud2Publisher>(
      producer.get(), harness.input, options);
  }
  std::unique_ptr<Loader> loader;
  rclcpp::Node::SharedPtr producer;
  rclcpp::executors::SingleThreadedExecutor executor;
  std::vector<std::unique_ptr<Harness>> harnesses;
};
}  // namespace shm_moveit_transport_test
