cmake_minimum_required(VERSION 3.16)
project(shm_moveit_transport)

find_package(ament_cmake REQUIRED)
find_package(geometric_shapes REQUIRED)
find_package(message_filters REQUIRED)
find_package(moveit_ros_occupancy_map_monitor REQUIRED)
find_package(moveit_ros_perception REQUIRED)
find_package(octomap REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(shm_sensor_transport REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

if(TARGET moveit_ros_occupancy_map_monitor::moveit_ros_occupancy_map_monitor)
  set(monitor_target moveit_ros_occupancy_map_monitor::moveit_ros_occupancy_map_monitor)
else()
  set(monitor_target moveit_ros_occupancy_map_monitor)
endif()

if(TARGET moveit_ros_perception::moveit_point_containment_filter)
  set(shape_filter_target moveit_ros_perception::moveit_point_containment_filter)
else()
  set(shape_filter_target moveit_point_containment_filter)
endif()

add_library(${PROJECT_NAME} SHARED
  src/pointcloud_octomap_updater.cpp
  src/cloud_integration.cpp)
target_compile_features(${PROJECT_NAME} PUBLIC cxx_std_17)
target_compile_options(${PROJECT_NAME} PRIVATE -Wall -Wextra -Wpedantic)
target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_include_directories(${PROJECT_NAME} SYSTEM PUBLIC ${moveit_ros_perception_INCLUDE_DIRS})
target_link_libraries(${PROJECT_NAME} PUBLIC
  ${monitor_target}
  ${shape_filter_target}
  shm_sensor_transport::shm_sensor_transport
  rclcpp::rclcpp
  pluginlib::pluginlib
  message_filters::message_filters
  tf2_ros::tf2_ros
  tf2_geometry_msgs::tf2_geometry_msgs
  ${sensor_msgs_TARGETS})

pluginlib_export_plugin_description_file(moveit_ros_occupancy_map_monitor plugins.xml)
install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
install(FILES README.md plugins.xml LICENSE LICENSE.moveit DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_uncrustify REQUIRED)
  find_package(ament_cmake_xmllint REQUIRED)
  ament_add_gtest(test_octomap_updater test/test_octomap_updater.cpp TIMEOUT 90)
  target_link_libraries(test_octomap_updater ${PROJECT_NAME})
  set_tests_properties(test_octomap_updater PROPERTIES
    ENVIRONMENT "RMW_IMPLEMENTATION=rmw_fastrtps_cpp;ROS_DOMAIN_ID=228;ROS_LOG_DIR=${CMAKE_CURRENT_BINARY_DIR}/ros_logs")
  ament_uncrustify()
  ament_xmllint()
endif()

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(moveit_ros_occupancy_map_monitor moveit_ros_perception
  shm_sensor_transport rclcpp pluginlib message_filters sensor_msgs tf2_ros tf2_geometry_msgs
  geometric_shapes octomap tf2)
ament_package()
