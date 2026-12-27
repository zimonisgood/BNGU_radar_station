cmake_minimum_required(VERSION 3.16)
project(camera)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(radar_interfaces REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

add_subdirectory(../../cpp radar_core_build EXCLUDE_FROM_ALL)

add_library(camera_processing STATIC src/frame_processing.cpp src/camera_options.cpp
                                       src/detection_view.cpp)
target_link_libraries(camera_processing radar_core)
target_include_directories(camera_processing PUBLIC src)
ament_target_dependencies(camera_processing rclcpp radar_interfaces sensor_msgs)

add_executable(camera_ros_node src/camera_ros_node.cpp)
target_link_libraries(camera_ros_node camera_processing)
ament_target_dependencies(camera_ros_node
  rclcpp radar_interfaces sensor_msgs geometry_msgs cv_bridge
  tf2 tf2_ros tf2_geometry_msgs diagnostic_msgs)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_terrain test/test_terrain.cpp)
  target_link_libraries(test_terrain camera_processing)
  ament_add_gtest(test_ground_projector test/test_ground_projector.cpp)
  target_link_libraries(test_ground_projector radar_core)
  ament_add_gtest(test_pipeline test/test_pipeline.cpp)
  target_link_libraries(test_pipeline radar_core)
  ament_add_gtest(test_frame_processing test/test_frame_processing.cpp)
  target_link_libraries(test_frame_processing camera_processing)
  ament_add_gtest(test_detection_view test/test_detection_view.cpp)
  target_link_libraries(test_detection_view camera_processing)
endif()

install(TARGETS camera_ros_node
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME})

ament_package()
