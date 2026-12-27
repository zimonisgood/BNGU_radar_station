cmake_minimum_required(VERSION 3.16)
project(fusion)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(radar_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core calib3d)

add_executable(fusion_node src/fusion_node.cpp src/association.cpp)
target_compile_features(fusion_node PRIVATE cxx_std_17)
ament_target_dependencies(fusion_node rclcpp radar_interfaces sensor_msgs geometry_msgs
  diagnostic_msgs tf2 tf2_ros tf2_geometry_msgs)
target_link_libraries(fusion_node ${OpenCV_LIBS})
target_include_directories(fusion_node PRIVATE ${OpenCV_INCLUDE_DIRS})
install(TARGETS fusion_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_association test/test_association.cpp src/association.cpp)
  target_include_directories(test_association PRIVATE src)
  target_compile_definitions(test_association PRIVATE
    ASSIGNMENT_FIXTURE="${CMAKE_CURRENT_SOURCE_DIR}/../../tests/fixtures/assignment.csv")
endif()

ament_package()
