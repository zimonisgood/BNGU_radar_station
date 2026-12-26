cmake_minimum_required(VERSION 3.5...3.13)
project(registration)

if(NOT CMAKE_CXX_STANDARD)
    set(CMAKE_CXX_STANDARD 17)
    set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
endif()

if(POLICY CMP0074)
    cmake_policy(SET CMP0074 NEW)
endif()
if(POLICY CMP0144)
    cmake_policy(SET CMP0144 NEW)
endif()
set(CMAKE_POLICY_DEFAULT_CMP0074 NEW)
set(CMAKE_POLICY_DEFAULT_CMP0144 NEW)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(OpenSSL REQUIRED)
find_package(Boost REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io filters registration search)

# 配准流水线各节点(每个功能一个独立可执行文件)
set(registration_nodes
    icp_node                # ICP 配准到静态参考点云
    background_filter_node  # 先验占据栅格背景过滤
)

foreach(node ${registration_nodes})
    add_executable(${node} src/${node}.cpp)
    target_include_directories(${node} PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
    target_include_directories(${node} SYSTEM PRIVATE ${PCL_INCLUDE_DIRS})
    target_compile_options(${node} PRIVATE ${PCL_DEFINITIONS})
    target_link_libraries(${node} ${PCL_LIBRARIES} OpenSSL::Crypto)
    ament_target_dependencies(${node}
        rclcpp
        sensor_msgs
        pcl_conversions
        diagnostic_msgs
    )
endforeach()

# ICP additionally uses TF2 for the optional field<-lidar initial guess.
ament_target_dependencies(icp_node
    geometry_msgs
    tf2
    tf2_ros
)

install(TARGETS ${registration_nodes}
    DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch config mesh include
    DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
    find_package(ament_cmake_gtest REQUIRED)
    ament_add_gtest(map_metadata_test test/map_metadata_test.cpp)
    target_include_directories(map_metadata_test PRIVATE include)
    target_link_libraries(map_metadata_test OpenSSL::Crypto)
endif()

ament_package()
