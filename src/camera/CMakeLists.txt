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
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs highgui videoio dnn calib3d)
find_package(yaml-cpp REQUIRED)
find_package(Threads REQUIRED)

# 复用 cpp/ 下的相机 MVP 核心代码
set(RADAR_CPP_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/../../cpp)

set(RADAR_CORE_SOURCES
  ${RADAR_CPP_ROOT}/src/config/config.cpp
  ${RADAR_CPP_ROOT}/src/infer/preprocess.cpp
  ${RADAR_CPP_ROOT}/src/infer/detector_factory.cpp
  ${RADAR_CPP_ROOT}/src/camera/frame_source.cpp
  ${RADAR_CPP_ROOT}/src/geo/calibration.cpp
  ${RADAR_CPP_ROOT}/src/geo/ground_projector.cpp
  ${RADAR_CPP_ROOT}/src/geo/pnp_estimator.cpp
  ${RADAR_CPP_ROOT}/src/pipeline/roi_packer.cpp
)

option(RADAR_WITH_MVS "Enable Hikvision MVS camera" ON)
if(RADAR_WITH_MVS)
  list(APPEND CMAKE_MODULE_PATH ${RADAR_CPP_ROOT}/cmake)
  find_package(MVS QUIET)
  if(MVS_FOUND)
    list(APPEND RADAR_CORE_SOURCES ${RADAR_CPP_ROOT}/src/camera/hik_camera.cpp)
    message(STATUS "camera: MVS ON")
  else()
    message(WARNING "camera: MVS SDK not found; Hik camera disabled")
  endif()
endif()

add_library(radar_core STATIC ${RADAR_CORE_SOURCES})
target_include_directories(radar_core PUBLIC
  ${RADAR_CPP_ROOT}/include
  ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(radar_core PUBLIC ${OpenCV_LIBS} yaml-cpp Threads::Threads)


option(RADAR_WITH_TENSORRT "Enable TensorRT for the ROS camera node" OFF)
if(RADAR_WITH_TENSORRT)
  list(APPEND CMAKE_MODULE_PATH ${RADAR_CPP_ROOT}/cmake)
  find_package(CUDAToolkit REQUIRED)
  find_package(TensorRT REQUIRED)
  target_compile_definitions(radar_core PRIVATE RADAR_WITH_TENSORRT)
  target_include_directories(radar_core PRIVATE ${TENSORRT_INCLUDE_DIRS})
  target_link_libraries(radar_core PUBLIC ${TENSORRT_LIBRARIES} CUDA::cudart)
  message(STATUS "camera: TensorRT ON")
endif()

if(RADAR_WITH_MVS AND MVS_FOUND)
  target_compile_definitions(radar_core PUBLIC RADAR_WITH_MVS)
  target_include_directories(radar_core PUBLIC ${MVS_INCLUDE_DIRS})
  target_link_libraries(radar_core PUBLIC ${MVS_LIBRARIES})
endif()

add_executable(camera_ros_node src/camera_ros_node.cpp)
target_link_libraries(camera_ros_node radar_core)
ament_target_dependencies(camera_ros_node
  rclcpp radar_interfaces sensor_msgs cv_bridge
  tf2 tf2_ros tf2_geometry_msgs diagnostic_msgs)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_ground_projector test/test_ground_projector.cpp)
  target_link_libraries(test_ground_projector radar_core)
endif()

install(TARGETS camera_ros_node
  DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME})

ament_package()
