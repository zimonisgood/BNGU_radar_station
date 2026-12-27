#pragma once

#include <string>

#include "radar/geo/ground_projector.hpp"

namespace rclcpp {
class Node;
}

namespace camera {

struct CameraOptions {
  std::string config_file = "cpp/configs/config.yaml";
  std::string project_root;
  std::string camera_mode;
  std::string infer_backend;
  double process_rate = 5.0;
  std::string detections_topic = "/camera/detections";
  std::string target_topic = "/target/camera";
  std::string target_frame;
  std::string diagnostics_topic = "/camera/diagnostics";
  double diagnostics_rate = 1.0;
  std::string camera_info_topic = "/camera/camera_info";
  std::string camera_frame;
  double ground_plane_z = 0.0;
  double ground_min_range_m = 0.5;
  double ground_max_range_m = 80.0;
  double ground_contact_offset_ratio = 0.0;
  int tf_timeout_ms = 50;
  bool image_is_undistorted = false;
  bool color_target_fallback = false;
  int color_target_min_area_px = 300;
  int color_target_min_saturation = 120;
  int color_target_min_value = 50;
  int color_target_max_detections = 8;
  bool input_only = false;
  std::string image_topic = "/camera/image_raw";
  radar::PixelRoi ground_roi;

  bool ros_image() const { return camera_mode == "ros_image"; }
  void validate() const;
};

CameraOptions declare_options(rclcpp::Node& node);

}  // namespace camera
