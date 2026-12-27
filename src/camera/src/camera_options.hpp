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
  std::string detection_image_topic = "/camera/detection_image";
  std::string detection_image_compressed_topic = "/camera/detection_image/compressed";
  int detection_image_jpeg_quality = 85;
  bool pnp_enabled = true;
  // 默认值对应仿真西侧场景 RMUA19 小装甲；实机换装后须按实测尺寸与倾角修改。
  double pnp_armor_width_m = 0.1317;
  double pnp_armor_height_m = 0.0588;
  double pnp_max_rms_px = 2.0;
  double pnp_expected_normal_up = 0.25881904510252074;  // sin(0.262 rad)
  double pnp_normal_up_tolerance = 0.13;
  radar::PixelRoi ground_roi;

  bool ros_image() const { return camera_mode == "ros_image"; }
  void validate() const;
};

CameraOptions declare_options(rclcpp::Node& node);

}  // namespace camera
