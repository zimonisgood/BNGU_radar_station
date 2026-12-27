#include "camera_options.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

#include <rclcpp/rclcpp.hpp>

namespace camera {

CameraOptions declare_options(rclcpp::Node& node) {
  CameraOptions options;
  auto read = [&node](const char* name, auto& value) {
    value = node.declare_parameter(name, value);
  };
  read("config_file", options.config_file);
  read("project_root", options.project_root);
  read("camera_mode", options.camera_mode);
  read("infer_backend", options.infer_backend);
  read("process_rate", options.process_rate);
  read("detections_topic", options.detections_topic);
  read("target_topic", options.target_topic);
  read("target_frame", options.target_frame);
  read("diagnostics_topic", options.diagnostics_topic);
  read("diagnostics_rate", options.diagnostics_rate);
  read("camera_info_topic", options.camera_info_topic);
  read("camera_frame", options.camera_frame);
  read("ground_plane_z", options.ground_plane_z);
  read("ground_min_range_m", options.ground_min_range_m);
  read("ground_max_range_m", options.ground_max_range_m);
  read("ground_contact_offset_ratio", options.ground_contact_offset_ratio);
  read("tf_timeout_ms", options.tf_timeout_ms);
  read("image_is_undistorted", options.image_is_undistorted);
  read("color_target_fallback", options.color_target_fallback);
  read("color_target_min_area_px", options.color_target_min_area_px);
  read("color_target_min_saturation", options.color_target_min_saturation);
  read("color_target_min_value", options.color_target_min_value);
  read("color_target_max_detections", options.color_target_max_detections);
  read("input_only", options.input_only);
  read("image_topic", options.image_topic);
  read("detection_image_topic", options.detection_image_topic);
  read("detection_image_compressed_topic", options.detection_image_compressed_topic);
  read("detection_image_jpeg_quality", options.detection_image_jpeg_quality);
  read("pnp_enabled", options.pnp_enabled);
  read("pnp_armor_width_m", options.pnp_armor_width_m);
  read("pnp_armor_height_m", options.pnp_armor_height_m);
  read("pnp_max_rms_px", options.pnp_max_rms_px);
  read("pnp_expected_normal_up", options.pnp_expected_normal_up);
  read("pnp_normal_up_tolerance", options.pnp_normal_up_tolerance);
  if (options.target_frame.empty()) {
    options.target_frame = options.ros_image() ? "field" : "camera_map";
  }
  const auto roi = node.declare_parameter<std::vector<double>>("ground_roi", {0.0, 0.0, 1.0, 1.0});
  if (roi.size() != 4 ||
      !std::all_of(roi.begin(), roi.end(), [](double x) { return std::isfinite(x); })) {
    throw std::invalid_argument("ground_roi must have four values [x_min,y_min,x_max,y_max]");
  }
  options.ground_roi = {roi[0], roi[1], roi[2], roi[3]};
  options.validate();
  return options;
}

void CameraOptions::validate() const {
  if (color_target_max_detections < 0 || !std::isfinite(ground_plane_z) ||
      !std::isfinite(ground_contact_offset_ratio) || !std::isfinite(ground_max_range_m) ||
      !(ground_min_range_m >= 0 && ground_min_range_m < ground_max_range_m)) {
    throw std::invalid_argument("invalid color target count or ground geometry");
  }

  if (ground_roi.x_min < 0.0 || ground_roi.x_max > 1.0 || ground_roi.y_min < 0.0 ||
      ground_roi.y_max > 1.0 || ground_roi.x_min >= ground_roi.x_max ||
      ground_roi.y_min >= ground_roi.y_max) {
    throw std::invalid_argument("ground_roi must be a valid normalized rectangle");
  }

  if (input_only && !ros_image()) {
    throw std::invalid_argument("input_only requires camera_mode=ros_image");
  }

  if (detection_image_topic.empty() || detection_image_compressed_topic.empty() ||
      detection_image_jpeg_quality < 1 || detection_image_jpeg_quality > 100) {
    throw std::invalid_argument("invalid annotated image topic or JPEG quality");
  }
  if (!std::isfinite(pnp_armor_width_m) || pnp_armor_width_m <= 0.0 ||
      !std::isfinite(pnp_armor_height_m) || pnp_armor_height_m <= 0.0 ||
      !std::isfinite(pnp_max_rms_px) || pnp_max_rms_px <= 0.0 ||
      !std::isfinite(pnp_expected_normal_up) || std::abs(pnp_expected_normal_up) > 1.0 ||
      !std::isfinite(pnp_normal_up_tolerance) || pnp_normal_up_tolerance <= 0.0) {
    throw std::invalid_argument("invalid PnP geometry parameters");
  }
}
}  // namespace camera
