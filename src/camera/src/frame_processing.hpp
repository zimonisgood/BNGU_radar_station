#pragma once

#include <deque>
#include <optional>
#include <string>
#include <vector>

#include <radar_interfaces/msg/camera_detection_array.hpp>
#include <radar_interfaces/msg/target_position.hpp>
#include <sensor_msgs/msg/camera_info.hpp>

#include "camera_options.hpp"
#include "radar/geo/calibration.hpp"
#include "radar/pipeline/roi_packer.hpp"

namespace camera {

using InfoQueue = std::deque<sensor_msgs::msg::CameraInfo::ConstSharedPtr>;
using Stamp = builtin_interfaces::msg::Time;
using Status = radar::ProjectionStatus;

struct RawDetection {
  std::string class_name;
  std::string team;
  int robot_id = 0;
  float confidence = 0.0f;
  cv::Rect box;                   // 发布用的图像框
  cv::Rect ground_box;            // 地面接触点所用的框
  bool identity_unknown = false;  // 类名不是 R#/B#，仍可发布 2D
};

std::vector<RawDetection> postprocess(const cv::Mat& frame,
                                      const std::vector<radar::RobotDetection>& robots,
                                      const CameraOptions& options);

// 逐帧准备内参与 TF，所有检测共用同一时刻的投影条件。
struct FrameGeometry {
  radar::CameraIntrinsics intrinsics;
  cv::Matx44d target_from_camera = cv::Matx44d::eye();
  Stamp info_stamp;
  Status status = Status::NO_CAMERA_INFO;
  std::string detail = "no CameraInfo received";
};

FrameGeometry check_camera_info(const InfoQueue& queue, const Stamp& stamp,
                                const std::string& frame_id, cv::Size size, bool rectified);

radar::ProjectionResult project_ground(const RawDetection& raw, const FrameGeometry& geometry,
                                       const CameraOptions& options);
radar::ProjectionResult project_homography(const RawDetection& raw, cv::Size size,
                                           const radar::AppConfig& config,
                                           const radar::Calibration& calibration,
                                           const cv::Mat& mask);

struct FrameOutput {
  radar_interfaces::msg::CameraDetectionArray array;
  radar_interfaces::msg::TargetPosition best;
  std::size_t localized = 0;
  std::optional<Status> last_status;

  FrameOutput(const Stamp& stamp, const std::string& frame, const std::string& target_frame);
  void add(const RawDetection& raw, const radar::ProjectionResult& projection);
};
}  // namespace camera
