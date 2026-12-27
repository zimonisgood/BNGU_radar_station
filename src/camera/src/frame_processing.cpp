#include "frame_processing.hpp"

#include <algorithm>
#include <utility>

#include <opencv2/imgproc.hpp>

namespace camera {
namespace {

struct ParsedClass {
  std::string team;
  int robot_id = 0;
};

ParsedClass parse_robot_class(const std::string& name) {
  if (name.size() != 2 || (name[0] != 'R' && name[0] != 'B') || name[1] < '1' || name[1] > '7') {
    return {};
  }
  return {name.substr(0, 1), name[1] - '0'};
}

std::vector<RawDetection> detect_color_targets(const cv::Mat& bgr, const CameraOptions& options) {
  std::vector<RawDetection> targets;
  cv::Mat hsv;
  cv::cvtColor(bgr, hsv, cv::COLOR_BGR2HSV);

  const int saturation = std::clamp(options.color_target_min_saturation, 0, 255);
  const int value = std::clamp(options.color_target_min_value, 0, 255);
  cv::Mat red_low;
  cv::Mat red_high;
  cv::Mat red;
  cv::Mat blue;
  cv::inRange(hsv, cv::Scalar(0, saturation, value), cv::Scalar(10, 255, 255), red_low);
  cv::inRange(hsv, cv::Scalar(170, saturation, value), cv::Scalar(180, 255, 255), red_high);
  cv::bitwise_or(red_low, red_high, red);
  cv::inRange(hsv, cv::Scalar(100, saturation, value), cv::Scalar(130, 255, 255), blue);

  const cv::Mat kernel = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(5, 5));
  struct Candidate {
    cv::Rect box;
    std::string team;
    double area;
  };
  std::vector<Candidate> candidates;
  for (int pass = 0; pass < 2; ++pass) {
    cv::Mat mask = (pass == 0) ? red.clone() : blue.clone();
    cv::morphologyEx(mask, mask, cv::MORPH_OPEN, kernel);
    cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, kernel);
    std::vector<std::vector<cv::Point>> contours;
    cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
    for (const auto& contour : contours) {
      const double area = cv::contourArea(contour);
      if (area < static_cast<double>(options.color_target_min_area_px)) {
        continue;
      }
      const cv::Rect box = cv::boundingRect(contour);
      if (box.width < 3 || box.height < 3) {
        continue;
      }
      candidates.push_back({box, pass == 0 ? "R" : "B", area});
    }
  }
  std::sort(candidates.begin(), candidates.end(),
            [](const Candidate& a, const Candidate& b) { return a.area > b.area; });
  if (static_cast<int>(candidates.size()) > options.color_target_max_detections) {
    candidates.resize(static_cast<std::size_t>(options.color_target_max_detections));
  }
  for (const auto& candidate : candidates) {
    RawDetection detection;
    detection.class_name = candidate.team == "R" ? "target_red" : "target_blue";
    detection.team = candidate.team;
    detection.robot_id = 0;
    const double fill = candidate.area / std::max(1.0, static_cast<double>(candidate.box.area()));
    detection.confidence = static_cast<float>(std::min(0.99, 0.5 + 0.49 * fill));
    detection.box = candidate.box;
    detection.ground_box = candidate.box;
    targets.push_back(detection);
  }
  return targets;
}

bool map_pixel_to_field(const radar::AppConfig& config, const radar::MapPoint& mp, double& x_m,
                        double& y_m) {
  if (!mp.valid || mp.y >= config.map_size.width || mp.x >= config.map_size.height) {
    return false;
  }
  // 历史单应性地图约定：map 图像 1 px = 1 cm。
  // state B: serial=(map.y, map.x)
  // state R: serial=(map_w - map.y, map_h - map.x)
  double sx = 0.0;
  double sy = 0.0;
  if (config.state == "R") {
    sx = static_cast<double>(config.map_size.width - mp.y);
    sy = static_cast<double>(config.map_size.height - mp.x);
  } else {
    sx = static_cast<double>(mp.y);
    sy = static_cast<double>(mp.x);
  }
  x_m = sx / 100.0;
  y_m = sy / 100.0;
  return true;
}

sensor_msgs::msg::CameraInfo::ConstSharedPtr find_info(const InfoQueue& queue, const Stamp& stamp) {
  // 精确同戳优先；零戳是静态内参，不能用其他时刻的动态内参代替。
  sensor_msgs::msg::CameraInfo::ConstSharedPtr fallback;
  for (auto it = queue.rbegin(); it != queue.rend(); ++it) {
    const auto& time = (*it)->header.stamp;
    if (time == stamp)
      return *it;
    if (!fallback && time == Stamp{})
      fallback = *it;
  }
  return fallback;
}

}  // namespace

std::vector<RawDetection> postprocess(const cv::Mat& frame,
                                      const std::vector<radar::RobotDetection>& robots,
                                      const CameraOptions& options) {
  std::vector<RawDetection> detections;
  for (const auto& robot : robots) {
    const auto& armor = robot.armor;
    const auto parsed = parse_robot_class(armor.cls);
    // 装甲框用于身份关联，车体框底部用于地面投影。
    detections.push_back({armor.cls, parsed.team, parsed.robot_id, armor.conf, armor.xywh,
                          robot.car, parsed.robot_id == 0});
  }

  if (options.color_target_fallback && detections.empty()) {
    return detect_color_targets(frame, options);
  }
  return detections;
}

FrameGeometry check_camera_info(const InfoQueue& queue, const Stamp& stamp,
                                const std::string& frame_id, cv::Size size, bool rectified) {
  FrameGeometry geometry;
  const auto info = find_info(queue, stamp);
  if (!info)
    return geometry;
  geometry.info_stamp = info->header.stamp;
  auto& intrinsics = geometry.intrinsics;
  intrinsics.width = static_cast<int>(info->width);
  intrinsics.height = static_cast<int>(info->height);
  intrinsics.K = cv::Matx33d(info->k.data());
  intrinsics.D = cv::Mat(info->d, true);
  intrinsics.distortion_model = info->distortion_model;
  intrinsics.frame_id = info->header.frame_id;

  geometry.detail.clear();
  geometry.status =
      radar::ValidateCameraInfo(intrinsics, size.width, size.height, &geometry.detail);
  if (intrinsics.width == 0)
    geometry.status = Status::NO_CAMERA_INFO;
  if (geometry.status != Status::OK)
    return geometry;
  // 整流图只校验原始 D，投影时不再去畸变。
  if (rectified)
    intrinsics.D.release();
  if (!intrinsics.frame_id.empty() && !frame_id.empty() && intrinsics.frame_id != frame_id) {
    geometry.status = Status::TF_FRAME_MISMATCH;
    geometry.detail = "CameraInfo frame '" + intrinsics.frame_id +
                      "' does not match image frame '" + frame_id + "'";
  }
  return geometry;
}

radar::ProjectionResult project_ground(const RawDetection& raw, const FrameGeometry& geometry,
                                       const CameraOptions& options) {
  if (geometry.status != Status::OK) {
    radar::ProjectionResult failure;
    failure.status = geometry.status;
    failure.detail = geometry.detail;
    return failure;
  }
  const auto& intrinsics = geometry.intrinsics;
  const auto& box = raw.ground_box;
  const double u = std::min(box.x + 0.5 * box.width, intrinsics.width - 1e-6);
  const double v = std::min(box.y + (1.0 + options.ground_contact_offset_ratio) * box.height,
                            intrinsics.height - 1e-6);
  const radar::GroundPlane plane{options.ground_plane_z, options.ground_min_range_m,
                                 options.ground_max_range_m};
  return radar::ProjectGroundPoint(intrinsics, {u, v}, geometry.target_from_camera, plane,
                                   options.ground_roi);
}

radar::ProjectionResult project_homography(const RawDetection& raw, cv::Size size,
                                           const radar::AppConfig& config,
                                           const radar::Calibration& calibration,
                                           const cv::Mat& mask) {
  radar::ProjectionResult projection;
  if (calibration.M_ground.empty()) {
    projection.status = Status::NO_CALIBRATION;
    projection.detail = "hardware homography calibration is not loaded";
    return projection;
  }
  const float px =
      std::min(static_cast<float>(raw.box.x) + 0.5f * static_cast<float>(raw.box.width),
               static_cast<float>(size.width - 1));
  const float py =
      std::min(static_cast<float>(raw.box.y) + 1.5f * static_cast<float>(raw.box.height),
               static_cast<float>(size.height - 1));
  const auto mp = radar::MapCameraPoint({px, py}, calibration, mask);
  projection.status = radar::ProjectionStatus::OUT_OF_RANGE;
  double field_x = 0.0;
  double field_y = 0.0;
  if (map_pixel_to_field(config, mp, field_x, field_y)) {
    projection.ok = true;
    projection.status = radar::ProjectionStatus::OK;
    projection.point = cv::Point3d(field_x, field_y, 0.0);
  }

  return projection;
}

FrameOutput::FrameOutput(const Stamp& stamp, const std::string& frame,
                         const std::string& target_frame) {
  array.header.stamp = stamp;
  array.header.frame_id = frame;
  best.header.stamp = stamp;
  best.header.frame_id = target_frame;
  best.source = "camera";
  best.valid = false;
  best.status = "NONE";
  best.pose.pose.orientation.w = 1.0;
}

void FrameOutput::add(const RawDetection& raw, const radar::ProjectionResult& projection) {
  auto& det = array.detections.emplace_back();
  det.header = array.header;
  det.class_name = raw.class_name;
  det.team = raw.team;
  det.robot_id = raw.robot_id;
  det.confidence = raw.confidence;
  det.x_min = static_cast<float>(raw.box.x);
  det.y_min = static_cast<float>(raw.box.y);
  det.x_max = static_cast<float>(raw.box.x + raw.box.width);
  det.y_max = static_cast<float>(raw.box.y + raw.box.height);

  last_status = projection.status;
  det.localization_status = radar::ProjectionStatusName(projection.status);
  if (!projection.ok)
    return;
  det.has_field_position = true;
  det.field_position.x = projection.point.x;
  det.field_position.y = projection.point.y;
  det.field_position.z = projection.point.z;
  ++localized;
  // 同置信度保留先出现的目标。
  if (!best.valid || raw.confidence > best.confidence) {
    best.valid = true;
    best.status = "DETECTED";
    best.track_id = static_cast<uint32_t>(std::max(raw.robot_id, 0));
    best.confidence = raw.confidence;
    best.pose.pose.position = det.field_position;
  }
}

}  // namespace camera
