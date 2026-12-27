#include "detection_view.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

namespace camera {
namespace {

constexpr int kMinColorDominance = 16;
constexpr int kBoxPaddingPx = 2;
constexpr double kNormalAxisLengthM = 0.12;
const cv::Scalar kOutline{0, 0, 0};
const cv::Scalar kCarColor{0, 220, 0};
const cv::Scalar kPoseColor{0, 255, 255};
const cv::Scalar kPoseFailureColor{0, 165, 255};

cv::Scalar team_color(const std::string& team) {
  if (team == "R")
    return {0, 0, 255};
  if (team == "B")
    return {255, 80, 0};
  return kPoseFailureColor;
}

bool known_identity(const RawDetection& detection) {
  return !detection.identity_unknown && (detection.team == "R" || detection.team == "B") &&
         detection.robot_id >= 1 && detection.robot_id <= 7 &&
         detection.class_name == detection.team + std::to_string(detection.robot_id);
}

const char* pnp_status_name(radar::PnpStatus status) {
  switch (status) {
    case radar::PnpStatus::OK:
      return "OK";
    case radar::PnpStatus::NO_PHYSICAL_SOLUTION:
      return "no physical solution";
    case radar::PnpStatus::HIGH_RESIDUAL:
      return "high residual";
    case radar::PnpStatus::AMBIGUOUS:
      return "ambiguous";
    default:
      return "invalid geometry";
  }
}

// 在检测框内按队伍颜色提取左右灯条端点的亚像素位置，顺序为左上、右上、右下、左下。
bool extract_light_bar_corners(const cv::Mat& image, const RawDetection& detection,
                               std::array<cv::Point2d, 4>* corners) {
  if (image.empty() || image.type() != CV_8UC3)
    return false;
  const cv::Rect bounds(0, 0, image.cols, image.rows);
  const cv::Rect box = detection.box & bounds;
  if (box.width < 4 || box.height < 4)
    return false;
  const cv::Rect crop = cv::Rect(box.x - kBoxPaddingPx, box.y - kBoxPaddingPx,
                                 box.width + 2 * kBoxPaddingPx, box.height + 2 * kBoxPaddingPx) &
                        bounds;
  const int half = crop.width / 2;
  if (crop.width < 4 || crop.height < 4 || half < 2)
    return false;
  const bool red = detection.team != "B";
  cv::Mat mask = cv::Mat::zeros(crop.size(), CV_8UC1);
  for (int y = 0; y < crop.height; ++y) {
    for (int x = 0; x < crop.width; ++x) {
      const auto pixel = image.at<cv::Vec3b>(crop.y + y, crop.x + x);
      const int score = red ? int(pixel[2]) - std::max(pixel[1], pixel[0])
                            : int(pixel[0]) - std::max(pixel[1], pixel[2]);
      mask.at<uchar>(y, x) = score > kMinColorDominance ? 255 : 0;
    }
  }
  cv::Mat labels, stats, centroids;
  const int count = cv::connectedComponentsWithStats(mask, labels, stats, centroids);
  std::array<int, 2> bars{0, 0};
  for (int label = 1; label < count; ++label) {
    const int height = stats.at<int>(label, cv::CC_STAT_HEIGHT);
    const int width = stats.at<int>(label, cv::CC_STAT_WIDTH);
    if (height < 4 || height < width)
      continue;
    const int side = centroids.at<double>(label, 0) < half ? 0 : 1;
    if (!bars[side] ||
        stats.at<int>(label, cv::CC_STAT_AREA) > stats.at<int>(bars[side], cv::CC_STAT_AREA))
      bars[side] = label;
  }
  if (!bars[0] || !bars[1])
    return false;
  std::array<cv::Point2d, 4> result;
  for (int side = 0; side < 2; ++side) {
    const int x_begin = crop.x + (side == 0 ? 0 : half);
    const int x_end = crop.x + (side == 0 ? half : crop.width);
    int top = crop.y + crop.height;
    int bottom = -1;
    std::vector<double> weight_sum(crop.height, 0.0);
    std::vector<double> x_sum(crop.height, 0.0);
    for (int y = crop.y; y < crop.y + crop.height; ++y) {
      const cv::Vec3b* row = image.ptr<cv::Vec3b>(y);
      double row_weight = 0.0;
      double row_x = 0.0;
      for (int x = x_begin; x < x_end; ++x) {
        const auto& pixel = row[x];
        const int score = red ? static_cast<int>(pixel[2]) - std::max(pixel[1], pixel[0])
                              : static_cast<int>(pixel[0]) - std::max(pixel[1], pixel[2]);
        if (labels.at<int>(y - crop.y, x - crop.x) != bars[side] || score <= kMinColorDominance)
          continue;
        row_weight += score;
        row_x += static_cast<double>(score) * x;
      }
      if (row_weight > 0.0) {
        weight_sum[y - crop.y] = row_weight;
        x_sum[y - crop.y] = row_x;
        top = std::min(top, y);
        bottom = std::max(bottom, y);
      }
    }
    if (bottom - top < 3)
      return false;
    auto edge_x = [&](int edge_y) {
      double weight = 0.0;
      double weighted_x = 0.0;
      for (int y = std::max(crop.y, edge_y - 1);
           y <= std::min(crop.y + crop.height - 1, edge_y + 1); ++y) {
        weight += weight_sum[y - crop.y];
        weighted_x += x_sum[y - crop.y];
      }
      return weight > 0.0 ? weighted_x / weight : 0.0;
    };
    const double top_x = edge_x(top);
    const double bottom_x = edge_x(bottom);
    if (side == 0) {
      result[0] = {top_x, static_cast<double>(top)};
      result[3] = {bottom_x, static_cast<double>(bottom)};
    } else {
      result[1] = {top_x, static_cast<double>(top)};
      result[2] = {bottom_x, static_cast<double>(bottom)};
    }
  }
  *corners = result;
  return true;
}

void build_reprojection_overlay(const std::array<cv::Point3d, 4>& object,
                                const radar::PnpResult& pose, const FrameGeometry& geometry,
                                ArmorPoseEstimate* estimate) {
  try {
    const std::vector<cv::Point3d> face(object.begin(), object.end());
    std::vector<cv::Point2d> projected;
    cv::projectPoints(face, pose.rotation, pose.translation, geometry.intrinsics.K,
                      geometry.intrinsics.D, projected);
    const std::vector<cv::Point3d> axis{{0.0, 0.0, 0.0}, {0.0, 0.0, -kNormalAxisLengthM}};
    std::vector<cv::Point2d> axis_projected;
    cv::projectPoints(axis, pose.rotation, pose.translation, geometry.intrinsics.K,
                      geometry.intrinsics.D, axis_projected);
    if (projected.size() != object.size() || axis_projected.size() != axis.size())
      return;
    bool finite = true;
    for (std::size_t i = 0; i < object.size(); ++i) {
      finite = finite && std::isfinite(projected[i].x) && std::isfinite(projected[i].y);
      estimate->reprojected[i] = projected[i];
    }
    finite = finite && std::isfinite(axis_projected[0].x) && std::isfinite(axis_projected[0].y) &&
             std::isfinite(axis_projected[1].x) && std::isfinite(axis_projected[1].y);
    if (!finite)
      return;
    estimate->normal_start = axis_projected[0];
    estimate->normal_end = axis_projected[1];
    estimate->has_overlay = true;
  } catch (const cv::Exception&) {
    estimate->has_overlay = false;
  }
}

int text_height(const std::string& text, double scale, int thickness) {
  if (text.empty())
    return 0;
  int baseline = 0;
  const cv::Size size =
      cv::getTextSize(text, cv::FONT_HERSHEY_SIMPLEX, scale, thickness, &baseline);
  return size.height + baseline;
}

int draw_label(cv::Mat& image, const std::string& text, int x, int top, const cv::Scalar& color,
               double scale, int thickness) {
  if (text.empty() || image.empty() || image.type() != CV_8UC3)
    return 0;
  int baseline = 0;
  const cv::Size size =
      cv::getTextSize(text, cv::FONT_HERSHEY_SIMPLEX, scale, thickness, &baseline);
  const int height = size.height + baseline;
  const int max_x = std::max(0, image.cols - size.width - 2);
  const int max_top = std::max(0, image.rows - height - 2);
  x = std::min(std::max(x, 2), max_x);
  top = std::min(std::max(top, 2), max_top);
  const cv::Point origin(x, top + size.height);
  cv::putText(image, text, origin, cv::FONT_HERSHEY_SIMPLEX, scale, kOutline, thickness + 2,
              cv::LINE_AA);
  cv::putText(image, text, origin, cv::FONT_HERSHEY_SIMPLEX, scale, color, thickness, cv::LINE_AA);
  return height;
}

}  // namespace

std::vector<ArmorPoseEstimate> estimate_armor_poses(const cv::Mat& image,
                                                    const std::vector<RawDetection>& detections,
                                                    const FrameGeometry& geometry,
                                                    const CameraOptions& options) {
  std::vector<ArmorPoseEstimate> estimates;
  estimates.reserve(detections.size());
  for (const auto& detection : detections) {
    ArmorPoseEstimate estimate;
    if (!options.pnp_enabled) {
      estimate.label = "PnP off";
    } else if (!known_identity(detection)) {
      estimate.label = "PnP: unknown identity";
    } else if (geometry.status != Status::OK) {
      estimate.label = std::string("PnP: ") + radar::ProjectionStatusName(geometry.status);
    } else if (!extract_light_bar_corners(image, detection, &estimate.corners)) {
      estimate.label = "PnP: light bars not found";
    } else {
      estimate.has_corners = true;
      const double half_width = options.pnp_armor_width_m * 0.5;
      const double half_height = options.pnp_armor_height_m * 0.5;
      const std::array<cv::Point3d, 4> object{{{-half_width, -half_height, 0.0},
                                               {half_width, -half_height, 0.0},
                                               {half_width, half_height, 0.0},
                                               {-half_width, half_height, 0.0}}};
      radar::PnpOptions pnp;
      pnp.max_rms_px = options.pnp_max_rms_px;
      pnp.expected_normal_up = options.pnp_expected_normal_up;
      pnp.normal_up_tolerance = options.pnp_normal_up_tolerance;
      const auto& target_from_camera = geometry.target_from_camera;
      pnp.up_in_camera =
          cv::Vec3d(target_from_camera(2, 0), target_from_camera(2, 1), target_from_camera(2, 2));
      estimate.pose = radar::EstimatePlanarPnp(object, estimate.corners, geometry.intrinsics, pnp);
      estimate.status = estimate.pose.status;
      if (estimate.status == radar::PnpStatus::OK) {
        estimate.posed = true;
        estimate.label = cv::format("PnP OK x=%.2f y=%.2f z=%.2f m rms=%.2f px",
                                    estimate.pose.translation[0], estimate.pose.translation[1],
                                    estimate.pose.translation[2], estimate.pose.rms_px);
        build_reprojection_overlay(object, estimate.pose, geometry, &estimate);
      } else if (estimate.status == radar::PnpStatus::HIGH_RESIDUAL) {
        estimate.label = cv::format("PnP high residual rms=%.2f px", estimate.pose.rms_px);
      } else {
        estimate.label = std::string("PnP ") + pnp_status_name(estimate.status);
        if (estimate.status == radar::PnpStatus::AMBIGUOUS) {
          estimate.label += cv::format(" | candidate XYZ=%.2f %.2f %.2f m RMS=%.2f px",
                                       estimate.pose.translation[0], estimate.pose.translation[1],
                                       estimate.pose.translation[2], estimate.pose.rms_px);
        }
        // 保留失败状态，仅显示无安装先验的探索候选，便于排查像素端点和双解。
        // 候选不计作有效定位，也不进入融合。
        if (estimate.status == radar::PnpStatus::NO_PHYSICAL_SOLUTION) {
          auto unconstrained = pnp;
          unconstrained.up_in_camera.reset();
          const auto candidate = radar::EstimatePlanarPnp(object, estimate.corners,
                                                          geometry.intrinsics, unconstrained);
          if (candidate.status == radar::PnpStatus::OK ||
              candidate.status == radar::PnpStatus::AMBIGUOUS) {
            estimate.label +=
                cv::format(" | candidate Z=%.2f m (prior rejected)", candidate.translation[2]);
          }
        }
      }
    }
    estimates.push_back(std::move(estimate));
  }
  return estimates;
}

cv::Mat draw_detection_view(const cv::Mat& frame, const std::vector<radar::Detection>& cars,
                            const std::vector<RawDetection>& detections,
                            const std::vector<ArmorPoseEstimate>& poses) {
  if (frame.empty() || frame.type() != CV_8UC3)
    return frame.clone();
  cv::Mat view = frame.clone();
  const cv::Rect bounds(0, 0, view.cols, view.rows);
  const double scale = std::clamp(std::min(view.cols, view.rows) / 2000.0, 0.4, 0.75);
  const int font_thickness = scale >= 0.7 ? 2 : 1;
  const int line_step = text_height("Ag", scale, font_thickness) + 3;
  const double pose_scale = scale * 0.85;

  for (const auto& car : cars) {
    if (car.cls != "car")
      continue;
    const cv::Rect box = car.xywh & bounds;
    if (box.width <= 0 || box.height <= 0)
      continue;
    cv::rectangle(view, box, kCarColor, 2);
    const std::string label = cv::format("car %.0f%%", car.conf * 100.0f);
    const int top = box.y - line_step >= 2 ? box.y - line_step : box.y + box.height + 2;
    draw_label(view, label, box.x, top, kCarColor, scale, font_thickness);
  }

  for (std::size_t i = 0; i < detections.size(); ++i) {
    const auto& detection = detections[i];
    const cv::Rect box = detection.box & bounds;
    if (box.width <= 0 || box.height <= 0)
      continue;
    const cv::Scalar color = team_color(detection.team);
    cv::rectangle(view, box, color, 2);
    const ArmorPoseEstimate* pose = i < poses.size() ? &poses[i] : nullptr;
    if (pose && pose->has_corners) {
      for (const auto& corner : pose->corners) {
        const cv::Point point(cvRound(corner.x), cvRound(corner.y));
        if (bounds.contains(point))
          cv::circle(view, point, 2, color, cv::FILLED, cv::LINE_AA);
      }
    }
    if (pose && pose->has_overlay) {
      const cv::Scalar overlay = pose->posed ? kPoseColor : color;
      for (std::size_t k = 0; k < pose->reprojected.size(); ++k) {
        const auto& a = pose->reprojected[k];
        const auto& b = pose->reprojected[(k + 1) % pose->reprojected.size()];
        cv::line(view, {cvRound(a.x), cvRound(a.y)}, {cvRound(b.x), cvRound(b.y)}, overlay, 1,
                 cv::LINE_AA);
      }
      cv::arrowedLine(view, {cvRound(pose->normal_start.x), cvRound(pose->normal_start.y)},
                      {cvRound(pose->normal_end.x), cvRound(pose->normal_end.y)}, overlay, 2,
                      cv::LINE_AA, 0, 0.25);
    }
    const std::string identity =
        cv::format("%s %.0f%%", detection.class_name.c_str(), detection.confidence * 100.0f);
    int identity_top = box.y - line_step;
    const bool identity_above = identity_top >= 2;
    if (!identity_above)
      identity_top = box.y + box.height + 2;
    draw_label(view, identity, box.x, identity_top, color, scale, font_thickness);
    if (pose) {
      int pose_top;
      if (identity_above) {
        pose_top = box.y + box.height + 2;
        if (pose_top + line_step > view.rows)
          pose_top = identity_top - line_step;
      } else {
        pose_top = identity_top + line_step;
      }
      draw_label(view, pose->label, box.x, pose_top, pose->posed ? kPoseColor : kPoseFailureColor,
                 pose_scale, font_thickness);
    }
  }
  return view;
}

}  // namespace camera
