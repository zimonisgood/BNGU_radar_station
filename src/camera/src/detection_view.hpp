#pragma once

#include <array>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "camera_options.hpp"
#include "frame_processing.hpp"
#include "radar/geo/pnp_estimator.hpp"
#include "radar/infer/detector.hpp"

namespace camera {

// PnP 只用于标注画面的调试叠加，不参与检测或定位输出。
struct ArmorPoseEstimate {
  bool has_corners = false;  // 已从图像提取灯条端点
  bool posed = false;        // PnP 通过门限
  radar::PnpStatus status = radar::PnpStatus::INVALID_GEOMETRY;
  radar::PnpResult pose;
  std::array<cv::Point2d, 4> corners{};
  bool has_overlay = false;  // 可重投影装甲四边形和法向
  std::array<cv::Point2d, 4> reprojected{};
  cv::Point2d normal_start{};
  cv::Point2d normal_end{};
  std::string label;
};

// 对每个检测提取装甲灯条端点并求解平面 PnP。失败原因写入 label。
std::vector<ArmorPoseEstimate> estimate_armor_poses(const cv::Mat& image,
                                                    const std::vector<RawDetection>& detections,
                                                    const FrameGeometry& geometry,
                                                    const CameraOptions& options);

// 在帧副本上画车体框、装甲框与车号、PnP 结果；不修改输入帧。
cv::Mat draw_detection_view(const cv::Mat& frame, const std::vector<radar::Detection>& cars,
                            const std::vector<RawDetection>& detections,
                            const std::vector<ArmorPoseEstimate>& poses);

}  // namespace camera
