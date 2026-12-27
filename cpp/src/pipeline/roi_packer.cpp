#include "radar/pipeline/roi_packer.hpp"

#include <algorithm>
#include <stdexcept>

namespace radar {
std::pair<std::vector<cv::Mat>, std::vector<std::vector<PackedRoi>>> PackRoisToCanvas(
    const std::vector<cv::Mat>& rois, cv::Size size, int padding) {
  if (padding < 0 || padding > (std::min(size.width, size.height) - 1) / 2 || size.width <= 0 ||
      size.height <= 0) {
    throw std::invalid_argument("invalid ROI canvas size or padding");
  }
  std::vector<cv::Mat> canvases;
  std::vector<std::vector<PackedRoi>> placements;
  int x = 0, y = 0, row_height = 0;
  cv::Mat canvas;
  for (int i = 0; i < static_cast<int>(rois.size()); ++i) {
    const auto& roi = rois[i];
    if (roi.empty())
      continue;
    const int width = roi.cols + 2 * padding;
    const int height = roi.rows + 2 * padding;
    if (width > size.width || height > size.height) {
      // 近处车辆可能大于画布。单独推理，检测器负责缩放和坐标还原。
      canvases.push_back(roi);
      placements.push_back({{i, 0, 0, roi.cols, roi.rows}});
      canvas.release();
      continue;
    }
    if (x + width > size.width) {
      x = 0;
      y += row_height;
      row_height = 0;
    }
    if (canvas.empty() || y + height > size.height) {
      canvas = cv::Mat::zeros(size, CV_8UC3);
      canvases.push_back(canvas);
      placements.emplace_back();
      x = y = row_height = 0;
    }
    roi.copyTo(canvas(cv::Rect(x + padding, y + padding, roi.cols, roi.rows)));
    placements.back().push_back({i, x + padding, y + padding, roi.cols, roi.rows, x, y});
    x += width;
    row_height = std::max(row_height, height);
  }
  return {std::move(canvases), std::move(placements)};
}

std::vector<RobotDetection> DetectArmor(const cv::Mat& frame, const std::vector<Detection>& cars,
                                        Detector& detector, const AppConfig& config) {
  const cv::Rect bounds({}, frame.size());
  std::vector<Detection> selected;
  for (auto car : cars) {
    car.xywh &= bounds;
    if (car.cls == "car" && car.xywh.width > 1 && car.xywh.height > 1)
      selected.push_back(car);
  }
  std::stable_sort(selected.begin(), selected.end(),
                   [](const auto& a, const auto& b) { return a.conf > b.conf; });
  if (!config.multi_car_recognition && selected.size() > 1)
    selected.resize(1);

  std::vector<cv::Mat> crops;
  for (const auto& car : selected)
    crops.push_back(frame(car.xywh));
  auto [canvases, placements] = PackRoisToCanvas(crops, config.canvas_size, config.canvas_padding);
  std::vector<RobotDetection> robots;
  for (std::size_t i = 0; i < canvases.size(); ++i) {
    const auto armor = detector.Predict(canvases[i]);
    for (const auto& area : placements[i]) {
      const cv::Rect roi(area.rx, area.ry, area.rw, area.rh);
      const Detection* best = nullptr;
      for (const auto& candidate : armor) {
        const auto& box = candidate.xywh;
        const cv::Point center(box.x + box.width / 2, box.y + box.height / 2);
        if (roi.contains(center) && (!best || candidate.conf > best->conf))
          best = &candidate;
      }
      if (!best)
        continue;
      const auto& car = selected[area.roi_idx].xywh;
      auto detection = *best;
      detection.xywh = (detection.xywh & roi) + (car.tl() - roi.tl());
      if (!detection.xywh.empty())
        robots.push_back({car, detection});
    }
  }
  return robots;
}
}  // namespace radar
