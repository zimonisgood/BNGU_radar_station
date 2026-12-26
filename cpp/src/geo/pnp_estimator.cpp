#include "radar/geo/pnp_estimator.hpp"

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include <opencv2/calib3d.hpp>

namespace radar
{
namespace
{

template<typename Point>
bool Convex(const std::array<Point, 4>& points, double minimum_edge)
{
  double sign = 0.0;
  for (std::size_t i = 0; i < points.size(); ++i) {
    const auto a = points[(i + 1) % 4] - points[i];
    const auto b = points[(i + 2) % 4] - points[(i + 1) % 4];
    const auto cross = a.x * b.y - a.y * b.x;
    if (!std::isfinite(cross) || cv::norm(a) < minimum_edge || std::abs(cross) < 1e-12 ||
        (i > 0 && sign * cross <= 0.0)) {
      return false;
    }
    sign = cross;
  }
  return sign > 0.0;
}

}  // namespace

PnpResult EstimatePlanarPnp(const std::array<cv::Point3d, 4>& object,
                           const std::array<cv::Point2d, 4>& pixels,
                           const CameraIntrinsics& intrinsics,
                           const PnpOptions& options)
{
  PnpResult result;
  std::string calibration_error;
  const double normal_length = options.outward_normal ? cv::norm(*options.outward_normal) : 1.0;
  const double up_length = options.up_in_camera ? cv::norm(*options.up_in_camera) : 1.0;
  if (!ValidateCameraInfo(intrinsics, intrinsics.width, intrinsics.height, &calibration_error) ||
      !Convex(object, 1e-5) || !Convex(pixels, 3.0) ||
      !std::isfinite(options.max_rms_px) || options.max_rms_px <= 0 ||
      !std::isfinite(options.ambiguity_margin_px) || options.ambiguity_margin_px < 0 ||
      !std::isfinite(options.normal_gate_rad) || options.normal_gate_rad <= 0 ||
      !std::isfinite(normal_length) || normal_length <= 0.0 ||
      !std::isfinite(up_length) || up_length <= 0.0 ||
      !std::isfinite(options.expected_normal_up) || std::abs(options.expected_normal_up) > 1.0 ||
      !std::isfinite(options.normal_up_tolerance) || options.normal_up_tolerance <= 0.0) {
    return result;
  }
  for (std::size_t i = 0; i < object.size(); ++i) {
    if (object[i].z != 0.0 || pixels[i].x < 0.0 || pixels[i].x >= intrinsics.width ||
        pixels[i].y < 0.0 || pixels[i].y >= intrinsics.height) {
      return result;
    }
  }

  const std::vector<cv::Point3d> object_vec(object.begin(), object.end());
  const std::vector<cv::Point2d> pixels_vec(pixels.begin(), pixels.end());
  std::vector<cv::Mat> rotations, translations;
  std::vector<PnpResult> candidates;
  try {
    cv::solvePnPGeneric(object_vec, pixels_vec, intrinsics.K, intrinsics.D, rotations, translations,
                        false, cv::SOLVEPNP_IPPE);
    for (std::size_t i = 0; i < rotations.size(); ++i) {
      const cv::Vec3d rotation(rotations[i]);
      const cv::Vec3d translation(translations[i]);
      cv::Matx33d matrix;
      cv::Rodrigues(rotation, matrix);
      const cv::Vec3d outward(-matrix(0, 2), -matrix(1, 2), -matrix(2, 2));
      if (outward.dot(-translation) <= 0 ||
          (options.outward_normal &&
           outward.dot(*options.outward_normal / normal_length) < std::cos(options.normal_gate_rad))) {
        continue;
      }
      if (options.up_in_camera &&
          std::abs(outward.dot(*options.up_in_camera / up_length) -
                   options.expected_normal_up) > options.normal_up_tolerance) {
        continue;
      }
      bool in_front = true;
      for (const auto& point : object) {
        const cv::Vec3d camera = matrix * cv::Vec3d(point.x, point.y, point.z) + translation;
        in_front = in_front && std::isfinite(camera[2]) && camera[2] > 0.0;
      }
      if (!in_front) {
        continue;
      }

      std::vector<cv::Point2d> projected;
      cv::projectPoints(object_vec, rotation, translation, intrinsics.K, intrinsics.D, projected);
      double squared_error = 0.0;
      for (std::size_t j = 0; j < pixels.size(); ++j) {
        const auto delta = projected[j] - pixels[j];
        squared_error += delta.dot(delta);
      }
      const double rms = std::sqrt(squared_error / pixels.size());
      if (std::isfinite(rms)) {
        candidates.push_back({PnpStatus::OK, rotation, translation, rms});
      }
    }
  } catch (const cv::Exception&) {
    result.status = PnpStatus::NO_PHYSICAL_SOLUTION;
    return result;
  }
  if (candidates.empty()) {
    result.status = PnpStatus::NO_PHYSICAL_SOLUTION;
    return result;
  }
  std::sort(candidates.begin(), candidates.end(), [](const auto& a, const auto& b) {
    return a.rms_px < b.rms_px;
  });
  result = candidates.front();
  if (result.rms_px > options.max_rms_px) {
    result.status = PnpStatus::HIGH_RESIDUAL;
  } else if (candidates.size() > 1 &&
             candidates[1].rms_px - result.rms_px < options.ambiguity_margin_px) {
    cv::Matx33d best, other;
    cv::Rodrigues(result.rotation, best);
    cv::Rodrigues(candidates[1].rotation, other);
    if (cv::norm(best - other) > 0.1 || cv::norm(result.translation - candidates[1].translation) > 0.05) {
      result.status = PnpStatus::AMBIGUOUS;
    }
  }
  return result;
}

}  // namespace radar
