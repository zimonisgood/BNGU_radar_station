#include "radar/geo/ground_projector.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

#include <opencv2/calib3d.hpp>

namespace radar {
namespace {

bool Finite(double value) {
  return std::isfinite(value);
}

bool FiniteRay(const cv::Vec3d& ray) {
  return Finite(ray[0]) && Finite(ray[1]) && Finite(ray[2]);
}

ProjectionResult Fail(ProjectionStatus status, const std::string& detail) {
  ProjectionResult result;
  result.status = status;
  result.detail = detail;
  return result;
}

}  // namespace

const char* ProjectionStatusName(ProjectionStatus status) {
  switch (status) {
    case ProjectionStatus::OK:
      return "OK";
    case ProjectionStatus::NO_CAMERA_INFO:
      return "NO_CAMERA_INFO";
    case ProjectionStatus::NO_CALIBRATION:
      return "NO_CALIBRATION";
    case ProjectionStatus::CAMERA_INFO_INVALID:
      return "CAMERA_INFO_INVALID";
    case ProjectionStatus::UNSUPPORTED_DISTORTION:
      return "UNSUPPORTED_DISTORTION";
    case ProjectionStatus::NO_TF:
      return "NO_TF";
    case ProjectionStatus::TF_FRAME_MISMATCH:
      return "TF_FRAME_MISMATCH";
    case ProjectionStatus::UNKNOWN_IDENTITY:
      return "UNKNOWN_IDENTITY";
    case ProjectionStatus::OUT_OF_IMAGE:
      return "OUT_OF_IMAGE";
    case ProjectionStatus::OUT_OF_ROI:
      return "OUT_OF_ROI";
    case ProjectionStatus::BEHIND_CAMERA:
      return "BEHIND_CAMERA";
    case ProjectionStatus::RAY_PARALLEL:
      return "RAY_PARALLEL";
    case ProjectionStatus::RAY_UPWARD:
      return "RAY_UPWARD";
    case ProjectionStatus::OUT_OF_RANGE:
      return "OUT_OF_RANGE";
    case ProjectionStatus::NUMERICAL_ERROR:
      return "NUMERICAL_ERROR";
  }
  return "UNKNOWN";
}

bool PixelRoi::Contains(const cv::Point2d& pixel, const cv::Size& image_size) const {
  if (image_size.width <= 0 || image_size.height <= 0)
    return false;
  const double u = pixel.x / static_cast<double>(image_size.width);
  const double v = pixel.y / static_cast<double>(image_size.height);
  return u >= x_min && u <= x_max && v >= y_min && v <= y_max;
}

ProjectionStatus ValidateCameraInfo(const CameraIntrinsics& intrinsics, int image_width,
                                    int image_height, std::string* error) {
  auto fail = [error](const std::string& message,
                      ProjectionStatus status = ProjectionStatus::CAMERA_INFO_INVALID) {
    if (error)
      *error = message;
    return status;
  };
  if (image_width <= 0 || image_height <= 0) {
    return fail("image size is empty");
  }
  if (intrinsics.width <= 0 || intrinsics.height <= 0) {
    return fail("CameraInfo width/height is empty");
  }
  if (intrinsics.width != image_width || intrinsics.height != image_height) {
    return fail("CameraInfo size " + std::to_string(intrinsics.width) + "x" +
                std::to_string(intrinsics.height) + " does not match image " +
                std::to_string(image_width) + "x" + std::to_string(image_height));
  }
  const cv::Matx33d& k = intrinsics.K;
  if (!std::all_of(std::begin(k.val), std::end(k.val), Finite)) {
    return fail("CameraInfo K contains non-finite values");
  }
  if (k(0, 0) <= 1e-6 || k(1, 1) <= 1e-6) {
    return fail("CameraInfo fx/fy must be positive");
  }
  if (k(2, 2) != 1.0 || k(2, 0) != 0.0 || k(2, 1) != 0.0) {
    return fail("CameraInfo K must end in [0,0,1]");
  }
  if (k(0, 2) < 0.0 || k(0, 2) > static_cast<double>(image_width) || k(1, 2) < 0.0 ||
      k(1, 2) > static_cast<double>(image_height)) {
    return fail("CameraInfo principal point is outside the image");
  }
  const std::string& model = intrinsics.distortion_model;
  if (!model.empty() && model != "plumb_bob" && model != "rational_polynomial") {
    return fail("unsupported distortion model: " + model, ProjectionStatus::UNSUPPORTED_DISTORTION);
  }
  if (!intrinsics.D.empty()) {
    if (intrinsics.D.type() != CV_64F || intrinsics.D.total() > 14) {
      return fail("CameraInfo D must be CV_64F with at most 14 coefficients");
    }
    const std::size_t count = intrinsics.D.total();
    if (count != 4 && count != 5 && count != 8 && count != 12 && count != 14) {
      return fail("CameraInfo D must have 4/5/8/12/14 coefficients, got " + std::to_string(count));
    }
    for (std::size_t i = 0; i < count; ++i) {
      if (!Finite(intrinsics.D.at<double>(static_cast<int>(i)))) {
        return fail("CameraInfo D contains non-finite values");
      }
    }
  }
  return ProjectionStatus::OK;
}

bool UndistortPixel(const CameraIntrinsics& intrinsics, const cv::Point2d& pixel, cv::Vec3d* ray,
                    std::string* error) {
  if (!ray) {
    if (error)
      *error = "null ray";
    return false;
  }
  try {
    std::vector<cv::Point2f> source{
        cv::Point2f(static_cast<float>(pixel.x), static_cast<float>(pixel.y))};
    std::vector<cv::Point2f> normalized;
    cv::undistortPoints(source, normalized, intrinsics.K, intrinsics.D);
    if (normalized.size() != 1) {
      if (error)
        *error = "undistortPoints returned no point";
      return false;
    }
    *ray = cv::Vec3d(normalized[0].x, normalized[0].y, 1.0);
    if (!FiniteRay(*ray)) {
      if (error)
        *error = "undistorted ray is non-finite";
      return false;
    }
    return true;
  } catch (const cv::Exception& exception) {
    if (error)
      *error = std::string("undistortPoints: ") + exception.what();
    return false;
  }
}

ProjectionResult ProjectGroundPoint(const CameraIntrinsics& intrinsics, const cv::Point2d& pixel,
                                    const cv::Matx44d& T_target_from_camera,
                                    const GroundPlane& plane, const PixelRoi& roi) {
  if (!Finite(pixel.x) || !Finite(pixel.y)) {
    return Fail(ProjectionStatus::NUMERICAL_ERROR, "pixel is non-finite");
  }
  if (pixel.x < 0.0 || pixel.y < 0.0 || pixel.x >= static_cast<double>(intrinsics.width) ||
      pixel.y >= static_cast<double>(intrinsics.height)) {
    return Fail(ProjectionStatus::OUT_OF_IMAGE, "contact pixel is outside the image");
  }
  if (!roi.Contains(pixel, cv::Size(intrinsics.width, intrinsics.height))) {
    return Fail(ProjectionStatus::OUT_OF_ROI, "contact pixel is outside the configured ground ROI");
  }

  cv::Vec3d ray_camera;
  std::string undistort_error;
  if (!UndistortPixel(intrinsics, pixel, &ray_camera, &undistort_error)) {
    return Fail(ProjectionStatus::CAMERA_INFO_INVALID, undistort_error);
  }

  const cv::Matx33d rotation(
      T_target_from_camera(0, 0), T_target_from_camera(0, 1), T_target_from_camera(0, 2),
      T_target_from_camera(1, 0), T_target_from_camera(1, 1), T_target_from_camera(1, 2),
      T_target_from_camera(2, 0), T_target_from_camera(2, 1), T_target_from_camera(2, 2));
  const cv::Vec3d origin(T_target_from_camera(0, 3), T_target_from_camera(1, 3),
                         T_target_from_camera(2, 3));
  const cv::Vec3d direction = rotation * ray_camera;
  if (!FiniteRay(direction) || !Finite(origin[0]) || !Finite(origin[1]) || !Finite(origin[2])) {
    return Fail(ProjectionStatus::NUMERICAL_ERROR, "TF contains non-finite values");
  }

  if (ray_camera[2] <= 0.0) {
    return Fail(ProjectionStatus::BEHIND_CAMERA, "ray points behind the camera");
  }
  constexpr double kParallelEpsilon = 1e-9;
  if (std::abs(direction[2]) < kParallelEpsilon) {
    return Fail(ProjectionStatus::RAY_PARALLEL, "ray is parallel to the ground plane");
  }
  const double t = (plane.height - origin[2]) / direction[2];
  if (!Finite(t) || t <= 0.0) {
    return Fail(ProjectionStatus::RAY_UPWARD,
                "ground intersection is behind the camera along the ray");
  }
  const double range = t * cv::norm(direction);
  if (!Finite(range) || range < plane.min_range_m || range > plane.max_range_m) {
    return Fail(ProjectionStatus::OUT_OF_RANGE, "ground range " + std::to_string(range) +
                                                    " m outside [" +
                                                    std::to_string(plane.min_range_m) + ", " +
                                                    std::to_string(plane.max_range_m) + "] m");
  }

  ProjectionResult result;
  result.ok = true;
  result.status = ProjectionStatus::OK;
  result.point =
      cv::Point3d(origin[0] + t * direction[0], origin[1] + t * direction[1], plane.height);
  result.range_m = range;
  result.ray_camera = ray_camera;
  if (!Finite(result.point.x) || !Finite(result.point.y) || !Finite(result.point.z)) {
    return Fail(ProjectionStatus::NUMERICAL_ERROR, "projected ground point is non-finite");
  }
  return result;
}

}  // namespace radar
