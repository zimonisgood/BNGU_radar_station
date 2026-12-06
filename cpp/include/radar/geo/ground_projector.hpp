#pragma once
#include <string>

#include <opencv2/core.hpp>

namespace radar {

// Camera intrinsics copied from sensor_msgs/CameraInfo.
struct CameraIntrinsics {
  int width = 0;
  int height = 0;
  cv::Matx33d K = cv::Matx33d::eye();
  cv::Mat D;  // 1xN CV_64F; empty means no distortion
  std::string distortion_model;
  std::string frame_id;
};

// Ground plane z = height in the target (field) frame.  The normal is +Z.
struct GroundPlane {
  double height = 0.0;
  double min_range_m = 0.5;
  double max_range_m = 80.0;
};

// Normalized image ROI; all values in [0, 1].
struct PixelRoi {
  double x_min = 0.0;
  double y_min = 0.0;
  double x_max = 1.0;
  double y_max = 1.0;
  bool Contains(const cv::Point2d& pixel, const cv::Size& image_size) const;
};

enum class ProjectionStatus {
  OK = 0,
  NO_CAMERA_INFO,
  NO_CALIBRATION,
  CAMERA_INFO_INVALID,
  UNSUPPORTED_DISTORTION,
  NO_TF,
  TF_FRAME_MISMATCH,
  UNKNOWN_IDENTITY,
  OUT_OF_IMAGE,
  OUT_OF_ROI,
  BEHIND_CAMERA,
  RAY_PARALLEL,
  RAY_UPWARD,
  OUT_OF_RANGE,
  NUMERICAL_ERROR,
};

const char* ProjectionStatusName(ProjectionStatus status);

struct ProjectionResult {
  bool ok = false;
  ProjectionStatus status = ProjectionStatus::NO_CAMERA_INFO;
  cv::Point3d point;          // target-frame ground point (m), valid when ok
  double range_m = 0.0;       // camera-to-point distance
  cv::Vec3d ray_camera;       // normalized ray in camera optical frame
  std::string detail;
};

// Validate CameraInfo dimensions, intrinsics and distortion coefficients
// against the received image size.  Returns false and fills *error otherwise.
bool ValidateCameraInfo(const CameraIntrinsics& intrinsics, int image_width,
                        int image_height, std::string* error);

// Undistort one pixel to a normalized ray in the camera optical frame
// (+X right, +Y down, +Z forward).  OpenCV calib3d is used, so plumb_bob and
// rational_polynomial are supported; fisheye/equidistant is rejected.
bool UndistortPixel(const CameraIntrinsics& intrinsics, const cv::Point2d& pixel,
                    cv::Vec3d* ray, std::string* error);

// Intersect the undistorted ray with the known ground plane.
// T_target_from_camera is the 4x4 rigid transform from the camera optical
// frame to the target frame at the image capture time.
ProjectionResult ProjectGroundPoint(const CameraIntrinsics& intrinsics,
                                    const cv::Point2d& pixel,
                                    const cv::Matx44d& T_target_from_camera,
                                    const GroundPlane& plane,
                                    const PixelRoi& roi = PixelRoi{});

}  // namespace radar
