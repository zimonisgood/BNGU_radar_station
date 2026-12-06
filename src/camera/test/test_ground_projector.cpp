#include <algorithm>
#include <cmath>
#include <iostream>
#include <random>
#include <string>
#include <vector>

#include <gtest/gtest.h>
#include <opencv2/calib3d.hpp>

#include "radar/geo/ground_projector.hpp"

namespace {

using radar::CameraIntrinsics;
using radar::GroundPlane;
using radar::PixelRoi;
using radar::ProjectGroundPoint;
using radar::ProjectionStatus;
using radar::ValidateCameraInfo;

cv::Matx33d RotationColumns(const cv::Vec3d& x, const cv::Vec3d& y,
                            const cv::Vec3d& z) {
  cv::Matx33d r;
  for (int i = 0; i < 3; ++i) {
    r(i, 0) = x[i];
    r(i, 1) = y[i];
    r(i, 2) = z[i];
  }
  return r;
}

cv::Vec3d Normalize(const cv::Vec3d& v) { return v / cv::norm(v); }

// Build T_field_from_camera for a camera at `position` looking at `target`.
cv::Matx44d LookAt(const cv::Vec3d& position, const cv::Vec3d& target) {
  const cv::Vec3d forward = Normalize(target - position);
  const cv::Vec3d up(0.0, 0.0, 1.0);
  const cv::Vec3d right = Normalize(forward.cross(up));
  const cv::Vec3d down = forward.cross(right);
  const cv::Matx33d rotation = RotationColumns(right, down, forward);
  cv::Matx44d transform = cv::Matx44d::eye();
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) transform(i, j) = rotation(i, j);
    transform(i, 3) = position[i];
  }
  return transform;
}

cv::Matx44d RigidInverse(const cv::Matx44d& transform) {
  cv::Matx44d inverse = cv::Matx44d::eye();
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) inverse(i, j) = transform(j, i);
  }
  const cv::Vec3d translation(transform(0, 3), transform(1, 3), transform(2, 3));
  const cv::Vec3d rotated(
    transform(0, 0) * translation[0] + transform(1, 0) * translation[1] +
      transform(2, 0) * translation[2],
    transform(0, 1) * translation[0] + transform(1, 1) * translation[1] +
      transform(2, 1) * translation[2],
    transform(0, 2) * translation[0] + transform(1, 2) * translation[1] +
      transform(2, 2) * translation[2]);
  inverse(0, 3) = -rotated[0];
  inverse(1, 3) = -rotated[1];
  inverse(2, 3) = -rotated[2];
  return inverse;
}

CameraIntrinsics MakeIntrinsics(double k1 = 0.0, double k2 = 0.0,
                                double p1 = 0.0, double p2 = 0.0,
                                double k3 = 0.0) {
  CameraIntrinsics info;
  info.width = 1280;
  info.height = 800;
  info.K = cv::Matx33d(1200.0, 0.0, 640.0, 0.0, 1180.0, 400.0, 0.0, 0.0, 1.0);
  info.distortion_model = "plumb_bob";
  info.frame_id = "camera_optical_frame";
  if (k1 != 0.0 || k2 != 0.0 || p1 != 0.0 || p2 != 0.0 || k3 != 0.0) {
    info.D = cv::Mat(1, 5, CV_64F);
    info.D.at<double>(0) = k1;
    info.D.at<double>(1) = k2;
    info.D.at<double>(2) = p1;
    info.D.at<double>(3) = p2;
    info.D.at<double>(4) = k3;
  }
  return info;
}

std::vector<cv::Point2d> ProjectFieldPoints(const CameraIntrinsics& info,
                                            const cv::Matx44d& T_field_from_camera,
                                            const std::vector<cv::Point3d>& points) {
  const cv::Matx44d T_camera_from_field = RigidInverse(T_field_from_camera);
  cv::Matx33d rotation;
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) rotation(i, j) = T_camera_from_field(i, j);
  }
  cv::Vec3d rvec;
  cv::Rodrigues(rotation, rvec);
  const cv::Vec3d tvec(T_camera_from_field(0, 3), T_camera_from_field(1, 3),
                       T_camera_from_field(2, 3));
  std::vector<cv::Point2d> pixels;
  cv::projectPoints(points, rvec, tvec, info.K, info.D, pixels);
  return pixels;
}

struct RoundTripStats {
  int total = 0;
  int used = 0;
  double max_error_m = 0.0;
};

RoundTripStats RoundTrip(const CameraIntrinsics& info,
                         const cv::Matx44d& T_field_from_camera,
                         const std::vector<cv::Point3d>& points) {
  const auto pixels = ProjectFieldPoints(info, T_field_from_camera, points);
  RoundTripStats stats;
  stats.total = static_cast<int>(points.size());
  const GroundPlane plane{0.0, 0.5, 80.0};
  for (std::size_t i = 0; i < points.size(); ++i) {
    const cv::Point2d& pixel = pixels[i];
    if (!std::isfinite(pixel.x) || !std::isfinite(pixel.y)) continue;
    if (pixel.x < 0.0 || pixel.y < 0.0 || pixel.x >= info.width ||
        pixel.y >= info.height)
    {
      continue;
    }
    const auto result =
      ProjectGroundPoint(info, pixel, T_field_from_camera, plane);
    if (!result.ok) continue;
    ++stats.used;
    const double error = cv::norm(cv::Vec3d(result.point.x - points[i].x,
                                            result.point.y - points[i].y,
                                            result.point.z - points[i].z));
    stats.max_error_m = std::max(stats.max_error_m, error);
  }
  return stats;
}

std::vector<cv::Point3d> GroundGrid() {
  std::vector<cv::Point3d> points;
  for (double x = -12.0; x <= 12.0; x += 2.0) {
    for (double y = -2.0; y <= 10.0; y += 2.0) {
      points.emplace_back(x, y, 0.0);
    }
  }
  return points;
}

}  // namespace

TEST(GroundProjector, ValidatesCameraInfo) {
  const CameraIntrinsics info = MakeIntrinsics();
  std::string error;
  EXPECT_TRUE(ValidateCameraInfo(info, 1280, 800, &error)) << error;

  EXPECT_FALSE(ValidateCameraInfo(info, 1920, 1080, &error));
  EXPECT_NE(error.find("does not match"), std::string::npos) << error;

  CameraIntrinsics bad_fx = info;
  bad_fx.K(0, 0) = 0.0;
  EXPECT_FALSE(ValidateCameraInfo(bad_fx, 1280, 800, &error));

  CameraIntrinsics bad_model = info;
  bad_model.distortion_model = "equidistant";
  EXPECT_FALSE(ValidateCameraInfo(bad_model, 1280, 800, &error));
  EXPECT_NE(error.find("unsupported distortion"), std::string::npos) << error;

  CameraIntrinsics bad_d = info;
  bad_d.D = cv::Mat::zeros(1, 3, CV_64F);
  EXPECT_FALSE(ValidateCameraInfo(bad_d, 1280, 800, &error));

  CameraIntrinsics non_finite = info;
  non_finite.K(1, 1) = std::nan("");
  EXPECT_FALSE(ValidateCameraInfo(non_finite, 1280, 800, &error));
}

TEST(GroundProjector, NoiseFreeRoundTripNoDistortion) {
  const CameraIntrinsics info = MakeIntrinsics();
  const cv::Matx44d T_field_from_camera =
    LookAt(cv::Vec3d(0.0, -8.0, 1.7), cv::Vec3d(0.0, 0.0, 0.3));
  const RoundTripStats stats =
    RoundTrip(info, T_field_from_camera, GroundGrid());
  EXPECT_GT(stats.used, 30);
  EXPECT_LT(stats.max_error_m, 0.02) << "max error " << stats.max_error_m << " m";
  EXPECT_LT(stats.max_error_m, 1e-4) << "noise-free fixture should be exact";
  std::cout << "no-distortion round trip: " << stats.used << "/" << stats.total
            << " points, max error " << stats.max_error_m << " m\n";
}

TEST(GroundProjector, NoiseFreeRoundTripDistorted) {
  const CameraIntrinsics info = MakeIntrinsics(-0.18, 0.06, 0.001, -0.0008, 0.0);
  const cv::Matx44d T_field_from_camera =
    LookAt(cv::Vec3d(0.6, -8.0, 1.9), cv::Vec3d(0.0, 0.0, 0.3));
  const RoundTripStats stats =
    RoundTrip(info, T_field_from_camera, GroundGrid());
  EXPECT_GT(stats.used, 30);
  EXPECT_LT(stats.max_error_m, 0.02) << "max error " << stats.max_error_m << " m";
  EXPECT_LT(stats.max_error_m, 1e-4) << "noise-free fixture should be exact";
  std::cout << "distorted round trip: " << stats.used << "/" << stats.total
            << " points, max error " << stats.max_error_m << " m\n";
}

TEST(GroundProjector, RejectsParallelRay) {
  const CameraIntrinsics info = MakeIntrinsics();
  cv::Matx44d T = cv::Matx44d::eye();
  T(0, 3) = 0.0;
  T(1, 3) = 0.0;
  T(2, 3) = 1.0;
  // Optical +Z maps to field +X: the center ray is parallel to the ground.
  T(0, 0) = 0.0; T(0, 1) = 0.0; T(0, 2) = 1.0;
  T(1, 0) = 0.0; T(1, 1) = 1.0; T(1, 2) = 0.0;
  T(2, 0) = -1.0; T(2, 1) = 0.0; T(2, 2) = 0.0;
  const GroundPlane plane{0.0, 0.1, 80.0};
  const auto result = ProjectGroundPoint(
    info, cv::Point2d(info.K(0, 2), info.K(1, 2)), T, plane);
  EXPECT_FALSE(result.ok);
  EXPECT_EQ(result.status, ProjectionStatus::RAY_PARALLEL);
}

TEST(GroundProjector, RejectsUpwardRay) {
  const CameraIntrinsics info = MakeIntrinsics();
  // Camera at 1 m, optical +Z = field +Z: the ground is behind the ray.
  cv::Matx44d T = cv::Matx44d::eye();
  T(2, 3) = 1.0;
  const GroundPlane plane{0.0, 0.1, 80.0};
  const auto result = ProjectGroundPoint(
    info, cv::Point2d(info.K(0, 2), info.K(1, 2)), T, plane);
  EXPECT_FALSE(result.ok);
  EXPECT_EQ(result.status, ProjectionStatus::RAY_UPWARD);
}

TEST(GroundProjector, RejectsOutOfImageAndRoi) {
  const CameraIntrinsics info = MakeIntrinsics();
  const cv::Matx44d T =
    LookAt(cv::Vec3d(0.0, -8.0, 1.7), cv::Vec3d(0.0, 0.0, 0.3));
  const GroundPlane plane{0.0, 0.1, 80.0};

  auto result = ProjectGroundPoint(info, cv::Point2d(-1.0, 10.0), T, plane);
  EXPECT_FALSE(result.ok);
  EXPECT_EQ(result.status, ProjectionStatus::OUT_OF_IMAGE);

  PixelRoi roi;
  roi.x_min = 0.0;
  roi.x_max = 0.25;
  roi.y_min = 0.0;
  roi.y_max = 0.25;
  result = ProjectGroundPoint(
    info, cv::Point2d(info.K(0, 2), info.K(1, 2)), T, plane, roi);
  EXPECT_FALSE(result.ok);
  EXPECT_EQ(result.status, ProjectionStatus::OUT_OF_ROI);
}

TEST(GroundProjector, RejectsOutOfRange) {
  const CameraIntrinsics info = MakeIntrinsics();
  cv::Matx44d T = cv::Matx44d::eye();
  T(2, 3) = 1.0;
  // Optical +Z = field -Z, optical +X = field +X, optical +Y = field -Y.
  T(0, 0) = 1.0; T(0, 1) = 0.0; T(0, 2) = 0.0;
  T(1, 0) = 0.0; T(1, 1) = -1.0; T(1, 2) = 0.0;
  T(2, 0) = 0.0; T(2, 1) = 0.0; T(2, 2) = -1.0;
  GroundPlane plane{0.0, 0.1, 0.5};
  const auto result = ProjectGroundPoint(
    info, cv::Point2d(info.K(0, 2), info.K(1, 2)), T, plane);
  EXPECT_FALSE(result.ok);
  EXPECT_EQ(result.status, ProjectionStatus::OUT_OF_RANGE);
}

TEST(GroundProjector, CentralRayHitsKnownPoint) {
  const CameraIntrinsics info = MakeIntrinsics();
  cv::Matx44d T = cv::Matx44d::eye();
  T(2, 3) = 2.0;
  T(0, 0) = 1.0; T(0, 1) = 0.0; T(0, 2) = 0.0;
  T(1, 0) = 0.0; T(1, 1) = -1.0; T(1, 2) = 0.0;
  T(2, 0) = 0.0; T(2, 1) = 0.0; T(2, 2) = -1.0;
  const GroundPlane plane{0.0, 0.1, 80.0};
  const auto result = ProjectGroundPoint(
    info, cv::Point2d(info.K(0, 2), info.K(1, 2)), T, plane);
  ASSERT_TRUE(result.ok) << result.detail;
  EXPECT_NEAR(result.point.x, 0.0, 1e-9);
  EXPECT_NEAR(result.point.y, 0.0, 1e-9);
  EXPECT_NEAR(result.point.z, 0.0, 1e-12);
  EXPECT_NEAR(result.range_m, 2.0, 1e-9);
}
