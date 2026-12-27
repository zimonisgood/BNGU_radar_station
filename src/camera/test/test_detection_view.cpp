#include <gtest/gtest.h>

#include <cmath>
#include <string>
#include <vector>

#include <opencv2/imgproc.hpp>

#include "detection_view.hpp"

namespace camera {
namespace {

const cv::Rect kArmorBox{94, 75, 13, 11};

CameraOptions armor_options() {
  CameraOptions options;
  options.pnp_enabled = true;
  options.pnp_armor_width_m = 0.12;
  options.pnp_armor_height_m = 0.10;
  options.pnp_expected_normal_up = 0.0;
  return options;
}

FrameGeometry armor_geometry() {
  FrameGeometry geometry;
  geometry.status = Status::OK;
  geometry.intrinsics.width = 200;
  geometry.intrinsics.height = 160;
  geometry.intrinsics.K = cv::Matx33d(250.0, 0.0, 100.0, 0.0, 250.0, 80.0, 0.0, 0.0, 1.0);
  // 相机水平前视：光轴 +Z 对应场地 +Y，场地 +Z（向上）为相机 -Y。
  geometry.target_from_camera = cv::Matx44d(1, 0, 0, 0, 0, 0, 1, 0, 0, -1, 0, 0, 0, 0, 0, 1);
  return geometry;
}

cv::Mat render_armor(const std::string& class_name) {
  cv::Mat image = cv::Mat::zeros(160, 200, CV_8UC3);
  const bool red = class_name[0] == 'R';
  const cv::Scalar bar = red ? cv::Scalar(0, 40, 255) : cv::Scalar(255, 40, 0);
  for (int y = 75; y <= 85; ++y) {
    image.at<cv::Vec3b>(y, 94) = cv::Vec3b(bar[0], bar[1], bar[2]);
    image.at<cv::Vec3b>(y, 106) = cv::Vec3b(bar[0], bar[1], bar[2]);
  }
  return image;
}

RawDetection armor_detection(const std::string& class_name) {
  RawDetection detection;
  detection.class_name = class_name;
  detection.team = class_name.substr(0, 1);
  detection.robot_id = class_name.size() == 2 ? class_name[1] - '0' : 0;
  detection.confidence = 0.9f;
  detection.box = kArmorBox;
  detection.ground_box = kArmorBox;
  detection.identity_unknown = detection.robot_id == 0;
  return detection;
}

TEST(ArmorPose, RecoversSyntheticRedAndBlueArmor) {
  for (const std::string cls : {"R3", "B4"}) {
    const cv::Mat image = render_armor(cls);
    const auto estimates =
        estimate_armor_poses(image, {armor_detection(cls)}, armor_geometry(), armor_options());
    ASSERT_EQ(estimates.size(), 1u);
    const auto& estimate = estimates.front();
    EXPECT_TRUE(estimate.has_corners);
    EXPECT_EQ(estimate.status, radar::PnpStatus::OK) << estimate.label;
    ASSERT_TRUE(estimate.posed);
    EXPECT_NEAR(estimate.pose.translation[0], 0.0, 1e-3);
    EXPECT_NEAR(estimate.pose.translation[1], 0.0, 1e-3);
    EXPECT_NEAR(estimate.pose.translation[2], 2.5, 1e-3);
    EXPECT_LT(estimate.pose.rms_px, 0.1);
    EXPECT_TRUE(estimate.has_overlay);
    EXPECT_NE(estimate.label.find("PnP OK"), std::string::npos);
    EXPECT_NE(estimate.label.find("z=2.50"), std::string::npos);
  }
}

TEST(ArmorPose, ReportsMissingPreconditionsWithoutSolving) {
  const cv::Mat image = render_armor("R3");
  auto geometry = armor_geometry();
  geometry.status = Status::NO_TF;
  auto estimates = estimate_armor_poses(image, {armor_detection("R3")}, geometry, armor_options());
  ASSERT_EQ(estimates.size(), 1u);
  EXPECT_FALSE(estimates.front().posed);
  EXPECT_FALSE(estimates.front().has_corners);
  EXPECT_NE(estimates.front().label.find("NO_TF"), std::string::npos);

  estimates =
      estimate_armor_poses(image, {armor_detection("R9")}, armor_geometry(), armor_options());
  EXPECT_NE(estimates.front().label.find("unknown identity"), std::string::npos);

  auto options = armor_options();
  options.pnp_enabled = false;
  estimates = estimate_armor_poses(image, {armor_detection("R3")}, armor_geometry(), options);
  EXPECT_EQ(estimates.front().label, "PnP off");

  const cv::Mat blank = cv::Mat::zeros(160, 200, CV_8UC3);
  estimates =
      estimate_armor_poses(blank, {armor_detection("R3")}, armor_geometry(), armor_options());
  EXPECT_NE(estimates.front().label.find("light bars not found"), std::string::npos);
}

TEST(DetectionView, DrawsBoxesIdentityAndPoseWithoutModifyingSource) {
  const cv::Mat image = render_armor("R3");
  const cv::Mat original = image.clone();
  const auto detections = std::vector<RawDetection>{armor_detection("R3")};
  const std::vector<radar::Detection> cars{{"car", 0, {60, 50, 90, 70}, 0.87f}};
  const auto poses = estimate_armor_poses(image, detections, armor_geometry(), armor_options());
  const cv::Mat view = draw_detection_view(image, cars, detections, {});
  ASSERT_EQ(view.size(), image.size());
  EXPECT_EQ(cv::norm(image, original, cv::NORM_INF), 0.0);
  EXPECT_GT(cv::norm(view, original, cv::NORM_INF), 0.0);

  const cv::Vec3b green(0, 220, 0);
  EXPECT_EQ(view.at<cv::Vec3b>(50, 100), green);
  const cv::Vec3b red(0, 0, 255);
  EXPECT_EQ(view.at<cv::Vec3b>(80, 94), red);
  int text_pixels = 0;
  for (int y = 0; y < view.rows; ++y) {
    for (int x = 0; x < view.cols; ++x) {
      if (view.at<cv::Vec3b>(y, x) != original.at<cv::Vec3b>(y, x) &&
          view.at<cv::Vec3b>(y, x) != green && view.at<cv::Vec3b>(y, x) != red) {
        ++text_pixels;
      }
    }
  }
  EXPECT_GT(text_pixels, 50);

  const cv::Mat posed = draw_detection_view(image, cars, detections, poses);
  EXPECT_GT(cv::norm(posed, view, cv::NORM_INF), 0.0);
}

TEST(DetectionView, HandlesEmptyAndClippedInputs) {
  const cv::Mat image = cv::Mat::zeros(60, 80, CV_8UC3);
  RawDetection outside = armor_detection("R3");
  outside.box = {-20, -20, 10, 10};
  const std::vector<RawDetection> detections{outside};
  const std::vector<radar::Detection> cars{{"car", 0, {-50, -50, 10, 10}, 0.5f}};
  const auto poses = estimate_armor_poses(image, detections, armor_geometry(), armor_options());
  const cv::Mat view = draw_detection_view(image, cars, detections, poses);
  EXPECT_EQ(view.size(), image.size());
  EXPECT_EQ(cv::norm(view, image, cv::NORM_INF), 0.0);
  EXPECT_EQ(draw_detection_view(image, {}, {}, {}).size(), image.size());
}

TEST(CameraOptions, RejectsInvalidPnpParameters) {
  CameraOptions options;
  EXPECT_NO_THROW(options.validate());
  options.pnp_armor_width_m = 0.0;
  EXPECT_THROW(options.validate(), std::invalid_argument);
  options = CameraOptions();
  options.detection_image_jpeg_quality = 0;
  EXPECT_THROW(options.validate(), std::invalid_argument);
  options = CameraOptions();
  options.pnp_expected_normal_up = 1.5;
  EXPECT_THROW(options.validate(), std::invalid_argument);
}

}  // namespace
}  // namespace camera

TEST(ArmorPoseRegression, IgnoresDisconnectedRedBodyPixelAboveArmor) {
  auto image = camera::render_armor("R3");
  image.at<cv::Vec3b>(73, 94) = {0, 0, 255};
  const auto result = camera::estimate_armor_poses(
      image, {camera::armor_detection("R3")}, camera::armor_geometry(), camera::armor_options());
  ASSERT_EQ(result.size(), 1u);
  EXPECT_TRUE(result[0].has_corners);
  EXPECT_EQ(result[0].status, radar::PnpStatus::OK);
  EXPECT_DOUBLE_EQ(result[0].corners[0].y, 75);
}
