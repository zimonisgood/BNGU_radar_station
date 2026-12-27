#include <gtest/gtest.h>

#include <opencv2/imgproc.hpp>

#include "frame_processing.hpp"

namespace camera {
namespace {

sensor_msgs::msg::CameraInfo::SharedPtr camera_info(int seconds) {
  auto info = std::make_shared<sensor_msgs::msg::CameraInfo>();
  info->header.stamp.sec = seconds;
  info->header.frame_id = "lens";
  info->width = 100;
  info->height = 80;
  info->k = {100, 0, 50, 0, 100, 40, 0, 0, 1};
  info->d = {0, 0, 0, 0, 0};
  return info;
}

TEST(CameraOptions, RejectsInvalidGeometryAndIncompatibleMode) {
  CameraOptions options;
  EXPECT_NO_THROW(options.validate());
  options.input_only = true;
  EXPECT_THROW(options.validate(), std::invalid_argument);
  options.camera_mode = "ros_image";
  EXPECT_NO_THROW(options.validate());
  options.ground_roi.x_max = 0;
  EXPECT_THROW(options.validate(), std::invalid_argument);
  options.ground_roi.x_max = 1;
  options.ground_max_range_m = options.ground_min_range_m;
  EXPECT_THROW(options.validate(), std::invalid_argument);
}

TEST(CameraInfo, PrefersExactStampAndAllowsOnlyStaticFallback) {
  auto match = camera_info(2);
  const auto stamp = match->header.stamp;
  auto stale = camera_info(1);
  auto fixed = camera_info(0);
  const cv::Size size{100, 80};
  EXPECT_EQ(check_camera_info({stale}, stamp, "lens", size, false).status, Status::NO_CAMERA_INFO);
  auto result = check_camera_info({match, fixed, stale}, stamp, "lens", size, true);
  EXPECT_EQ(result.status, Status::OK);
  EXPECT_EQ(result.info_stamp, stamp);
  EXPECT_TRUE(result.intrinsics.D.empty());
  result = check_camera_info({fixed, stale}, stamp, "lens", size, false);
  EXPECT_EQ(result.status, Status::OK);
  EXPECT_EQ(result.info_stamp, Stamp{});
  EXPECT_EQ(result.intrinsics.D.total(), 5u);
}

TEST(CameraInfo, PreservesSpecificFailureStatusesBeforeRectification) {
  auto info = camera_info(4);
  const auto check = [&] {
    return check_camera_info({info}, info->header.stamp, "different", {100, 80}, true);
  };
  EXPECT_EQ(check().status, Status::TF_FRAME_MISMATCH);
  info->distortion_model = "equidistant";
  EXPECT_EQ(check().status, Status::UNSUPPORTED_DISTORTION);
  info->width = 90;
  EXPECT_EQ(check().status, Status::CAMERA_INFO_INVALID);
  info->width = 0;
  EXPECT_EQ(check().status, Status::NO_CAMERA_INFO);
}

TEST(Detection, KeepsArmorAndCarBoxesDistinctAndFallbackOptIn) {
  cv::Mat bgr = cv::Mat::zeros(80, 100, CV_8UC3);
  cv::rectangle(bgr, {10, 10, 30, 30}, cv::Scalar(0, 0, 255), cv::FILLED);
  CameraOptions options;
  EXPECT_TRUE(postprocess(bgr, {}, options).empty());
  options.color_target_fallback = true;
  auto colors = postprocess(bgr, {}, options);
  ASSERT_EQ(colors.size(), 1u);
  EXPECT_EQ(colors[0].class_name, "target_red");
  EXPECT_FALSE(colors[0].identity_unknown);
  EXPECT_EQ(colors[0].robot_id, 0);
  options.color_target_max_detections = 0;
  EXPECT_TRUE(postprocess(bgr, {}, options).empty());
  options.color_target_max_detections = 8;
  radar::RobotDetection robot{{10, 10, 30, 30}, {"R7", 0, {16, 20, 10, 8}, 0.8f}};
  auto raw = postprocess(bgr, {robot}, options);
  ASSERT_EQ(raw.size(), 1u);
  EXPECT_EQ(raw.front().box, robot.armor.xywh);
  EXPECT_EQ(raw.front().ground_box, robot.car);
  EXPECT_EQ(raw.front().team, "R");
  EXPECT_EQ(raw.front().robot_id, 7);
  robot.armor.cls = "R8";
  raw = postprocess(bgr, {robot}, options);
  ASSERT_EQ(raw.size(), 1u);
  EXPECT_TRUE(raw[0].identity_unknown);
}

TEST(Projection, UsesGroundBoxAndPropagatesMissingTransform) {
  auto info = camera_info(0);
  auto geometry = check_camera_info({info}, Stamp{}, "lens", {100, 80}, false);
  geometry.target_from_camera(1, 1) = -1;
  geometry.target_from_camera(2, 2) = -1;
  geometry.target_from_camera(2, 3) = 2;
  RawDetection raw;
  raw.ground_box = {40, 20, 20, 20};
  const auto result = project_ground(raw, geometry, {});
  ASSERT_TRUE(result.ok);
  EXPECT_DOUBLE_EQ(result.point.x, 0);
  EXPECT_DOUBLE_EQ(result.point.y, 0);
  geometry.status = Status::NO_TF;
  EXPECT_EQ(project_ground(raw, geometry, {}).status, Status::NO_TF);
}

TEST(Projection, HardwareUsesArmorAndTeamSpecificMapAxes) {
  radar::AppConfig config;
  config.map_size = {100, 80};
  RawDetection raw;
  raw.box = {10, 10, 20, 20};
  EXPECT_EQ(project_homography(raw, {100, 80}, config, {}, {}).status, Status::NO_CALIBRATION);
  radar::Calibration calib{cv::Mat::eye(3, 3, CV_64F), {}};
  config.state = "B";
  auto result = project_homography(raw, {100, 80}, config, calib, {});
  ASSERT_TRUE(result.ok);
  EXPECT_DOUBLE_EQ(result.point.x, 0.4);
  EXPECT_DOUBLE_EQ(result.point.y, 0.2);
  config.state = "R";
  result = project_homography(raw, {100, 80}, config, calib, {});
  ASSERT_TRUE(result.ok);
  EXPECT_DOUBLE_EQ(result.point.x, 0.6);
  EXPECT_DOUBLE_EQ(result.point.y, 0.6);
}

TEST(FrameOutput, BestTargetSkipsInvalidPositionsAndKeepsFirstTie) {
  Stamp stamp;
  stamp.sec = 8;
  FrameOutput output(stamp, "lens", "field");
  RawDetection raw;
  raw.confidence = 1;
  output.add(raw, {});
  EXPECT_FALSE(output.best.valid);
  EXPECT_EQ(output.last_status, Status::NO_CAMERA_INFO);
  EXPECT_EQ(output.best.status, "NONE");
  radar::ProjectionResult result;
  result.ok = true;
  result.status = Status::OK;
  result.point = {1, 2, 0};
  raw.confidence = 0.5f;
  raw.robot_id = 3;
  output.add(raw, result);
  raw.robot_id = 4;
  output.add(raw, result);
  EXPECT_EQ(output.best.track_id, 3u);
  raw.confidence = 0.8f;
  output.add(raw, result);
  EXPECT_EQ(output.best.track_id, 4u);
  EXPECT_EQ(output.best.header.stamp, stamp);
  EXPECT_EQ(output.best.header.frame_id, "field");
  EXPECT_EQ(output.localized, 3u);
  EXPECT_EQ(output.last_status, Status::OK);
  ASSERT_EQ(output.array.detections.size(), 4u);
  EXPECT_EQ(output.array.detections.back().header.frame_id, "lens");
}

}  // namespace
}  // namespace camera
