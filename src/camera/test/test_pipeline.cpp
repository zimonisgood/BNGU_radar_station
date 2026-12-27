#include <gtest/gtest.h>

#include <cstdio>
#include <fstream>
#include <limits>

#include "radar/config/config.hpp"
#include "radar/geo/calibration.hpp"
#include "radar/pipeline/roi_packer.hpp"

namespace {
class TestDetector : public radar::Detector {
 public:
  bool Init(const std::string&, const std::vector<std::string>&, const radar::DetectionConfig&,
            std::string*) override {
    return true;
  }
  std::string BackendName() const override { return "mock"; }
  std::vector<radar::Detection> Predict(const cv::Mat&) override {
    return {{"B1", 0, {2, 2, 5, 6}, 0.8f}, {"R2", 1, {3, 3, 5, 6}, 0.2f}};
  }
};

TEST(CameraPipeline, OversizedAndPaddedCropsKeepOriginalCoordinates) {
  const cv::Mat frame = cv::Mat::zeros(100, 160, CV_8UC3);
  radar::AppConfig config;
  config.canvas_size = {32, 32};
  config.canvas_padding = 2;
  TestDetector detector;
  const std::vector<radar::Detection> cars = {{"car", 0, {12, 20, 40, 40}, 0.9f},
                                              {"car", 0, {70, 30, 20, 20}, 0.7f}};
  const auto robots = radar::DetectArmor(frame, cars, detector, config);
  ASSERT_EQ(robots.size(), 2u);
  EXPECT_EQ(robots[0].armor.xywh, cv::Rect(14, 22, 5, 6));
  EXPECT_EQ(robots[1].armor.xywh, cv::Rect(70, 30, 5, 6));
  EXPECT_EQ(robots[1].armor.cls, "B1");
  config.multi_car_recognition = false;
  EXPECT_EQ(radar::DetectArmor(frame, cars, detector, config).size(), 1u);
}

TEST(CameraPipeline, RejectsInvalidNetworkOutput) {
  const float row[] = {4, 4, 6, 6, 1, std::numeric_limits<float>::quiet_NaN()};
  for (int fields : {5, 6}) {
    EXPECT_TRUE(radar::NmsYoloV5(row, 1, fields, 0.1, 0.5, 4, {"car"}, {}, {10, 10}).empty());
  }
}

TEST(CameraPipeline, HomographyNeverClampsOffMapPointsToFieldBoundary) {
  const cv::Mat mask = cv::Mat::zeros(10, 20, CV_8UC3);
  radar::Calibration calibration{cv::Mat::eye(3, 3, CV_64F), {}};
  EXPECT_TRUE(radar::MapCameraPoint({0, 0}, calibration, mask).valid);
  EXPECT_FALSE(radar::MapCameraPoint({-0.1f, 2}, calibration, mask).valid);
  EXPECT_FALSE(radar::MapCameraPoint({20, 2}, calibration, mask).valid);
  calibration.M_ground.at<double>(2, 2) = 0;
  EXPECT_FALSE(radar::MapCameraPoint({3, 5}, calibration, mask).valid);
}
}  // namespace

namespace {
bool parse_config(const std::string& yaml, radar::AppConfig& config) {
  const auto path = cv::tempfile(".yaml");
  std::ofstream(path) << yaml;
  const auto ok = radar::LoadConfig(path, config);
  std::remove(path.c_str());
  return ok;
}

TEST(CameraConfig, MissingSectionsRetainExistingSettings) {
  radar::AppConfig config;
  config.car.max_det = 77;
  ASSERT_TRUE(parse_config("bench: {measure_frames: 12}", config));
  EXPECT_EQ(config.bench_measure, 12);
  EXPECT_EQ(config.car.max_det, 77);
  EXPECT_EQ(config.camera_mode, "test");
}

TEST(CameraConfig, DetectorDefaultsAndOverrides) {
  radar::AppConfig config;
  ASSERT_TRUE(
      parse_config("global: {state: null, camera_mode: [bad], show_ui: false}\n"
                   "detection: {car: {img_size: 320}, armor: {}, canvas_size: [512, 256]}",
                   config));
  EXPECT_EQ(config.state, "B");
  EXPECT_EQ(config.camera_mode, "test");
  EXPECT_FALSE(config.show_ui);
  EXPECT_EQ(config.car.img_size, 320);
  EXPECT_EQ(config.car.max_det, 14);
  EXPECT_FLOAT_EQ(config.car.conf_thres, 0.1f);
  EXPECT_EQ(config.armor.max_det, 10);
  EXPECT_FLOAT_EQ(config.armor.iou_thres, 0.2f);
  EXPECT_EQ(config.canvas_size, cv::Size(512, 256));
}

TEST(CameraConfig, InvalidNumberAndBooleanStillFail) {
  radar::AppConfig config;
  EXPECT_FALSE(parse_config("camera_params: {gain: invalid}", config));
  EXPECT_FALSE(parse_config("global: {show_ui: null}", config));
}
}  // namespace
