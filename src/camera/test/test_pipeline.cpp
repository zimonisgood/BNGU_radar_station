#include <gtest/gtest.h>

#include <limits>

#include "radar/geo/calibration.hpp"
#include "radar/pipeline/roi_packer.hpp"

namespace {
class TestDetector : public radar::Detector {
 public:
  bool Init(const std::string&, const std::vector<std::string>&,
            const radar::DetectionConfig&, std::string*) override { return true; }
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
  const std::vector<radar::Detection> cars = {
      {"car", 0, {12, 20, 40, 40}, 0.9f}, {"car", 0, {70, 30, 20, 20}, 0.7f}};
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
