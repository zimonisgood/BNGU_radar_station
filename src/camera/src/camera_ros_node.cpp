// 相机 YOLO 检测 / 场地坐标 ROS 2 节点
//
// 复用 cpp/ 下的 radar_core:
//   FrameSource + car/armor YOLO + 可选 M_ground 标定
//
// 输出:
//   /camera/detections  radar_interfaces/msg/CameraDetectionArray
//   /target/camera      radar_interfaces/msg/TargetPosition
//   /camera/diagnostics diagnostic_msgs/msg/DiagnosticStatus
//
// ROS 图像模式 (camera_mode=ros_image):
//   - 订阅 /camera/image_raw 与 /camera/camera_info，使用 CameraInfo 的 K/D
//     去畸变检测框的地面接触点，并按成像时刻 TF 与场地平面求交。
//   - 最新帧单槽缓冲，处理频率默认 5 Hz；成像戳原样写入输出。
//   - 无 CameraInfo / 错帧 / 射线平行或朝上 / 超 ROI 时只发布 2D 检测，
//     不伪造三维位置。
//
// 非 ROS 模式 (test/image/video/hik):
//   - 保留原有 FrameSource + M_ground 单应性路径，供硬件回归使用。

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <builtin_interfaces/msg/time.hpp>
#include <cv_bridge/cv_bridge.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <radar_interfaces/msg/camera_detection_array.hpp>
#include <radar_interfaces/msg/target_position.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "radar/camera/frame_source.hpp"
#include "radar/config/config.hpp"
#include "radar/geo/calibration.hpp"
#include "radar/geo/ground_projector.hpp"
#include "radar/infer/detector.hpp"
#include "radar/pipeline/roi_packer.hpp"

namespace {

struct ParsedClass {
  std::string team;
  int robot_id = 0;
};

ParsedClass parse_robot_class(const std::string & name) {
  if (name.size() != 2 || (name[0] != 'R' && name[0] != 'B') ||
      name[1] < '1' || name[1] > '7') {
    return {};
  }
  return {name.substr(0, 1), name[1] - '0'};
}

double stamp_seconds(const builtin_interfaces::msg::Time & stamp) {
  return static_cast<double>(stamp.sec) + static_cast<double>(stamp.nanosec) * 1e-9;
}

bool stamp_less(const builtin_interfaces::msg::Time & a,
                const builtin_interfaces::msg::Time & b) {
  if (a.sec != b.sec) return a.sec < b.sec;
  return a.nanosec < b.nanosec;
}

cv::Matx44d transform_to_matrix(const geometry_msgs::msg::TransformStamped & msg) {
  tf2::Quaternion quaternion(
    msg.transform.rotation.x, msg.transform.rotation.y,
    msg.transform.rotation.z, msg.transform.rotation.w);
  quaternion.normalize();
  const tf2::Matrix3x3 rotation(quaternion);
  cv::Matx44d matrix = cv::Matx44d::eye();
  for (int row = 0; row < 3; ++row) {
    const tf2::Vector3 values = rotation.getRow(row);
    matrix(row, 0) = values.getX();
    matrix(row, 1) = values.getY();
    matrix(row, 2) = values.getZ();
  }
  matrix(0, 3) = msg.transform.translation.x;
  matrix(1, 3) = msg.transform.translation.y;
  matrix(2, 3) = msg.transform.translation.z;
  return matrix;
}

}  // namespace

class CameraRosNode : public rclcpp::Node
{
public:
  CameraRosNode()
  : Node("camera_ros_node"),
    tf_buffer_(std::make_shared<tf2_ros::Buffer>(this->get_clock())),
    tf_listener_(std::make_shared<tf2_ros::TransformListener>(*tf_buffer_))
  {
    config_file_ = this->declare_parameter<std::string>(
      "config_file", "cpp/configs/config.yaml");
    project_root_ = this->declare_parameter<std::string>(
      "project_root", "");
    camera_mode_ = this->declare_parameter<std::string>(
      "camera_mode", "");
    infer_backend_ = this->declare_parameter<std::string>(
      "infer_backend", "");
    process_rate_ = this->declare_parameter<double>(
      "process_rate", 5.0);
    detections_topic_ = this->declare_parameter<std::string>(
      "detections_topic", "/camera/detections");
    target_topic_ = this->declare_parameter<std::string>(
      "target_topic", "/target/camera");
    target_frame_ = this->declare_parameter<std::string>(
      "target_frame", "");
    if (target_frame_.empty()) {
      target_frame_ = camera_mode_ == "ros_image" ? "field" : "camera_map";
    }
    diagnostics_topic_ = this->declare_parameter<std::string>(
      "diagnostics_topic", "/camera/diagnostics");
    diagnostics_rate_ = this->declare_parameter<double>(
      "diagnostics_rate", 1.0);

    camera_info_topic_ = this->declare_parameter<std::string>(
      "camera_info_topic", "/camera/camera_info");
    camera_frame_ = this->declare_parameter<std::string>(
      "camera_frame", "");
    ground_plane_z_ = this->declare_parameter<double>("ground_plane_z", 0.0);
    ground_min_range_m_ = this->declare_parameter<double>(
      "ground_min_range_m", 0.5);
    ground_max_range_m_ = this->declare_parameter<double>(
      "ground_max_range_m", 80.0);
    ground_contact_offset_ratio_ = this->declare_parameter<double>(
      "ground_contact_offset_ratio", 0.0);
    const std::vector<double> ground_roi_values =
      this->declare_parameter<std::vector<double>>(
        "ground_roi", {0.0, 0.0, 1.0, 1.0});
    tf_timeout_ms_ = this->declare_parameter<int>("tf_timeout_ms", 50);
    image_is_undistorted_ = this->declare_parameter<bool>(
      "image_is_undistorted", false);
    color_target_fallback_ = this->declare_parameter<bool>(
      "color_target_fallback", false);
    color_target_min_area_px_ = this->declare_parameter<int>(
      "color_target_min_area_px", 300);
    color_target_min_saturation_ = this->declare_parameter<int>(
      "color_target_min_saturation", 120);
    color_target_min_value_ = this->declare_parameter<int>(
      "color_target_min_value", 50);
    color_target_max_detections_ = this->declare_parameter<int>(
      "color_target_max_detections", 8);

    if (color_target_max_detections_ < 0 || !std::isfinite(ground_plane_z_) ||
        !std::isfinite(ground_contact_offset_ratio_) || !std::isfinite(ground_max_range_m_) ||
        !(ground_min_range_m_ >= 0 && ground_min_range_m_ < ground_max_range_m_)) {
      throw std::invalid_argument("invalid color target count or ground geometry");
    }
    if (ground_roi_values.size() != 4 ||
        !std::all_of(ground_roi_values.begin(), ground_roi_values.end(),
          [](double value) { return std::isfinite(value); })) {
      throw std::invalid_argument("ground_roi must have four values [x_min,y_min,x_max,y_max]");
    }
    ground_roi_.x_min = ground_roi_values[0];
    ground_roi_.y_min = ground_roi_values[1];
    ground_roi_.x_max = ground_roi_values[2];
    ground_roi_.y_max = ground_roi_values[3];
    if (ground_roi_.x_min < 0.0 || ground_roi_.x_max > 1.0 ||
        ground_roi_.y_min < 0.0 || ground_roi_.y_max > 1.0 ||
        ground_roi_.x_min >= ground_roi_.x_max ||
        ground_roi_.y_min >= ground_roi_.y_max)
    {
      throw std::invalid_argument("ground_roi must be a valid normalized rectangle");
    }

    input_only_ = this->declare_parameter<bool>("input_only", false);
    image_topic_ = this->declare_parameter<std::string>(
      "image_topic", "/camera/image_raw");
    if (input_only_ && camera_mode_ != "ros_image") {
      throw std::invalid_argument("input_only requires camera_mode=ros_image");
    }

    if (camera_mode_ == "ros_image") {
      image_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
        image_topic_, rclcpp::QoS(rclcpp::KeepLast(1)).best_effort(),
        std::bind(&CameraRosNode::receive_image, this, std::placeholders::_1));
      camera_info_sub_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
        camera_info_topic_, rclcpp::QoS(rclcpp::KeepLast(1)).best_effort(),
        std::bind(&CameraRosNode::receive_camera_info, this, std::placeholders::_1));
      if (input_only_) {
        RCLCPP_INFO(
          get_logger(), "ROS image input check: %s / %s",
          image_topic_.c_str(), camera_info_topic_.c_str());
        return;
      }
    }

    if (!radar::LoadConfig(config_file_, cfg_, &error_)) {
      throw std::runtime_error(
        "加载相机配置失败: " + config_file_ + " (" + error_ + ")");
    }
    if (!project_root_.empty()) {
      cfg_.project_root = project_root_;
    }
    if (!camera_mode_.empty()) {
      cfg_.camera_mode = camera_mode_;
    }
    if (!infer_backend_.empty()) {
      cfg_.infer_backend = infer_backend_;
    }
    cfg_.show_ui = false;

    car_names_ = radar::LoadClassNames(cfg_.Resolve(cfg_.car_names_yaml));
    armor_names_ = radar::LoadClassNames(cfg_.Resolve(cfg_.armor_names_yaml));
    car_det_ = radar::CreateDetector(cfg_.infer_backend, &backend_, &error_);
    armor_det_ = radar::CreateDetector(cfg_.infer_backend, &backend_, &error_);
    if (car_names_.empty() || armor_names_.empty()) {
      throw std::runtime_error("车辆或装甲板类别表为空");
    }
    if (!car_det_ || !armor_det_) {
      throw std::runtime_error("创建检测器失败: " + error_);
    }

    const bool use_trt = (backend_ == "tensorrt");
    if (!car_det_->Init(
          cfg_.Resolve(use_trt ? cfg_.car_engine : cfg_.car_onnx),
          car_names_, cfg_.car, &error_) ||
      !armor_det_->Init(
          cfg_.Resolve(use_trt ? cfg_.armor_engine : cfg_.armor_onnx),
          armor_names_, cfg_.armor, &error_))
    {
      throw std::runtime_error("初始化检测器失败: " + error_);
    }

    if (camera_mode_ != "ros_image") {
      source_ = radar::CreateFrameSource(cfg_, &error_);
      if (!source_) {
        throw std::runtime_error("创建相机源失败: " + error_);
      }
      const bool is_red = (cfg_.state == "R");
      if (!radar::LoadCalibrationAuto(
            cfg_.Resolve(is_red ? cfg_.calib_red_yaml : cfg_.calib_blue_yaml),
            cfg_.Resolve(is_red ? cfg_.calib_red : cfg_.calib_blue),
            calib_, &error_))
      {
        RCLCPP_WARN(
          this->get_logger(), "标定加载失败，将只发布 2D 检测: %s",
          error_.c_str());
      }
      mask_ = cv::imread(cfg_.Resolve(cfg_.map_mask));
    }

    const auto qos = rclcpp::QoS(10);
    detections_pub_ = this->create_publisher<radar_interfaces::msg::CameraDetectionArray>(
      detections_topic_, qos);
    target_pub_ = this->create_publisher<radar_interfaces::msg::TargetPosition>(
      target_topic_, qos);
    diagnostics_pub_ = this->create_publisher<diagnostic_msgs::msg::DiagnosticStatus>(
      diagnostics_topic_, qos);

    const double rate = std::max(process_rate_, 0.1);
    if (camera_mode_ == "ros_image") {
      process_timer_ = this->create_wall_timer(
        std::chrono::duration<double>(1.0 / rate),
        std::bind(&CameraRosNode::process_latest_image, this));
    } else if (source_) {
      process_timer_ = this->create_wall_timer(
        std::chrono::duration<double>(1.0 / rate),
        std::bind(&CameraRosNode::process, this));
    }

    const double diagnostic_rate = std::max(diagnostics_rate_, 0.1);
    diagnostics_timer_ = this->create_wall_timer(
      std::chrono::duration<double>(1.0 / diagnostic_rate),
      std::bind(&CameraRosNode::publish_diagnostics, this));

    RCLCPP_INFO(
      this->get_logger(),
      "camera_ros_node: backend=%s source=%s camera_mode=%s dbg_ui=%s",
      backend_.c_str(), source_ ? source_->Name().c_str() : "ros_image", cfg_.camera_mode.c_str(),
      cfg_.show_ui ? "true" : "false");
    RCLCPP_INFO(
      this->get_logger(),
      "publish: detections=%s target=%s frame=%s rate=%.1fHz",
      detections_topic_.c_str(), target_topic_.c_str(),
      target_frame_.c_str(), rate);
    if (camera_mode_ == "ros_image") {
      RCLCPP_INFO(
        this->get_logger(),
        "ros_image: image=%s camera_info=%s camera_frame=%s ground_z=%.3f roi=[%.2f,%.2f,%.2f,%.2f]",
        image_topic_.c_str(), camera_info_topic_.c_str(),
        camera_frame_.empty() ? "<header>" : camera_frame_.c_str(),
        ground_plane_z_, ground_roi_.x_min, ground_roi_.y_min,
        ground_roi_.x_max, ground_roi_.y_max);
    }
  }

private:
  bool map_pixel_to_field(const radar::MapPoint & mp, double & x_m, double & y_m) const
  {
    if (!mp.valid || mp.y >= cfg_.map_size.width || mp.x >= cfg_.map_size.height) {
      return false;
    }
    // 历史单应性地图约定：map 图像 1 px = 1 cm。
    // state B: serial=(map.y, map.x)
    // state R: serial=(map_w - map.y, map_h - map.x)
    double sx = 0.0;
    double sy = 0.0;
    if (cfg_.state == "R") {
      sx = static_cast<double>(cfg_.map_size.width - mp.y);
      sy = static_cast<double>(cfg_.map_size.height - mp.x);
    } else {
      sx = static_cast<double>(mp.y);
      sy = static_cast<double>(mp.x);
    }
    x_m = sx / 100.0;
    y_m = sy / 100.0;
    return true;
  }

  // ---- 非 ROS 相机源路径（原硬件/图片/视频模式）----

  void process()
  {
    cv::Mat frame;
    if (!source_ || !source_->GetLatest(frame) || frame.empty()) {
      return;
    }

    ++processed_frames_;
    process_frame(frame, this->now(), camera_frame_.empty() ? "camera" : camera_frame_);
  }

  // ---- ROS 图像路径 ----

  void receive_camera_info(const sensor_msgs::msg::CameraInfo::ConstSharedPtr & msg)
  {
    reset_on_clock_jump();
    camera_info_.push_back(msg);
    if (camera_info_.size() > 64) camera_info_.pop_front();
    ++camera_info_frames_;
  }

  // 默认互斥回调组串行处理图像、内参与定时器。回放重置时清除上一轮数据。
  void reset_on_clock_jump()
  {
    const auto clock = now().nanoseconds();
    if (clock < last_clock_) {
      latest_image_.reset();
      camera_info_.clear();
      has_last_processed_ = has_camera_info_stamp_ = camera_info_valid_ = false;
    }
    last_clock_ = clock;
  }

  void receive_image(const sensor_msgs::msg::Image::ConstSharedPtr & msg)
  {
    reset_on_clock_jump();
    ++intake_frames_;
    if ((latest_image_ && !stamp_less(latest_image_->header.stamp, msg->header.stamp)) ||
        (has_last_processed_ && !stamp_less(last_processed_stamp_, msg->header.stamp))) {
      ++intake_time_reversal_drops_;
      return;
    }
    if (latest_image_) ++intake_overwritten_;
    latest_image_ = msg;
    max_slot_depth_ = 1;
    if (input_only_) process_latest_image();
  }

  void process_latest_image()
  {
    reset_on_clock_jump();
    if (!latest_image_) return;
    const auto msg = std::move(latest_image_);
    const auto stamp = msg->header.stamp;
    last_processed_stamp_ = stamp;
    has_last_processed_ = true;

    cv_bridge::CvImageConstPtr image;
    try {
      image = cv_bridge::toCvShare(msg, sensor_msgs::image_encodings::BGR8);
    } catch (const cv_bridge::Exception & error) {
      ++conversion_failures_;
      last_detail_ = std::string("cv_bridge: ") + error.what();
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "%s",
        last_detail_.c_str());
      return;
    }
    if (image->image.empty()) {
      ++conversion_failures_;
      last_detail_ = "empty image after conversion";
      return;
    }

    ++processed_frames_;
    if (input_only_) {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
        "ROS Image accepted: %ux%u %s -> bgr8 frame=%s stamp=%d.%09u clock=%.3f",
        msg->width, msg->height, msg->encoding.c_str(), msg->header.frame_id.c_str(),
        msg->header.stamp.sec, msg->header.stamp.nanosec, now().seconds());
      return;
    }
    process_frame(image->image, stamp, msg->header.frame_id.empty() ? camera_frame_ : msg->header.frame_id);
  }

  // ---- 每帧检测与定位 ----

  struct RawDetection {
    std::string class_name;
    std::string team;
    int robot_id = 0;
    float confidence = 0.0f;
    cv::Rect box;         // 发布用的图像框
    cv::Rect ground_box;  // 地面接触点所用的框
    bool identity_unknown = false;  // 类名不是 R#/B#，仍可发布 2D
  };

  std::vector<RawDetection> detect_color_targets(const cv::Mat & bgr)
  {
    std::vector<RawDetection> targets;
    cv::Mat hsv;
    cv::cvtColor(bgr, hsv, cv::COLOR_BGR2HSV);

    const int saturation = std::clamp(color_target_min_saturation_, 0, 255);
    const int value = std::clamp(color_target_min_value_, 0, 255);
    cv::Mat red_low;
    cv::Mat red_high;
    cv::Mat red;
    cv::Mat blue;
    cv::inRange(hsv, cv::Scalar(0, saturation, value), cv::Scalar(10, 255, 255), red_low);
    cv::inRange(hsv, cv::Scalar(170, saturation, value), cv::Scalar(180, 255, 255), red_high);
    cv::bitwise_or(red_low, red_high, red);
    cv::inRange(hsv, cv::Scalar(100, saturation, value), cv::Scalar(130, 255, 255), blue);

    const cv::Mat kernel = cv::getStructuringElement(cv::MORPH_ELLIPSE, cv::Size(5, 5));
    struct Candidate { cv::Rect box; std::string team; double area; };
    std::vector<Candidate> candidates;
    for (int pass = 0; pass < 2; ++pass) {
      cv::Mat mask = (pass == 0) ? red.clone() : blue.clone();
      cv::morphologyEx(mask, mask, cv::MORPH_OPEN, kernel);
      cv::morphologyEx(mask, mask, cv::MORPH_CLOSE, kernel);
      std::vector<std::vector<cv::Point>> contours;
      cv::findContours(mask, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_SIMPLE);
      for (const auto & contour : contours) {
        const double area = cv::contourArea(contour);
        if (area < static_cast<double>(color_target_min_area_px_)) {
          continue;
        }
        const cv::Rect box = cv::boundingRect(contour);
        if (box.width < 3 || box.height < 3) {
          continue;
        }
        candidates.push_back({box, pass == 0 ? "R" : "B", area});
      }
    }
    std::sort(
      candidates.begin(), candidates.end(),
      [](const Candidate & a, const Candidate & b) { return a.area > b.area; });
    if (static_cast<int>(candidates.size()) > color_target_max_detections_) {
      candidates.resize(static_cast<std::size_t>(color_target_max_detections_));
    }
    for (const auto & candidate : candidates) {
      RawDetection detection;
      detection.class_name = candidate.team == "R" ? "target_red" : "target_blue";
      detection.team = candidate.team;
      detection.robot_id = 0;
      const double fill =
        candidate.area / std::max(1.0, static_cast<double>(candidate.box.area()));
      detection.confidence = static_cast<float>(std::min(0.99, 0.5 + 0.49 * fill));
      detection.box = candidate.box;
      detection.ground_box = candidate.box;
      targets.push_back(detection);
    }
    return targets;
  }

  void process_frame(const cv::Mat & frame, const builtin_interfaces::msg::Time & stamp,
                     const std::string & frame_id)
  {
    const bool ros_mode = (camera_mode_ == "ros_image");
    const std::vector<radar::Detection> cars = car_det_->Predict(frame);
    std::vector<RawDetection> detections;

    for (const auto & robot : radar::DetectArmor(frame, cars, *armor_det_, cfg_)) {
      const auto & armor = robot.armor;
      const auto parsed = parse_robot_class(armor.cls);
      // 装甲框用于身份关联，车体框底部用于地面投影。
      detections.push_back({armor.cls, parsed.team, parsed.robot_id, armor.conf,
                            armor.xywh, robot.car, parsed.robot_id == 0});
    }

    if (color_target_fallback_ && detections.empty()) {
      const auto targets = detect_color_targets(frame);
      detections.insert(detections.end(), targets.begin(), targets.end());
    }

    // CameraInfo / TF 每帧只解析一次（仅 ROS 图像模式）。
    radar::CameraIntrinsics intrinsics;
    std::string camera_info_error = "no CameraInfo received";
    bool camera_info_valid = false;
    bool tf_ok = false;
    cv::Matx44d T_target_from_camera = cv::Matx44d::eye();
    std::string tf_error;
    if (ros_mode) {
      sensor_msgs::msg::CameraInfo::ConstSharedPtr info;
      has_camera_info_stamp_ = false;
      for (auto it = camera_info_.rbegin(); it != camera_info_.rend(); ++it) {
        const auto & info_stamp = (*it)->header.stamp;
        if (info_stamp == stamp) {
          info = *it;
          break;
        }
        if (!info && info_stamp.sec == 0 && info_stamp.nanosec == 0) info = *it;
      }
      if (info) {
        intrinsics.width = static_cast<int>(info->width);
        intrinsics.height = static_cast<int>(info->height);
        intrinsics.K = cv::Matx33d(info->k.data());
        intrinsics.D = cv::Mat(info->d, true);
        intrinsics.distortion_model = info->distortion_model;
        intrinsics.frame_id = info->header.frame_id;
        camera_info_error.clear();
        camera_info_valid = radar::ValidateCameraInfo(
          intrinsics, frame.cols, frame.rows, &camera_info_error);
        if (camera_info_valid && image_is_undistorted_) {
          // 整流图只校验原始 D，投影时不再去畸变。
          intrinsics.D.release();
        }
        camera_info_stamp_ = info->header.stamp;
        has_camera_info_stamp_ =
          !(info->header.stamp.sec == 0 && info->header.stamp.nanosec == 0);
      }
      camera_info_status_ = camera_info_valid
        ? "OK"
        : (intrinsics.width == 0 ? "NO_CAMERA_INFO" : "CAMERA_INFO_INVALID");

      const auto & image_frame = frame_id;
      if (camera_info_valid && !intrinsics.frame_id.empty() &&
          !image_frame.empty() && intrinsics.frame_id != image_frame)
      {
        camera_info_valid = false;
        camera_info_status_ = "TF_FRAME_MISMATCH";
        camera_info_error = "CameraInfo frame '" + intrinsics.frame_id +
          "' does not match image frame '" + image_frame + "'";
      }
      camera_info_valid_ = camera_info_valid;

      if (camera_info_valid) {
        if (image_frame.empty()) {
          tf_error = "image frame_id is empty and camera_frame is not configured";
        } else {
          try {
            const rclcpp::Time lookup_stamp(
              stamp, this->get_clock()->get_clock_type());
            const auto transform = tf_buffer_->lookupTransform(
              target_frame_, image_frame, lookup_stamp,
              std::chrono::milliseconds(std::max(tf_timeout_ms_, 0)));
            T_target_from_camera = transform_to_matrix(transform);
            tf_ok = true;
          } catch (const tf2::TransformException & error) {
            tf_error = error.what();
            ++tf_failures_;
          }
        }
      }
    }

    radar::GroundPlane plane;
    plane.height = ground_plane_z_;
    plane.min_range_m = ground_min_range_m_;
    plane.max_range_m = ground_max_range_m_;

    radar_interfaces::msg::CameraDetectionArray array;
    array.header.stamp = stamp;
    array.header.frame_id = frame_id;

    radar_interfaces::msg::TargetPosition best_target;
    best_target.header.stamp = stamp;
    best_target.header.frame_id = target_frame_;
    best_target.source = "camera";
    best_target.valid = false;
    best_target.status = "NONE";
    best_target.track_id = 0;
    best_target.confidence = 0.0f;
    best_target.pose.pose.orientation.w = 1.0;
    best_target.pose.covariance.fill(0.0);
    best_target.twist.covariance.fill(0.0);

    std::size_t localized = 0;
    std::string last_status = "NO_DETECTIONS";
    for (const auto & raw : detections) {
      radar_interfaces::msg::CameraDetection det;
      det.header = array.header;
      det.class_name = raw.class_name;
      det.team = raw.team;
      det.robot_id = raw.robot_id;
      det.confidence = raw.confidence;
      det.x_min = static_cast<float>(raw.box.x);
      det.y_min = static_cast<float>(raw.box.y);
      det.x_max = static_cast<float>(raw.box.x + raw.box.width);
      det.y_max = static_cast<float>(raw.box.y + raw.box.height);
      det.has_field_position = false;
      det.field_position.x = 0.0;
      det.field_position.y = 0.0;
      det.field_position.z = 0.0;

      radar::ProjectionResult projection;
      if (raw.identity_unknown) {
        // 未知身份（类名不是 R#/B#）只发布 2D；颜色靶是已知的仿真色靶，
        // 不计入该分支。
        projection.status = radar::ProjectionStatus::UNKNOWN_IDENTITY;
        projection.detail = "detection class is not R#/B#; 2D only";
      } else if (!ros_mode) {
        projection.status = radar::ProjectionStatus::NO_CALIBRATION;
        projection.detail = "hardware homography calibration is not loaded";
        if (!calib_.M_ground.empty()) {
          const float px = std::min(
            static_cast<float>(raw.box.x) + 0.5f * static_cast<float>(raw.box.width),
            static_cast<float>(frame.cols - 1));
          const float py = std::min(
            static_cast<float>(raw.box.y) + 1.5f * static_cast<float>(raw.box.height),
            static_cast<float>(frame.rows - 1));
          const auto mp = radar::MapCameraPoint({px, py}, calib_, mask_);
          projection.status = radar::ProjectionStatus::OUT_OF_RANGE;
          double field_x = 0.0;
          double field_y = 0.0;
          if (map_pixel_to_field(mp, field_x, field_y)) {
            projection.ok = true;
            projection.status = radar::ProjectionStatus::OK;
            projection.point = cv::Point3d(field_x, field_y, 0.0);
          }
        }
      } else if (!camera_info_valid) {
        projection.status = intrinsics.width == 0
          ? radar::ProjectionStatus::NO_CAMERA_INFO
          : radar::ProjectionStatus::CAMERA_INFO_INVALID;
        if (camera_info_status_ == "TF_FRAME_MISMATCH") {
          projection.status = radar::ProjectionStatus::TF_FRAME_MISMATCH;
        } else if (camera_info_error.find("unsupported distortion") != std::string::npos) {
          projection.status = radar::ProjectionStatus::UNSUPPORTED_DISTORTION;
        }
        projection.detail = camera_info_error;
      } else if (!tf_ok) {
        projection.status = radar::ProjectionStatus::NO_TF;
        projection.detail = tf_error;
      } else {
        const double u = std::min(
          static_cast<double>(raw.ground_box.x) + 0.5 * raw.ground_box.width,
          static_cast<double>(frame.cols) - 1e-6);
        const double v = std::min(
          static_cast<double>(raw.ground_box.y) +
            (1.0 + ground_contact_offset_ratio_) * raw.ground_box.height,
          static_cast<double>(frame.rows) - 1e-6);
        projection = radar::ProjectGroundPoint(
          intrinsics, cv::Point2d(u, v), T_target_from_camera, plane, ground_roi_);
      }

      det.localization_status = radar::ProjectionStatusName(projection.status);
      if (projection.ok) {
        det.has_field_position = true;
        det.field_position.x = projection.point.x;
        det.field_position.y = projection.point.y;
        det.field_position.z = projection.point.z;
        ++localized;
        if (!best_target.valid || raw.confidence > best_target.confidence) {
          best_target.valid = true;
          best_target.status = "DETECTED";
          best_target.track_id = static_cast<uint32_t>(std::max(raw.robot_id, 0));
          best_target.confidence = raw.confidence;
          best_target.pose.pose.position.x = projection.point.x;
          best_target.pose.pose.position.y = projection.point.y;
          best_target.pose.pose.position.z = projection.point.z;
          best_target.pose.pose.orientation.w = 1.0;
        }
      }
      last_status = det.localization_status;
      array.detections.push_back(det);
    }

    last_detections_ = detections.size();
    last_localized_ = localized;
    localized_total_ += localized;
    last_localization_status_ = last_status;
    if (!ros_mode) {
      last_detail_ = calib_.M_ground.empty() ? "no homography" : "";
    } else if (!camera_info_valid) {
      last_detail_ = camera_info_error;
    } else if (!tf_ok) {
      last_detail_ = tf_error;
    } else {
      last_detail_.clear();
    }

    detections_pub_->publish(array);
    target_pub_->publish(best_target);
  }

  diagnostic_msgs::msg::KeyValue value(
    const std::string & key, const std::string & value)
  {
    diagnostic_msgs::msg::KeyValue kv;
    kv.key = key;
    kv.value = value;
    return kv;
  }

  void publish_diagnostics()
  {
    diagnostic_msgs::msg::DiagnosticStatus status;
    status.name = "camera_ros_node";
    status.hardware_id = "camera";
    const int queue_depth = latest_image_ ? 1 : 0;
    const bool ros_mode = (camera_mode_ == "ros_image");
    const bool healthy = ros_mode
      ? (camera_info_valid_ && last_localization_status_ != "NO_TF" &&
        (last_detections_ == 0 || last_localized_ > 0))
      : (!calib_.M_ground.empty() && (last_detections_ == 0 || last_localized_ > 0));
    status.level = healthy
      ? diagnostic_msgs::msg::DiagnosticStatus::OK
      : diagnostic_msgs::msg::DiagnosticStatus::WARN;
    status.message = last_localization_status_;
    status.values.push_back(value("queue_capacity", "1"));
    status.values.push_back(value("queue_depth", std::to_string(queue_depth)));
    status.values.push_back(value("queue_max_depth", std::to_string(max_slot_depth_)));
    status.values.push_back(value("intake_frames", std::to_string(intake_frames_)));
    status.values.push_back(value("processed_frames", std::to_string(processed_frames_)));
    status.values.push_back(value("intake_overwritten", std::to_string(intake_overwritten_)));
    status.values.push_back(value("intake_time_reversal_drops",
      std::to_string(intake_time_reversal_drops_)));
    status.values.push_back(value("conversion_failures", std::to_string(conversion_failures_)));
    status.values.push_back(value("camera_info_frames", std::to_string(camera_info_frames_)));
    status.values.push_back(value("camera_info_valid", camera_info_valid_ ? "true" : "false"));
    status.values.push_back(value("camera_info_status", camera_info_status_));
    status.values.push_back(value("tf_failures", std::to_string(tf_failures_)));
    status.values.push_back(value("detections_last_frame", std::to_string(last_detections_)));
    status.values.push_back(value("localized_last_frame", std::to_string(last_localized_)));
    status.values.push_back(value("localized_total", std::to_string(localized_total_)));
    status.values.push_back(value("last_localization_status", last_localization_status_));
    status.values.push_back(value("last_detail", last_detail_));
    if (has_camera_info_stamp_ && has_last_processed_) {
      const double age =
        (stamp_seconds(last_processed_stamp_) - stamp_seconds(camera_info_stamp_)) * 1000.0;
      status.values.push_back(value("camera_info_age_ms", std::to_string(age)));
    }
    diagnostics_pub_->publish(status);
  }

  std::string config_file_;
  std::string project_root_;
  std::string camera_mode_;
  std::string infer_backend_;
  std::string detections_topic_;
  std::string target_topic_;
  std::string target_frame_;
  std::string diagnostics_topic_;
  std::string camera_info_topic_;
  std::string image_topic_;
  std::string camera_frame_;
  double process_rate_ = 5.0;
  double diagnostics_rate_ = 1.0;
  double ground_plane_z_ = 0.0;
  double ground_min_range_m_ = 0.5;
  double ground_max_range_m_ = 80.0;
  double ground_contact_offset_ratio_ = 0.0;
  radar::PixelRoi ground_roi_;
  int tf_timeout_ms_ = 50;
  bool image_is_undistorted_ = false;
  bool color_target_fallback_ = false;
  int color_target_min_area_px_ = 300;
  int color_target_min_saturation_ = 120;
  int color_target_min_value_ = 50;
  int color_target_max_detections_ = 8;
  std::string error_;
  std::string backend_;
  bool input_only_ = false;

  radar::AppConfig cfg_;
  radar::Calibration calib_;
  cv::Mat mask_;
  std::vector<std::string> car_names_;
  std::vector<std::string> armor_names_;
  std::unique_ptr<radar::Detector> car_det_;
  std::unique_ptr<radar::Detector> armor_det_;
  std::unique_ptr<radar::FrameSource> source_;

  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  int64_t last_clock_ = 0;
  sensor_msgs::msg::Image::ConstSharedPtr latest_image_;
  builtin_interfaces::msg::Time last_processed_stamp_;
  bool has_last_processed_ = false;
  uint64_t intake_frames_ = 0;
  uint64_t intake_overwritten_ = 0;
  uint64_t intake_time_reversal_drops_ = 0;
  uint64_t processed_frames_ = 0;
  uint64_t conversion_failures_ = 0;
  uint64_t tf_failures_ = 0;
  int max_slot_depth_ = 0;

  std::deque<sensor_msgs::msg::CameraInfo::ConstSharedPtr> camera_info_;
  uint64_t camera_info_frames_ = 0;
  builtin_interfaces::msg::Time camera_info_stamp_;
  bool has_camera_info_stamp_ = false;

  bool camera_info_valid_ = false;
  std::string camera_info_status_ = "NO_CAMERA_INFO";
  size_t last_detections_ = 0;
  size_t last_localized_ = 0;
  uint64_t localized_total_ = 0;
  std::string last_localization_status_ = "NO_DETECTIONS";
  std::string last_detail_;

  rclcpp::Publisher<radar_interfaces::msg::CameraDetectionArray>::SharedPtr detections_pub_;
  rclcpp::Publisher<radar_interfaces::msg::TargetPosition>::SharedPtr target_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticStatus>::SharedPtr diagnostics_pub_;
  rclcpp::TimerBase::SharedPtr process_timer_;
  rclcpp::TimerBase::SharedPtr diagnostics_timer_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<CameraRosNode>();
    rclcpp::spin(node);
  } catch (const std::exception & e) {
    RCLCPP_FATAL(
      rclcpp::get_logger("camera_ros_node"), "节点异常: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
