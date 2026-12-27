// 相机 YOLO 检测 / 场地坐标 ROS 2 节点
//
// 复用 cpp/ 下的 radar_core:
//   FrameSource + car/armor YOLO + 可选 M_ground 标定
//
// 输出:
//   /camera/detections                  radar_interfaces/msg/CameraDetectionArray
//   /target/camera                      radar_interfaces/msg/TargetPosition
//   /camera/diagnostics                 diagnostic_msgs/msg/DiagnosticStatus
//   /camera/detection_image             sensor_msgs/msg/Image（标注帧，仅有订阅者时生成）
//   /camera/detection_image/compressed  sensor_msgs/msg/CompressedImage（JPEG，供 Foxglove）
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
#include <optional>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <opencv2/imgcodecs.hpp>

#include <builtin_interfaces/msg/time.hpp>
#include <cv_bridge/cv_bridge.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <radar_interfaces/msg/camera_detection_array.hpp>
#include <radar_interfaces/msg/target_position.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "detection_view.hpp"
#include "terrain_projection.hpp"
#include "radar/camera/frame_source.hpp"
#include "radar/config/config.hpp"
#include "radar/geo/calibration.hpp"
#include "radar/geo/ground_projector.hpp"
#include "radar/infer/detector.hpp"
#include "radar/pipeline/roi_packer.hpp"

namespace {

double stamp_seconds(const builtin_interfaces::msg::Time& stamp) {
  return static_cast<double>(stamp.sec) + static_cast<double>(stamp.nanosec) * 1e-9;
}

bool stamp_less(const builtin_interfaces::msg::Time& a, const builtin_interfaces::msg::Time& b) {
  if (a.sec != b.sec)
    return a.sec < b.sec;
  return a.nanosec < b.nanosec;
}

cv::Matx44d transform_to_matrix(const geometry_msgs::msg::TransformStamped& msg) {
  tf2::Quaternion quaternion(msg.transform.rotation.x, msg.transform.rotation.y,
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

class CameraRosNode : public rclcpp::Node {
 public:
  CameraRosNode()
      : Node("camera_ros_node"),
        options_(camera::declare_options(*this)),
        tf_buffer_(std::make_shared<tf2_ros::Buffer>(this->get_clock())),
        tf_listener_(std::make_shared<tf2_ros::TransformListener>(*tf_buffer_)) {
    if (options_.ros_image()) {
      // The simulation publishes reliable, fragmented full-resolution images.
      // Keep only the newest frame, including when inference falls behind.
      auto image_qos = rclcpp::QoS(rclcpp::KeepLast(1));
      if (!declare_parameter<bool>("reliable_image", false))
        image_qos.best_effort();
      image_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
          options_.image_topic, image_qos,
          std::bind(&CameraRosNode::receive_image, this, std::placeholders::_1));
      camera_info_sub_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
          options_.camera_info_topic, rclcpp::QoS(rclcpp::KeepLast(1)).best_effort(),
          std::bind(&CameraRosNode::receive_camera_info, this, std::placeholders::_1));
      if (options_.input_only) {
        RCLCPP_INFO(get_logger(), "ROS image input check: %s / %s", options_.image_topic.c_str(),
                    options_.camera_info_topic.c_str());
        return;
      }
    }

    std::string error;
    std::string backend;
    if (!radar::LoadConfig(options_.config_file, cfg_, &error)) {
      throw std::runtime_error("加载相机配置失败: " + options_.config_file + " (" + error + ")");
    }
    if (!options_.project_root.empty()) {
      cfg_.project_root = options_.project_root;
    }
    if (!options_.camera_mode.empty()) {
      cfg_.camera_mode = options_.camera_mode;
    }
    if (!options_.infer_backend.empty()) {
      cfg_.infer_backend = options_.infer_backend;
    }
    cfg_.show_ui = false;

    const auto car_names = radar::LoadClassNames(cfg_.Resolve(cfg_.car_names_yaml));
    const auto armor_names = radar::LoadClassNames(cfg_.Resolve(cfg_.armor_names_yaml));
    car_det_ = radar::CreateDetector(cfg_.infer_backend, &backend, &error);
    armor_det_ = radar::CreateDetector(cfg_.infer_backend, &backend, &error);
    if (car_names.empty() || armor_names.empty()) {
      throw std::runtime_error("车辆或装甲板类别表为空");
    }
    if (!car_det_ || !armor_det_) {
      throw std::runtime_error("创建检测器失败: " + error);
    }

    const bool use_trt = (backend == "tensorrt");
    if (!car_det_->Init(cfg_.Resolve(use_trt ? cfg_.car_engine : cfg_.car_onnx), car_names,
                        cfg_.car, &error) ||
        !armor_det_->Init(cfg_.Resolve(use_trt ? cfg_.armor_engine : cfg_.armor_onnx), armor_names,
                          cfg_.armor, &error)) {
      throw std::runtime_error("初始化检测器失败: " + error);
    }

    if (!options_.ros_image()) {
      source_ = radar::CreateFrameSource(cfg_, &error);
      if (!source_) {
        throw std::runtime_error("创建相机源失败: " + error);
      }
      const bool is_red = (cfg_.state == "R");
      if (!radar::LoadCalibrationAuto(
              cfg_.Resolve(is_red ? cfg_.calib_red_yaml : cfg_.calib_blue_yaml),
              cfg_.Resolve(is_red ? cfg_.calib_red : cfg_.calib_blue), calib_, &error)) {
        RCLCPP_WARN(this->get_logger(), "标定加载失败，将只发布 2D 检测: %s", error.c_str());
      }
      mask_ = cv::imread(cfg_.Resolve(cfg_.map_mask));
    }

    const rclcpp::QoS annotated_qos(1);
    annotated_ = this->create_publisher<sensor_msgs::msg::Image>(
        options_.detection_image_topic, annotated_qos);
    annotated_compressed_ = this->create_publisher<sensor_msgs::msg::CompressedImage>(
        options_.detection_image_compressed_topic, annotated_qos);
    pnp_diagnostics_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/camera/pnp_diagnostics", 1);
    terrain_ = std::make_unique<camera::TerrainProjection>(
        declare_parameter<std::string>("terrain_mesh", ""));
    const auto qos = rclcpp::QoS(10);
    detections_pub_ = this->create_publisher<radar_interfaces::msg::CameraDetectionArray>(
        options_.detections_topic, qos);
    target_pub_ =
        this->create_publisher<radar_interfaces::msg::TargetPosition>(options_.target_topic, qos);
    diagnostics_pub_ = this->create_publisher<diagnostic_msgs::msg::DiagnosticStatus>(
        options_.diagnostics_topic, qos);

    const double rate = std::max(options_.process_rate, 0.1);
    if (options_.ros_image()) {
      process_timer_ =
          this->create_wall_timer(std::chrono::duration<double>(1.0 / rate),
                                  std::bind(&CameraRosNode::process_latest_image, this));
    } else if (source_) {
      process_timer_ = this->create_wall_timer(std::chrono::duration<double>(1.0 / rate),
                                               std::bind(&CameraRosNode::process, this));
    }

    const double diagnostic_rate = std::max(options_.diagnostics_rate, 0.1);
    diagnostics_timer_ =
        this->create_wall_timer(std::chrono::duration<double>(1.0 / diagnostic_rate),
                                std::bind(&CameraRosNode::publish_diagnostics, this));

    RCLCPP_INFO(this->get_logger(),
                "camera_ros_node: backend=%s source=%s camera_mode=%s dbg_ui=%s", backend.c_str(),
                source_ ? source_->Name().c_str() : "ros_image", cfg_.camera_mode.c_str(),
                cfg_.show_ui ? "true" : "false");
    RCLCPP_INFO(this->get_logger(), "publish: detections=%s target=%s frame=%s rate=%.1fHz",
                options_.detections_topic.c_str(), options_.target_topic.c_str(),
                options_.target_frame.c_str(), rate);
    if (options_.ros_image()) {
      RCLCPP_INFO(this->get_logger(),
                  "ros_image: image=%s camera_info=%s camera_frame=%s ground_z=%.3f "
                  "roi=[%.2f,%.2f,%.2f,%.2f]",
                  options_.image_topic.c_str(), options_.camera_info_topic.c_str(),
                  options_.camera_frame.empty() ? "<header>" : options_.camera_frame.c_str(),
                  options_.ground_plane_z, options_.ground_roi.x_min, options_.ground_roi.y_min,
                  options_.ground_roi.x_max, options_.ground_roi.y_max);
    }
  }

 private:
  // ---- 非 ROS 相机源路径（原硬件/图片/视频模式）----

  void process() {
    cv::Mat frame;
    if (!source_ || !source_->GetLatest(frame) || frame.empty()) {
      return;
    }

    ++processed_frames_;
    process_frame(frame, this->now(),
                  options_.camera_frame.empty() ? "camera" : options_.camera_frame);
  }

  // ---- ROS 图像路径 ----

  void receive_camera_info(const sensor_msgs::msg::CameraInfo::ConstSharedPtr& msg) {
    reset_on_clock_jump();
    camera_info_.push_back(msg);
    if (camera_info_.size() > 64)
      camera_info_.pop_front();
    ++camera_info_frames_;
  }

  // 默认互斥回调组串行处理图像、内参与定时器。回放重置时清除上一轮数据。
  void reset_on_clock_jump() {
    const auto clock = now().nanoseconds();
    if (clock < last_clock_) {
      latest_image_.reset();
      camera_info_.clear();
      has_last_processed_ = has_camera_info_stamp_ = camera_info_valid_ = false;
    }
    last_clock_ = clock;
  }

  void receive_image(const sensor_msgs::msg::Image::ConstSharedPtr& msg) {
    reset_on_clock_jump();
    ++intake_frames_;
    if ((latest_image_ && !stamp_less(latest_image_->header.stamp, msg->header.stamp)) ||
        (has_last_processed_ && !stamp_less(last_processed_stamp_, msg->header.stamp))) {
      ++intake_time_reversal_drops_;
      return;
    }
    if (latest_image_)
      ++intake_overwritten_;
    latest_image_ = msg;
    max_slot_depth_ = 1;
    if (options_.input_only)
      process_latest_image();
  }

  void process_latest_image() {
    reset_on_clock_jump();
    if (!latest_image_)
      return;
    const auto msg = std::move(latest_image_);
    const auto stamp = msg->header.stamp;
    last_processed_stamp_ = stamp;
    has_last_processed_ = true;

    cv_bridge::CvImageConstPtr image;
    try {
      image = cv_bridge::toCvShare(msg, sensor_msgs::image_encodings::BGR8);
    } catch (const cv_bridge::Exception& error) {
      ++conversion_failures_;
      last_detail_ = std::string("cv_bridge: ") + error.what();
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "%s", last_detail_.c_str());
      return;
    }
    if (image->image.empty()) {
      ++conversion_failures_;
      last_detail_ = "empty image after conversion";
      return;
    }

    ++processed_frames_;
    if (options_.input_only) {
      RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
                           "ROS Image accepted: %ux%u %s -> bgr8 frame=%s stamp=%d.%09u clock=%.3f",
                           msg->width, msg->height, msg->encoding.c_str(),
                           msg->header.frame_id.c_str(), msg->header.stamp.sec,
                           msg->header.stamp.nanosec, now().seconds());
      return;
    }
    process_frame(image->image, stamp,
                  msg->header.frame_id.empty() ? options_.camera_frame : msg->header.frame_id);
  }

  void lookup_transform(camera::FrameGeometry& geometry, const camera::Stamp& stamp,
                        const std::string& frame_id) {
    if (frame_id.empty()) {
      geometry.status = camera::Status::NO_TF;
      geometry.detail = "image frame_id is empty and camera_frame is not configured";
      return;
    }
    try {
      const rclcpp::Time lookup_stamp(stamp, get_clock()->get_clock_type());
      auto transform = tf_buffer_->lookupTransform(
          options_.target_frame, frame_id, lookup_stamp,
          std::chrono::milliseconds(std::max(options_.tf_timeout_ms, 0)));
      geometry.target_from_camera = transform_to_matrix(transform);
    } catch (const tf2::TransformException& error) {
      geometry.status = camera::Status::NO_TF;
      geometry.detail = error.what();
      ++tf_failures_;
    }
  }

  camera::FrameGeometry prepare_geometry(const camera::Stamp& stamp, const std::string& frame_id,
                                         cv::Size size) {
    auto geometry = camera::check_camera_info(camera_info_, stamp, frame_id, size,
                                              options_.image_is_undistorted);
    camera_info_stamp_ = geometry.info_stamp;
    has_camera_info_stamp_ = camera_info_stamp_ != camera::Stamp{};
    camera_info_valid_ = geometry.status == camera::Status::OK;
    // 保留诊断话题的通用无效状态，单个检测仍给出具体畸变模型错误。
    camera_info_status_ = geometry.status == camera::Status::UNSUPPORTED_DISTORTION
                              ? camera::Status::CAMERA_INFO_INVALID
                              : geometry.status;
    if (camera_info_valid_)
      lookup_transform(geometry, stamp, frame_id);
    return geometry;
  }

  radar::ProjectionResult project(const camera::RawDetection& raw,
                                  const camera::FrameGeometry& geometry, cv::Size size) const {
    if (raw.identity_unknown) {
      radar::ProjectionResult result;
      result.status = camera::Status::UNKNOWN_IDENTITY;
      result.detail = "detection class is not R#/B#; 2D only";
      return result;
    }
    if (!options_.ros_image()) {
      return camera::project_homography(raw, size, cfg_, calib_, mask_);
    }
    if (terrain_->enabled()) return terrain_->project(raw, geometry, options_);
    return camera::project_ground(raw, geometry, options_);
  }

  void record_frame(const camera::FrameOutput& output, const camera::FrameGeometry& geometry) {
    last_detections_ = output.array.detections.size();
    last_localized_ = output.localized;
    localized_total_ += output.localized;
    last_localization_status_ = output.last_status;
    if (options_.ros_image()) {
      last_detail_ = geometry.detail;
    } else {
      last_detail_ = calib_.M_ground.empty() ? "no homography" : "";
    }
  }

  void process_frame(const cv::Mat& frame, const camera::Stamp& stamp,
                     const std::string& frame_id) {
    const auto cars = car_det_->Predict(frame);
    const auto robots = radar::DetectArmor(frame, cars, *armor_det_, cfg_);
    const auto detections = camera::postprocess(frame, robots, options_);
    camera::FrameGeometry geometry;
    if (options_.ros_image())
      geometry = prepare_geometry(stamp, frame_id, frame.size());
    camera::FrameOutput output(stamp, frame_id, options_.target_frame);
    for (const auto& raw : detections) {
      output.add(raw, project(raw, geometry, frame.size()));
    }
    publish_annotated(frame, cars, detections, geometry, output.array.header);
    record_frame(output, geometry);
    detections_pub_->publish(output.array);
    target_pub_->publish(output.best);
  }

  void publish_annotated(const cv::Mat& frame, const std::vector<radar::Detection>& cars,
                         const std::vector<camera::RawDetection>& detections,
                         const camera::FrameGeometry& geometry,
                         const std_msgs::msg::Header& header) {
    const bool raw_wanted = annotated_->get_subscription_count() > 0;
    const bool compressed_wanted = annotated_compressed_->get_subscription_count() > 0;
    const auto poses = camera::estimate_armor_poses(frame, detections, geometry, options_);
    diagnostic_msgs::msg::DiagnosticArray report;
    report.header = header;
    for (std::size_t i = 0; i < poses.size(); ++i) {
      diagnostic_msgs::msg::DiagnosticStatus status;
      status.name = "camera/pnp/" + detections[i].class_name;
      status.hardware_id = header.frame_id;
      status.level = poses[i].posed ? 0 : 1;
      status.message = poses[i].label;
      auto append = [&](const std::string& key, double number) {
        diagnostic_msgs::msg::KeyValue item;
        item.key = key;
        item.value = std::to_string(number);
        status.values.push_back(item);
      };
      append("valid", poses[i].posed);
      append("has_corners", poses[i].has_corners);
      if (poses[i].posed) {
        append("optical_x_m", poses[i].pose.translation[0]);
        append("optical_y_m", poses[i].pose.translation[1]);
        append("optical_z_m", poses[i].pose.translation[2]);
        append("rms_px", poses[i].pose.rms_px);
      }
      report.status.push_back(status);
    }
    pnp_diagnostics_->publish(report);
    if (!raw_wanted && !compressed_wanted) return;
    const cv::Mat view = camera::draw_detection_view(frame, cars, detections, poses);
    if (raw_wanted) {
      annotated_->publish(*cv_bridge::CvImage(header, "bgr8", view).toImageMsg());
    }
    if (compressed_wanted) {
      std::vector<uchar> buffer;
      const std::vector<int> params{cv::IMWRITE_JPEG_QUALITY,
                                    options_.detection_image_jpeg_quality};
      if (!cv::imencode(".jpg", view, buffer, params)) {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                             "annotated frame JPEG encode failed");
        return;
      }
      sensor_msgs::msg::CompressedImage message;
      message.header = header;
      message.format = "bgr8; jpeg compressed bgr8";
      message.data.assign(buffer.begin(), buffer.end());
      annotated_compressed_->publish(message);
    }
  }

  diagnostic_msgs::msg::KeyValue value(const std::string& key, const std::string& value) {
    diagnostic_msgs::msg::KeyValue kv;
    kv.key = key;
    kv.value = value;
    return kv;
  }

  void publish_diagnostics() {
    diagnostic_msgs::msg::DiagnosticStatus status;
    status.name = "camera_ros_node";
    status.hardware_id = "camera";
    const int queue_depth = latest_image_ ? 1 : 0;
    const bool ros_mode = options_.ros_image();
    const bool healthy =
        ros_mode ? (camera_info_valid_ && last_localization_status_ != camera::Status::NO_TF &&
                    (last_detections_ == 0 || last_localized_ > 0))
                 : (!calib_.M_ground.empty() && (last_detections_ == 0 || last_localized_ > 0));
    status.level = healthy ? diagnostic_msgs::msg::DiagnosticStatus::OK
                           : diagnostic_msgs::msg::DiagnosticStatus::WARN;
    status.message = last_localization_status_
                         ? radar::ProjectionStatusName(*last_localization_status_)
                         : "NO_DETECTIONS";
    status.values.push_back(value("queue_capacity", "1"));
    status.values.push_back(value("queue_depth", std::to_string(queue_depth)));
    status.values.push_back(value("queue_max_depth", std::to_string(max_slot_depth_)));
    status.values.push_back(value("intake_frames", std::to_string(intake_frames_)));
    status.values.push_back(value("processed_frames", std::to_string(processed_frames_)));
    status.values.push_back(value("intake_overwritten", std::to_string(intake_overwritten_)));
    status.values.push_back(
        value("intake_time_reversal_drops", std::to_string(intake_time_reversal_drops_)));
    status.values.push_back(value("conversion_failures", std::to_string(conversion_failures_)));
    status.values.push_back(value("camera_info_frames", std::to_string(camera_info_frames_)));
    status.values.push_back(value("camera_info_valid", camera_info_valid_ ? "true" : "false"));
    status.values.push_back(
        value("camera_info_status", radar::ProjectionStatusName(camera_info_status_)));
    status.values.push_back(value("tf_failures", std::to_string(tf_failures_)));
    status.values.push_back(value("detections_last_frame", std::to_string(last_detections_)));
    status.values.push_back(value("localized_last_frame", std::to_string(last_localized_)));
    status.values.push_back(value("localized_total", std::to_string(localized_total_)));
    status.values.push_back(value("last_localization_status", status.message));
    status.values.push_back(value("last_detail", last_detail_));
    if (has_camera_info_stamp_ && has_last_processed_) {
      const double age =
          (stamp_seconds(last_processed_stamp_) - stamp_seconds(camera_info_stamp_)) * 1000.0;
      status.values.push_back(value("camera_info_age_ms", std::to_string(age)));
    }
    diagnostics_pub_->publish(status);
  }

  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr annotated_;
  rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr annotated_compressed_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr pnp_diagnostics_;
  std::unique_ptr<camera::TerrainProjection> terrain_;
  const camera::CameraOptions options_;
  radar::AppConfig cfg_;
  radar::Calibration calib_;
  cv::Mat mask_;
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

  camera::InfoQueue camera_info_;
  uint64_t camera_info_frames_ = 0;
  builtin_interfaces::msg::Time camera_info_stamp_;
  bool has_camera_info_stamp_ = false;

  bool camera_info_valid_ = false;
  camera::Status camera_info_status_ = camera::Status::NO_CAMERA_INFO;
  size_t last_detections_ = 0;
  size_t last_localized_ = 0;
  uint64_t localized_total_ = 0;
  std::optional<camera::Status> last_localization_status_;
  std::string last_detail_;

  rclcpp::Publisher<radar_interfaces::msg::CameraDetectionArray>::SharedPtr detections_pub_;
  rclcpp::Publisher<radar_interfaces::msg::TargetPosition>::SharedPtr target_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticStatus>::SharedPtr diagnostics_pub_;
  rclcpp::TimerBase::SharedPtr process_timer_;
  rclcpp::TimerBase::SharedPtr diagnostics_timer_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<CameraRosNode>();
    rclcpp::spin(node);
  } catch (const std::exception& e) {
    RCLCPP_FATAL(rclcpp::get_logger("camera_ros_node"), "节点异常: %s", e.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
