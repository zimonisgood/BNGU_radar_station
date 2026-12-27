// ICP registration with explicit map frame, initial guess, quality gates and diagnostics.
//
// The node aligns /preprocess/valid (sensor frame) to a static PCD (map frame).
// Successful output is transformed into the map frame and keeps the source
// timestamp.  Failures publish diagnostics and do not emit a valid-looking
// cloud.  A bounded fallback can be enabled explicitly, but is disabled by
// default and expires by frame count and age.

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2/exceptions.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <pcl/common/io.h>
#include <pcl/common/point_tests.h>
#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/registration/icp.h>
#include <pcl/search/kdtree.h>
#include <pcl_conversions/pcl_conversions.h>

#include "registration/diagnostics.hpp"
#include "registration/map_metadata.hpp"

namespace {

Eigen::Matrix4f transformToMatrix(const geometry_msgs::msg::Transform& transform) {
  Eigen::Quaternionf quaternion(transform.rotation.w, transform.rotation.x, transform.rotation.y,
                                transform.rotation.z);
  if (quaternion.norm() < 1e-9f) {
    quaternion = Eigen::Quaternionf::Identity();
  }
  quaternion.normalize();
  Eigen::Matrix4f matrix = Eigen::Matrix4f::Identity();
  matrix.block<3, 3>(0, 0) = quaternion.toRotationMatrix();
  matrix(0, 3) = static_cast<float>(transform.translation.x);
  matrix(1, 3) = static_cast<float>(transform.translation.y);
  matrix(2, 3) = static_cast<float>(transform.translation.z);
  return matrix;
}

Eigen::Matrix4f rpyToMatrix(const std::vector<double>& pose) {
  Eigen::Matrix4f matrix = Eigen::Matrix4f::Identity();
  const Eigen::Quaternionf quaternion =
      Eigen::AngleAxisf(static_cast<float>(pose[5]), Eigen::Vector3f::UnitZ()) *
      Eigen::AngleAxisf(static_cast<float>(pose[4]), Eigen::Vector3f::UnitY()) *
      Eigen::AngleAxisf(static_cast<float>(pose[3]), Eigen::Vector3f::UnitX());
  matrix.block<3, 3>(0, 0) = quaternion.normalized().toRotationMatrix();
  matrix(0, 3) = static_cast<float>(pose[0]);
  matrix(1, 3) = static_cast<float>(pose[1]);
  matrix(2, 3) = static_cast<float>(pose[2]);
  return matrix;
}

double translationDistance(const Eigen::Matrix4f& a, const Eigen::Matrix4f& b) {
  return static_cast<double>((a.block<3, 1>(0, 3) - b.block<3, 1>(0, 3)).norm());
}

double rotationAngleDegrees(const Eigen::Matrix4f& a, const Eigen::Matrix4f& b) {
  const Eigen::Matrix3f relative = a.block<3, 3>(0, 0).transpose() * b.block<3, 3>(0, 0);
  const Eigen::AngleAxisf angle_axis(relative);
  return std::abs(static_cast<double>(angle_axis.angle())) * 180.0 / M_PI;
}

}  // namespace

class IcpNode : public rclcpp::Node {
 public:
  IcpNode() : Node("icp") {
    input_topic_ = declare_parameter<std::string>("input_topic", "/preprocess/valid");
    output_topic_ = declare_parameter<std::string>("output_topic", "/registration/icp");
    target_topic_ = declare_parameter<std::string>("target_topic", "/registration/target");
    pose_topic_ = declare_parameter<std::string>("pose_topic", "/registration/pose");
    diagnostics_topic_ =
        declare_parameter<std::string>("diagnostics_topic", "/registration/diagnostics");
    target_file_ = declare_parameter<std::string>("target_file", "");
    target_metadata_path_ = declare_parameter<std::string>("target_metadata", "");
    map_frame_ = declare_parameter<std::string>("map_frame", "");
    expected_source_frame_ = declare_parameter<std::string>("expected_source_frame", "");

    const std::vector<double> default_pose = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    const std::vector<double> initial_pose =
        declare_parameter<std::vector<double>>("initial_pose", default_pose);
    if (initial_pose.size() != 6) {
      throw std::invalid_argument("initial_pose must contain [x,y,z,roll,pitch,yaw]");
    }
    for (const double value : initial_pose) {
      if (!std::isfinite(value)) {
        throw std::invalid_argument("initial_pose contains a non-finite value");
      }
    }
    initial_pose_ = rpyToMatrix(initial_pose);

    use_tf_initial_guess_ = declare_parameter<bool>("use_tf_initial_guess", false);
    require_tf_ = declare_parameter<bool>("require_tf", false);
    use_previous_pose_ = declare_parameter<bool>("use_previous_pose", true);
    tf_timeout_ = declare_parameter<double>("tf_timeout", 0.2);
    max_iterations_ = declare_parameter<int>("max_iterations", 50);
    max_correspondence_distance_ = declare_parameter<double>("max_correspondence_distance", 0.5);
    target_leaf_size_ = declare_parameter<double>("target_leaf_size", 0.1);
    source_leaf_size_ = declare_parameter<double>("source_leaf_size", 0.1);
    fitness_threshold_ = declare_parameter<double>("fitness_threshold", 0.05);
    min_source_points_ = declare_parameter<int>("min_source_points", 50);
    coverage_distance_ = declare_parameter<double>("coverage_distance", 0.3);
    min_coverage_ = declare_parameter<double>("min_coverage", 0.3);
    max_translation_jump_ = declare_parameter<double>("max_translation_jump", 0.5);
    max_rotation_jump_deg_ = declare_parameter<double>("max_rotation_jump_deg", 10.0);
    max_pose_age_ = declare_parameter<double>("max_pose_age", 2.0);
    enable_fallback_ = declare_parameter<bool>("enable_fallback", false);
    fallback_max_frames_ = declare_parameter<int>("fallback_max_frames", 0);
    fallback_max_age_ = declare_parameter<double>("fallback_max_age", 0.5);
    publish_pose_ = declare_parameter<bool>("publish_pose", true);
    require_target_metadata_ = declare_parameter<bool>("require_target_metadata", false);
    verify_target_hash_ = declare_parameter<bool>("verify_target_hash", true);

    if (require_tf_ && !use_tf_initial_guess_) {
      throw std::invalid_argument("require_tf requires use_tf_initial_guess");
    }
    if (min_source_points_ < 0 || max_iterations_ < 1) {
      throw std::invalid_argument("min_source_points must be >=0 and max_iterations >=1");
    }
    if (max_correspondence_distance_ <= 0.0 || coverage_distance_ <= 0.0 ||
        max_translation_jump_ <= 0.0 || max_rotation_jump_deg_ <= 0.0) {
      throw std::invalid_argument("distance/jump thresholds must be positive");
    }
    if (min_coverage_ < 0.0 || min_coverage_ > 1.0) {
      throw std::invalid_argument("min_coverage must be in [0,1]");
    }
    if (fallback_max_frames_ < 0 || fallback_max_age_ < 0.0) {
      throw std::invalid_argument("fallback limits must be non-negative");
    }

    if (!loadTarget(target_file_)) {
      throw std::runtime_error("target cloud is empty or could not be loaded");
    }
    target_metadata_error_ = registration::validateMapMetadata(
        target_metadata_path_, target_file_, target_raw_points_, map_frame_,
        require_target_metadata_, verify_target_hash_);
    target_metadata_valid_ = target_metadata_error_.empty();

    icp_.setInputTarget(target_cloud_);
    icp_.setMaximumIterations(max_iterations_);
    icp_.setMaxCorrespondenceDistance(max_correspondence_distance_);

    if (use_tf_initial_guess_) {
      tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
      tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    }

    const rclcpp::QoS qos = rclcpp::QoS(10);
    pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(output_topic_, qos);
    target_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(target_topic_,
                                                                  rclcpp::QoS(1).transient_local());
    pose_pub_ = create_publisher<geometry_msgs::msg::TransformStamped>(pose_topic_, qos);
    diag_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>(diagnostics_topic_, qos);
    sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        input_topic_, qos, std::bind(&IcpNode::cloudCallback, this, std::placeholders::_1));

    RCLCPP_INFO(get_logger(),
                "ICP 已启动: 订阅=%s 发布=%s map_frame='%s' expected_source_frame='%s' "
                "target_metadata='%s' target_metadata_valid=%s | fitness<=%.4f coverage>=%.3f "
                "jump<=%.3fm/%.1fdeg tf_initial=%s require_tf=%s fallback=%s",
                input_topic_.c_str(), output_topic_.c_str(), map_frame_.c_str(),
                expected_source_frame_.c_str(), target_metadata_path_.c_str(),
                target_metadata_valid_ ? "true" : "false", fitness_threshold_, min_coverage_,
                max_translation_jump_, max_rotation_jump_deg_,
                use_tf_initial_guess_ ? "true" : "false", require_tf_ ? "true" : "false",
                enable_fallback_ ? "true" : "false");
    if (!target_metadata_valid_) {
      RCLCPP_ERROR(get_logger(), "目标地图元数据无效: %s", target_metadata_error_.c_str());
    }
  }

 private:
  static pcl::PointCloud<pcl::PointXYZ>::Ptr downsample(
      const pcl::PointCloud<pcl::PointXYZ>::Ptr& input, double leaf) {
    if (leaf <= 0.0)
      return input;
    pcl::PointCloud<pcl::PointXYZ>::Ptr output(new pcl::PointCloud<pcl::PointXYZ>());
    pcl::VoxelGrid<pcl::PointXYZ> voxel;
    voxel.setInputCloud(input);
    voxel.setLeafSize(static_cast<float>(leaf), static_cast<float>(leaf), static_cast<float>(leaf));
    voxel.filter(*output);
    return output;
  }

  bool loadTarget(const std::string& path) {
    target_raw_points_ = 0;
    if (path.empty()) {
      RCLCPP_ERROR(get_logger(), "target_file 为空");
      return false;
    }
    pcl::PointCloud<pcl::PointXYZ>::Ptr raw(new pcl::PointCloud<pcl::PointXYZ>());
    if (pcl::io::loadPCDFile<pcl::PointXYZ>(path, *raw) < 0 || raw->empty()) {
      RCLCPP_ERROR(get_logger(), "PCD 文件加载失败或为空: '%s'", path.c_str());
      return false;
    }
    target_raw_points_ = raw->size();
    raw->erase(std::remove_if(raw->begin(), raw->end(),
                              [](const auto& point) { return !pcl::isFinite(point); }),
               raw->end());
    if (raw->empty())
      return false;
    raw->is_dense = true;
    target_cloud_ = downsample(raw, target_leaf_size_);
    if (!target_cloud_ || target_cloud_->empty()) {
      RCLCPP_ERROR(get_logger(), "参考点云降采样后为空: '%s'", path.c_str());
      return false;
    }
    target_tree_.reset(new pcl::search::KdTree<pcl::PointXYZ>());
    target_tree_->setInputCloud(target_cloud_);
    RCLCPP_INFO(get_logger(), "参考点云加载完成: %zu 个点 -> 降采样后 %zu 个点", target_raw_points_,
                target_cloud_->size());
    return true;
  }

  bool lookupTf(const std::string& source_frame, const builtin_interfaces::msg::Time& stamp,
                Eigen::Matrix4f& matrix) {
    if (map_frame_.empty() || source_frame.empty())
      return false;
    try {
      const auto transform =
          tf_buffer_->lookupTransform(map_frame_, source_frame, rclcpp::Time(stamp),
                                      rclcpp::Duration::from_seconds(tf_timeout_));
      matrix = transformToMatrix(transform.transform);
      return matrix.allFinite();
    } catch (const tf2::TransformException&) {
      return false;
    }
  }

  double coverage(const pcl::PointCloud<pcl::PointXYZ>& source, const Eigen::Matrix4f& transform) {
    if (source.empty() || !target_tree_)
      return 0.0;
    std::vector<int> indices(1);
    std::vector<float> distances(1);
    std::size_t covered = 0;
    for (const auto& point : source.points) {
      const Eigen::Vector4f transformed =
          transform * Eigen::Vector4f(point.x, point.y, point.z, 1.0f);
      const pcl::PointXYZ query(transformed.x(), transformed.y(), transformed.z());
      if (target_tree_->nearestKSearch(query, 1, indices, distances) > 0 &&
          distances[0] <= coverage_distance_ * coverage_distance_) {
        ++covered;
      }
    }
    return source.empty() ? 0.0 : static_cast<double>(covered) / source.size();
  }

  void publishCloud(const pcl::PointCloud<pcl::PointXYZI>& source, const Eigen::Matrix4f& transform,
                    const std_msgs::msg::Header& header) {
    pcl::PointCloud<pcl::PointXYZI> transformed;
    pcl::transformPointCloud(source, transformed, transform);
    sensor_msgs::msg::PointCloud2 out;
    pcl::toROSMsg(transformed, out);
    out.header = header;
    if (!map_frame_.empty())
      out.header.frame_id = map_frame_;
    pub_->publish(out);
  }

  void publishPose(const Eigen::Matrix4f& transform, const std_msgs::msg::Header& header) {
    if (!publish_pose_ || map_frame_.empty() || map_frame_ == header.frame_id)
      return;
    geometry_msgs::msg::TransformStamped pose;
    pose.header = header;
    pose.header.frame_id = map_frame_;
    pose.child_frame_id = header.frame_id;
    const Eigen::Matrix3f rotation = transform.block<3, 3>(0, 0);
    const Eigen::Quaternionf quaternion(rotation);
    pose.transform.translation.x = transform(0, 3);
    pose.transform.translation.y = transform(1, 3);
    pose.transform.translation.z = transform(2, 3);
    pose.transform.rotation.x = quaternion.x();
    pose.transform.rotation.y = quaternion.y();
    pose.transform.rotation.z = quaternion.z();
    pose.transform.rotation.w = quaternion.w();
    pose_pub_->publish(pose);
  }

  void publishDiagnostic(const std_msgs::msg::Header& header, uint8_t level,
                         const std::string& message,
                         const std::map<std::string, std::string>& values) {
    diagnostic_msgs::msg::DiagnosticArray array;
    array.header = header;
    array.header.frame_id = map_frame_.empty() ? header.frame_id : map_frame_;
    array.status.push_back(registration::makeDiagnosticStatus(
        "registration/icp", map_frame_.empty() ? "unknown" : map_frame_, level, message, values));
    diag_pub_->publish(array);
  }

  void fillCommonValues(std::map<std::string, std::string>& values,
                        const std_msgs::msg::Header& header) const {
    values["stamp"] = registration::formatStamp(header.stamp);
    values["source_frame"] = header.frame_id;
    values["map_frame"] = map_frame_;
    values["target_metadata_valid"] = target_metadata_valid_ ? "true" : "false";
    values["target_points"] = std::to_string(target_cloud_ ? target_cloud_->size() : 0);
    if (!target_metadata_valid_)
      values["target_error"] = target_metadata_error_;
  }

  void handleFailure(const std_msgs::msg::Header& header,
                     const pcl::PointCloud<pcl::PointXYZI>& finite_source,
                     const std::string& reason, double fitness, double coverage_ratio,
                     std::size_t source_points, double translation_jump, double rotation_jump,
                     const std::map<std::string, std::string>& common_values) {
    std::map<std::string, std::string> values = common_values;
    values["fitness"] = registration::formatDouble(fitness);
    values["coverage"] = registration::formatDouble(coverage_ratio);
    values["source_points"] = std::to_string(source_points);
    values["translation_jump_m"] = registration::formatDouble(translation_jump);
    values["rotation_jump_deg"] = registration::formatDouble(rotation_jump);
    values["fallback"] = "false";

    if (enable_fallback_ && has_previous_) {
      const rclcpp::Time stamp(header.stamp);
      const bool age_ok =
          fallback_max_age_ <= 0.0 || (stamp - last_success_stamp_).seconds() <= fallback_max_age_;
      if (fallback_frames_ < fallback_max_frames_ && age_ok) {
        publishCloud(finite_source, previous_transform_, header);
        publishPose(previous_transform_, header);
        ++fallback_frames_;
        values["fallback"] = "true";
        values["fallback_frame"] = std::to_string(fallback_frames_);
        publishDiagnostic(header, diagnostic_msgs::msg::DiagnosticStatus::WARN,
                          "FALLBACK:" + reason, values);
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000, "ICP 失败(%s)，有限回退第 %d 帧",
                             reason.c_str(), fallback_frames_);
        return;
      }
      values["fallback"] = "expired";
      publishDiagnostic(header, diagnostic_msgs::msg::DiagnosticStatus::ERROR,
                        "FALLBACK_EXPIRED:" + reason, values);
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 1000,
                            "ICP 失败(%s)，回退已失效，不发布配准点云", reason.c_str());
      return;
    }

    publishDiagnostic(header, diagnostic_msgs::msg::DiagnosticStatus::ERROR, reason, values);
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                         "ICP 失败(%s) fitness=%.6f coverage=%.3f，不发布配准点云", reason.c_str(),
                         fitness, coverage_ratio);
  }

  void cloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
    std_msgs::msg::Header header = msg->header;
    std::map<std::string, std::string> common;
    fillCommonValues(common, header);

    if (!target_metadata_valid_) {
      publishDiagnostic(header, diagnostic_msgs::msg::DiagnosticStatus::ERROR, "TARGET_INVALID",
                        common);
      return;
    }
    if (header.stamp.sec < 0 || header.stamp.nanosec >= 1000000000u) {
      publishDiagnostic(header, diagnostic_msgs::msg::DiagnosticStatus::ERROR, "INVALID_STAMP",
                        common);
      return;
    }
    if (header.frame_id.empty() ||
        (!expected_source_frame_.empty() && header.frame_id != expected_source_frame_)) {
      common["expected_source_frame"] = expected_source_frame_;
      publishDiagnostic(header, diagnostic_msgs::msg::DiagnosticStatus::ERROR, "FRAME_MISMATCH",
                        common);
      return;
    }

    const rclcpp::Time stamp(header.stamp);
    if (last_cloud_stamp_ && stamp < *last_cloud_stamp_) {
      has_previous_ = false;
      fallback_frames_ = 0;
      last_cloud_stamp_ = stamp;
      publishDiagnostic(header, diagnostic_msgs::msg::DiagnosticStatus::ERROR, "TIME_JUMP", common);
      return;
    }
    last_cloud_stamp_ = stamp;
    if (has_previous_ && max_pose_age_ > 0.0 &&
        (stamp - last_success_stamp_).seconds() > max_pose_age_) {
      has_previous_ = false;
      fallback_frames_ = 0;
      common["pose_reset"] = "stale";
    }

    if (msg->data.empty() || msg->width == 0 || msg->height == 0) {
      publishDiagnostic(header, diagnostic_msgs::msg::DiagnosticStatus::WARN, "EMPTY_CLOUD",
                        common);
      return;
    }

    pcl::PointCloud<pcl::PointXYZI>::Ptr source_xyzi(new pcl::PointCloud<pcl::PointXYZI>());
    pcl::fromROSMsg(*msg, *source_xyzi);
    pcl::PointCloud<pcl::PointXYZI>::Ptr finite(new pcl::PointCloud<pcl::PointXYZI>());
    finite->reserve(source_xyzi->size());
    for (const auto& point : source_xyzi->points) {
      if (pcl::isFinite(point))
        finite->push_back(point);
    }
    common["input_points"] = std::to_string(source_xyzi->size());
    common["finite_points"] = std::to_string(finite->size());
    if (finite->empty()) {
      publishDiagnostic(header, diagnostic_msgs::msg::DiagnosticStatus::WARN, "EMPTY_CLOUD",
                        common);
      return;
    }

    pcl::PointCloud<pcl::PointXYZ>::Ptr source_xyz(new pcl::PointCloud<pcl::PointXYZ>());
    pcl::copyPointCloud(*finite, *source_xyz);
    source_xyz = downsample(source_xyz, source_leaf_size_);
    if (source_xyz->size() < static_cast<std::size_t>(min_source_points_)) {
      common["source_points"] = std::to_string(source_xyz->size());
      publishDiagnostic(header, diagnostic_msgs::msg::DiagnosticStatus::WARN, "TOO_FEW_POINTS",
                        common);
      return;
    }

    Eigen::Matrix4f guess = initial_pose_;
    bool used_tf = false;
    if (use_tf_initial_guess_) {
      Eigen::Matrix4f tf_matrix;
      if (lookupTf(header.frame_id, header.stamp, tf_matrix)) {
        guess = tf_matrix;
        used_tf = true;
      } else if (require_tf_) {
        publishDiagnostic(header, diagnostic_msgs::msg::DiagnosticStatus::ERROR, "TF_MISSING",
                          common);
        return;
      }
    }
    if (!used_tf && use_previous_pose_ && has_previous_) {
      guess = previous_transform_;
    }
    common["tf_initial"] = used_tf ? "true" : "false";
    if (!guess.allFinite()) {
      publishDiagnostic(header, diagnostic_msgs::msg::DiagnosticStatus::ERROR, "INVALID_INITIAL",
                        common);
      return;
    }

    if (!target_published_) {
      sensor_msgs::msg::PointCloud2 target_msg;
      pcl::toROSMsg(*target_cloud_, target_msg);
      target_msg.header = header;
      if (!map_frame_.empty())
        target_msg.header.frame_id = map_frame_;
      target_pub_->publish(target_msg);
      target_published_ = true;
    }

    icp_.setInputSource(source_xyz);
    pcl::PointCloud<pcl::PointXYZ> aligned;
    icp_.align(aligned, guess);
    const Eigen::Matrix4f candidate = icp_.getFinalTransformation();
    const bool converged = icp_.hasConverged();
    // 非有限坐标不能送入 KdTree。PCL 的 getFitnessScore 比较的是平方距离。
    if (!candidate.allFinite()) {
      const double invalid = std::numeric_limits<double>::quiet_NaN();
      handleFailure(header, *finite, "NON_FINITE_TRANSFORM", invalid, invalid, source_xyz->size(),
                    invalid, invalid, common);
      return;
    }
    const double fitness =
        icp_.getFitnessScore(max_correspondence_distance_ * max_correspondence_distance_);
    const double coverage_ratio = coverage(*source_xyz, candidate);
    const Eigen::Matrix4f reference = has_previous_ ? previous_transform_ : guess;
    const double translation_jump = translationDistance(candidate, reference);
    const double rotation_jump = rotationAngleDegrees(candidate, reference);

    std::string failure;
    if (!converged) {
      failure = "NOT_CONVERGED";
    } else if (!std::isfinite(fitness) || fitness > fitness_threshold_) {
      failure = "FITNESS";
    } else if (!std::isfinite(coverage_ratio) || coverage_ratio < min_coverage_) {
      failure = "LOW_COVERAGE";
    } else if (translation_jump > max_translation_jump_) {
      failure = "POSE_JUMP_TRANSLATION";
    } else if (rotation_jump > max_rotation_jump_deg_) {
      failure = "POSE_JUMP_ROTATION";
    }

    if (!failure.empty()) {
      handleFailure(header, *finite, failure, fitness, coverage_ratio, source_xyz->size(),
                    translation_jump, rotation_jump, common);
      return;
    }

    previous_transform_ = candidate;
    has_previous_ = true;
    fallback_frames_ = 0;
    last_success_stamp_ = stamp;

    publishCloud(*finite, candidate, header);
    publishPose(candidate, header);

    std::map<std::string, std::string> values = common;
    values["fitness"] = registration::formatDouble(fitness);
    values["coverage"] = registration::formatDouble(coverage_ratio);
    values["source_points"] = std::to_string(source_xyz->size());
    values["translation_jump_m"] = registration::formatDouble(translation_jump);
    values["rotation_jump_deg"] = registration::formatDouble(rotation_jump);
    values["fallback"] = "false";
    values["tx"] = registration::formatDouble(candidate(0, 3));
    values["ty"] = registration::formatDouble(candidate(1, 3));
    values["tz"] = registration::formatDouble(candidate(2, 3));
    const Eigen::Quaternionf quaternion(candidate.block<3, 3>(0, 0));
    values["qx"] = registration::formatDouble(quaternion.x());
    values["qy"] = registration::formatDouble(quaternion.y());
    values["qz"] = registration::formatDouble(quaternion.z());
    values["qw"] = registration::formatDouble(quaternion.w());
    publishDiagnostic(header, diagnostic_msgs::msg::DiagnosticStatus::OK, "OK", values);

    RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 1000,
        "ICP OK frame='%s' -> '%s' fitness=%.6f coverage=%.3f src=%zu tf_initial=%s",
        header.frame_id.c_str(), map_frame_.c_str(), fitness, coverage_ratio, source_xyz->size(),
        used_tf ? "true" : "false");
  }

  std::string input_topic_, output_topic_, target_topic_, pose_topic_, diagnostics_topic_;
  std::string target_file_, target_metadata_path_, map_frame_, expected_source_frame_;
  bool use_tf_initial_guess_, require_tf_, use_previous_pose_;
  double tf_timeout_;
  int max_iterations_;
  double max_correspondence_distance_, target_leaf_size_, source_leaf_size_;
  double fitness_threshold_, coverage_distance_, min_coverage_;
  double max_translation_jump_, max_rotation_jump_deg_, max_pose_age_;
  bool enable_fallback_;
  int fallback_max_frames_;
  double fallback_max_age_;
  bool publish_pose_, require_target_metadata_, verify_target_hash_;
  int min_source_points_;

  Eigen::Matrix4f initial_pose_ = Eigen::Matrix4f::Identity();
  Eigen::Matrix4f previous_transform_ = Eigen::Matrix4f::Identity();
  bool has_previous_ = false;
  int fallback_frames_ = 0;
  rclcpp::Time last_success_stamp_{0, 0, RCL_ROS_TIME};
  std::optional<rclcpp::Time> last_cloud_stamp_;

  std::size_t target_raw_points_ = 0;
  bool target_metadata_valid_ = true;
  std::string target_metadata_error_;
  pcl::PointCloud<pcl::PointXYZ>::Ptr target_cloud_;
  pcl::search::KdTree<pcl::PointXYZ>::Ptr target_tree_;
  pcl::IterativeClosestPoint<pcl::PointXYZ, pcl::PointXYZ> icp_;
  bool target_published_ = false;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr target_pub_;
  rclcpp::Publisher<geometry_msgs::msg::TransformStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_pub_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<IcpNode>());
  } catch (const std::exception& error) {
    RCLCPP_FATAL(rclcpp::get_logger("icp"), "节点异常退出: %s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
