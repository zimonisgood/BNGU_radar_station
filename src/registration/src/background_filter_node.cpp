// Static-background occupancy filter with explicit map frame and memory budget.
//
// The prior PCD and the ICP output must be in the same map frame.  The grid is
// built once at startup; a configurable voxel budget prevents accidental
// multi-gigabyte allocations. A wrong frame is rejected without publishing.
// A valid frame with no finite points produces an empty cloud.

#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Core>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <pcl/common/point_tests.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>

#include "registration/diagnostics.hpp"
#include "registration/map_metadata.hpp"

class BackgroundFilterNode : public rclcpp::Node {
 public:
  BackgroundFilterNode() : Node("background_filter") {
    input_topic_ = declare_parameter<std::string>("input_topic", "/registration/icp");
    foreground_topic_ =
        declare_parameter<std::string>("foreground_topic", "/registration/foreground");
    background_topic_ =
        declare_parameter<std::string>("background_topic", "/registration/background");
    diagnostics_topic_ =
        declare_parameter<std::string>("diagnostics_topic", "/registration/background_diagnostics");
    prior_file_ = declare_parameter<std::string>("prior_file", "");
    prior_metadata_path_ = declare_parameter<std::string>("prior_metadata", "");
    map_frame_ = declare_parameter<std::string>("map_frame", "");

    voxel_size_ = declare_parameter<double>("voxel_size", 0.1);
    dilation_ = declare_parameter<int>("dilation", 1);
    min_points_per_voxel_ = declare_parameter<int>("min_points_per_voxel", 1);
    publish_background_ = declare_parameter<bool>("publish_background", true);
    max_voxels_ = declare_parameter<int64_t>("max_voxels", 20'000'000);
    max_memory_mb_ = declare_parameter<double>("max_memory_mb", 256.0);
    max_prior_points_ = declare_parameter<int64_t>("max_prior_points", 5'000'000);
    require_prior_metadata_ = declare_parameter<bool>("require_prior_metadata", false);
    verify_prior_hash_ = declare_parameter<bool>("verify_prior_hash", true);

    if (!std::isfinite(voxel_size_) || voxel_size_ <= 0.0) {
      throw std::invalid_argument("voxel_size must be > 0");
    }
    if (dilation_ < 0 || min_points_per_voxel_ < 1 ||
        min_points_per_voxel_ > std::numeric_limits<uint16_t>::max()) {
      throw std::invalid_argument("invalid dilation or min_points_per_voxel");
    }
    if (max_voxels_ <= 0 || !std::isfinite(max_memory_mb_) || max_memory_mb_ <= 0.0 ||
        max_prior_points_ <= 0) {
      throw std::invalid_argument("memory budgets must be positive");
    }

    buildOccupancyGrid(prior_file_);

    const rclcpp::QoS qos = rclcpp::QoS(10);
    fg_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(foreground_topic_, qos);
    if (publish_background_) {
      bg_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>(background_topic_, qos);
    }
    diag_pub_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>(diagnostics_topic_, qos);
    sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        input_topic_, qos,
        std::bind(&BackgroundFilterNode::cloudCallback, this, std::placeholders::_1));

    RCLCPP_INFO(get_logger(),
                "背景过滤已启动: 订阅=%s 前景=%s map_frame='%s' | voxel=%.3fm dilation=%d "
                "max_voxels=%ld max_memory=%.1fMB",
                input_topic_.c_str(), foreground_topic_.c_str(), map_frame_.c_str(), voxel_size_,
                dilation_, static_cast<long>(max_voxels_), max_memory_mb_);
  }

 private:
  Eigen::Vector3i toIndex(float x, float y, float z) const {
    const Eigen::Vector3d cell = (Eigen::Vector3d(x, y, z) - origin_) * inv_voxel_;
    if ((cell.array() < 0).any() || (cell.array() >= dims_.cast<double>().array()).any()) {
      return Eigen::Vector3i::Constant(-1);
    }
    return cell.cast<int>();
  }

  bool inside(const Eigen::Vector3i& index) const {
    return index.x() >= 0 && index.y() >= 0 && index.z() >= 0 && index.x() < dims_.x() &&
           index.y() < dims_.y() && index.z() < dims_.z();
  }

  std::size_t flatten(const Eigen::Vector3i& index) const {
    return (static_cast<std::size_t>(index.z()) * dims_.y() + index.y()) * dims_.x() + index.x();
  }

  void buildOccupancyGrid(const std::string& path) {
    pcl::PointCloud<pcl::PointXYZ> prior;
    if (path.empty() || pcl::io::loadPCDFile<pcl::PointXYZ>(path, prior) < 0 || prior.empty()) {
      throw std::runtime_error("prior cloud is empty or could not be loaded");
    }
    if (static_cast<int64_t>(prior.size()) > max_prior_points_) {
      throw std::runtime_error("prior point count " + std::to_string(prior.size()) +
                               " exceeds max_prior_points=" + std::to_string(max_prior_points_));
    }
    const auto error =
        registration::validateMapMetadata(prior_metadata_path_, path, prior.size(), map_frame_,
                                          require_prior_metadata_, verify_prior_hash_);
    if (!error.empty())
      throw std::runtime_error(error);

    Eigen::Vector3f min_pt(std::numeric_limits<float>::max(), std::numeric_limits<float>::max(),
                           std::numeric_limits<float>::max());
    Eigen::Vector3f max_pt = -min_pt;
    std::size_t valid = 0;
    for (const auto& point : prior.points) {
      if (!pcl::isFinite(point))
        continue;
      min_pt = min_pt.cwiseMin(point.getVector3fMap());
      max_pt = max_pt.cwiseMax(point.getVector3fMap());
      ++valid;
    }
    if (valid == 0) {
      throw std::runtime_error("prior cloud has no finite points");
    }

    // 在转为整数和相乘前逐轴检查，避免异常地图或分辨率导致溢出。
    const double margin = (dilation_ + 1.0) * voxel_size_;
    origin_ = min_pt.cast<double>().array() - margin;
    inv_voxel_ = 1.0 / voxel_size_;
    std::size_t total = 1;
    for (int axis = 0; axis < 3; ++axis) {
      const double cells = std::ceil((max_pt[axis] + margin - origin_[axis]) * inv_voxel_) + 1;
      if (!std::isfinite(cells) || cells < 1 || cells > std::numeric_limits<int>::max() ||
          cells > static_cast<std::size_t>(max_voxels_) / total) {
        throw std::runtime_error("occupancy grid exceeds budget: check voxel_size and map bounds");
      }
      dims_[axis] = static_cast<int>(cells);
      total *= dims_[axis];
    }
    const double peak_mb =
        (static_cast<double>(total) * (sizeof(uint16_t) + sizeof(uint8_t) + sizeof(uint8_t)) +
         static_cast<double>(prior.size()) * sizeof(pcl::PointXYZ)) /
        1048576.0;
    if (peak_mb > max_memory_mb_) {
      throw std::runtime_error("occupancy grid exceeds budget: dims=" + std::to_string(dims_.x()) +
                               "x" + std::to_string(dims_.y()) + "x" + std::to_string(dims_.z()) +
                               " total=" + std::to_string(total) +
                               " estimated_peak=" + std::to_string(peak_mb) +
                               "MB limits max_voxels=" + std::to_string(max_voxels_) +
                               " max_memory_mb=" + std::to_string(max_memory_mb_));
    }

    std::vector<uint16_t> counts(total, 0);
    for (const auto& point : prior.points) {
      if (!pcl::isFinite(point))
        continue;
      const Eigen::Vector3i index = toIndex(point.x, point.y, point.z);
      if (!inside(index))
        continue;
      uint16_t& count = counts[flatten(index)];
      if (count < std::numeric_limits<uint16_t>::max())
        ++count;
    }

    std::vector<uint8_t> raw(total, 0);
    std::size_t raw_occupied = 0;
    for (std::size_t i = 0; i < total; ++i) {
      if (counts[i] >= static_cast<uint16_t>(min_points_per_voxel_)) {
        raw[i] = 1;
        ++raw_occupied;
      }
    }
    counts.clear();
    counts.shrink_to_fit();

    occupied_.assign(total, 0);
    if (dilation_ == 0) {
      occupied_.swap(raw);
    } else {
      for (int z = 0; z < dims_.z(); ++z) {
        for (int y = 0; y < dims_.y(); ++y) {
          for (int x = 0; x < dims_.x(); ++x) {
            if (!raw[flatten(Eigen::Vector3i(x, y, z))])
              continue;
            for (int dz = -dilation_; dz <= dilation_; ++dz) {
              for (int dy = -dilation_; dy <= dilation_; ++dy) {
                for (int dx = -dilation_; dx <= dilation_; ++dx) {
                  const Eigen::Vector3i neighbor(x + dx, y + dy, z + dz);
                  if (inside(neighbor))
                    occupied_[flatten(neighbor)] = 1;
                }
              }
            }
          }
        }
      }
    }

    std::size_t dilated_occupied = 0;
    for (const auto value : occupied_)
      dilated_occupied += value;
    RCLCPP_INFO(get_logger(),
                "先验占据栅格构建完成: %zu 个点 -> 栅格 %dx%dx%d (%zu 体素, 估计峰值 %.1f MB) | "
                "占据 %zu -> 膨胀后 %zu | 原点=(%.2f, %.2f, %.2f)",
                valid, dims_.x(), dims_.y(), dims_.z(), total, peak_mb, raw_occupied,
                dilated_occupied, origin_.x(), origin_.y(), origin_.z());
  }

  void publishEmpty(const std_msgs::msg::Header& header) {
    sensor_msgs::msg::PointCloud2 empty;
    pcl::toROSMsg(pcl::PointCloud<pcl::PointXYZI>{}, empty);
    empty.header = header;
    fg_pub_->publish(empty);
    if (publish_background_)
      bg_pub_->publish(empty);
  }

  void publishDiagnostic(const std_msgs::msg::Header& header, uint8_t level,
                         const std::string& message,
                         const std::map<std::string, std::string>& values) {
    diagnostic_msgs::msg::DiagnosticArray array;
    array.header = header;
    if (!map_frame_.empty())
      array.header.frame_id = map_frame_;
    array.status.push_back(registration::makeDiagnosticStatus(
        "registration/background_filter", map_frame_.empty() ? "unknown" : map_frame_, level,
        message, values));
    diag_pub_->publish(array);
  }

  void cloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
    std_msgs::msg::Header header = msg->header;
    std::map<std::string, std::string> values;
    values["stamp"] = registration::formatStamp(header.stamp);
    values["source_frame"] = header.frame_id;
    values["map_frame"] = map_frame_;
    values["prior_metadata_valid"] = "true";

    if (!map_frame_.empty() && header.frame_id != map_frame_) {
      publishDiagnostic(header, diagnostic_msgs::msg::DiagnosticStatus::ERROR, "FRAME_MISMATCH",
                        values);
      return;
    }
    if (msg->data.empty() || msg->width == 0 || msg->height == 0) {
      publishEmpty(header);
      publishDiagnostic(header, diagnostic_msgs::msg::DiagnosticStatus::WARN, "EMPTY_CLOUD",
                        values);
      return;
    }

    pcl::PointCloud<pcl::PointXYZI> cloud;
    pcl::fromROSMsg(*msg, cloud);
    if (cloud.empty()) {
      publishEmpty(header);
      publishDiagnostic(header, diagnostic_msgs::msg::DiagnosticStatus::WARN, "EMPTY_CLOUD",
                        values);
      return;
    }

    pcl::PointCloud<pcl::PointXYZI> foreground;
    pcl::PointCloud<pcl::PointXYZI> background;
    foreground.reserve(cloud.size());
    if (publish_background_)
      background.reserve(cloud.size());
    std::size_t finite = 0;
    for (const auto& point : cloud.points) {
      if (!pcl::isFinite(point))
        continue;
      ++finite;
      const Eigen::Vector3i index = toIndex(point.x, point.y, point.z);
      const bool is_background = inside(index) && occupied_[flatten(index)];
      if (is_background) {
        if (publish_background_)
          background.push_back(point);
      } else {
        foreground.push_back(point);
      }
    }

    if (finite == 0) {
      publishEmpty(header);
      values["input_points"] = std::to_string(cloud.size());
      publishDiagnostic(header, diagnostic_msgs::msg::DiagnosticStatus::WARN, "ALL_NAN", values);
      return;
    }

    sensor_msgs::msg::PointCloud2 foreground_msg;
    pcl::toROSMsg(foreground, foreground_msg);
    foreground_msg.header = header;
    if (!map_frame_.empty())
      foreground_msg.header.frame_id = map_frame_;
    fg_pub_->publish(foreground_msg);

    if (publish_background_) {
      sensor_msgs::msg::PointCloud2 background_msg;
      pcl::toROSMsg(background, background_msg);
      background_msg.header = header;
      if (!map_frame_.empty())
        background_msg.header.frame_id = map_frame_;
      bg_pub_->publish(background_msg);
    }

    values["input_points"] = std::to_string(cloud.size());
    values["finite_points"] = std::to_string(finite);
    values["foreground_points"] = std::to_string(foreground.size());
    values["background_points"] = std::to_string(finite - foreground.size());
    values["foreground_ratio"] = registration::formatDouble(static_cast<double>(foreground.size()) /
                                                            static_cast<double>(finite));
    publishDiagnostic(header, diagnostic_msgs::msg::DiagnosticStatus::OK, "OK", values);

    RCLCPP_INFO_THROTTLE(
        get_logger(), *get_clock(), 2000, "背景过滤 | 输入 %zu (有限 %zu) -> 前景 %zu (%.1f%%)",
        cloud.size(), finite, foreground.size(),
        100.0 * static_cast<double>(foreground.size()) / static_cast<double>(finite));
  }

  std::string input_topic_, foreground_topic_, background_topic_, diagnostics_topic_;
  std::string prior_file_, prior_metadata_path_, map_frame_;
  double voxel_size_;
  int dilation_;
  int min_points_per_voxel_;
  bool publish_background_;
  int64_t max_voxels_;
  double max_memory_mb_;
  int64_t max_prior_points_;
  bool require_prior_metadata_, verify_prior_hash_;

  Eigen::Vector3d origin_;
  Eigen::Vector3i dims_;
  double inv_voxel_ = 0.0;
  std::vector<uint8_t> occupied_;

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr fg_pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr bg_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diag_pub_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<BackgroundFilterNode>());
  } catch (const std::exception& error) {
    RCLCPP_FATAL(rclcpp::get_logger("background_filter"), "节点异常退出: %s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
