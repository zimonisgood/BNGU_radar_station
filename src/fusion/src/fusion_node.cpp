#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <opencv2/calib3d.hpp>
#include <radar_interfaces/msg/camera_detection_array.hpp>
#include <radar_interfaces/msg/target_position.hpp>
#include <radar_interfaces/msg/resolved_target_array.hpp>
#include <radar_interfaces/msg/track_array.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "association.hpp"

namespace radar_fusion {
using diagnostic_msgs::msg::DiagnosticArray;
using diagnostic_msgs::msg::DiagnosticStatus;
using radar_interfaces::msg::CameraDetection;
using radar_interfaces::msg::CameraDetectionArray;
using radar_interfaces::msg::ResolvedTarget;
using radar_interfaces::msg::ResolvedTargetArray;
using radar_interfaces::msg::TargetPosition;
using radar_interfaces::msg::Track;
using radar_interfaces::msg::TrackArray;
using sensor_msgs::msg::CameraInfo;
using SteadyClock = std::chrono::steady_clock;

constexpr std::size_t kCacheSize = 64;
constexpr double kMinOpticalDepthM = 0.1;
// The box distance gates a match. The center term breaks ties inside the box.
constexpr double kBoxDistanceWeight = 0.95;
constexpr double kCenterDistanceWeight = 0.05;
constexpr double kCenterDistanceCap = 0.99;
constexpr double kForbidden = std::numeric_limits<double>::infinity();

int64_t stamp_ns(const builtin_interfaces::msg::Time& stamp) {
  return static_cast<int64_t>(stamp.sec) * 1'000'000'000 + stamp.nanosec;
}

void add(DiagnosticStatus& status, const std::string& key, std::string value) {
  diagnostic_msgs::msg::KeyValue item;
  item.key = key;
  item.value = std::move(value);
  status.values.push_back(std::move(item));
}

template <typename T>
void append(std::deque<T>& cache, T value) {
  cache.push_back(std::move(value));
  if (cache.size() > kCacheSize) {
    cache.pop_front();
  }
}

struct PendingCamera {
  CameraDetectionArray::ConstSharedPtr frame;
  SteadyClock::time_point arrived;
};

struct Identity {
  std::string label;
  int64_t stamp;
};

struct ProjectedTrack {
  const Track& track;
  geometry_msgs::msg::Point position;
  cv::Point2d pixel;
  double gate;
};

struct Match {
  const ProjectedTrack& candidate;
  const CameraDetection& detection;
  double cost;
};

class FusionNode : public rclcpp::Node {
 public:
  FusionNode() : Node("fusion_node"), tf_(get_clock()), listener_(tf_) {
    field_ = declare_parameter<std::string>("field_frame", "field");
    tolerance_ = duration_parameter("max_pair_delta_ms", 60.0);
    wait_ = std::chrono::nanoseconds(duration_parameter("wait_for_radar_ms", 250.0));
    max_age_ = duration_parameter("max_sensor_age_ms", 700.0);
    distorted_ = declare_parameter("image_is_distorted", true);
    min_pixel_gate_ = declare_parameter("min_pixel_gate", 32.0);
    gate_radius_ = declare_parameter("pixel_gate_radius_m", 0.55);
    ground_gate_ = declare_parameter("max_ground_distance_m", 1.2);
    const double identity_hold = declare_parameter("identity_hold_s", 1.0);
    if (!std::isfinite(identity_hold) || identity_hold < 0.0 || identity_hold > 60.0 ||
        !std::isfinite(min_pixel_gate_) || min_pixel_gate_ <= 0.0 || !std::isfinite(gate_radius_) ||
        gate_radius_ <= 0.0 || !std::isfinite(ground_gate_) || ground_gate_ <= 0.0) {
      throw std::invalid_argument("Invalid association gate parameter");
    }
    identity_ttl_ = static_cast<int64_t>(identity_hold * 1e9);

    fused_ = create_publisher<TargetPosition>("/target/fused", 10);
    fused_array_ = create_publisher<ResolvedTargetArray>("/target/fused_array", 10);
    diagnostics_ = create_publisher<DiagnosticArray>("/fusion/association", 10);
    const auto qos = rclcpp::SensorDataQoS().keep_last(kCacheSize);
    tracks_sub_ = create_subscription<TrackArray>(
        "/tracking/tracks", qos, [this](TrackArray::ConstSharedPtr message) {
          update_clock();
          const auto stamp = stamp_ns(message->header.stamp);
          if (stamp > last_track_ && stamp - last_clock_ <= tolerance_ &&
              message->header.frame_id == field_) {
            last_track_ = stamp;
            append(tracks_, std::move(message));
          }
        });
    camera_sub_ = create_subscription<CameraDetectionArray>(
        "/camera/detections", qos, [this](CameraDetectionArray::ConstSharedPtr message) {
          update_clock();
          const auto stamp = stamp_ns(message->header.stamp);
          if (stamp - last_clock_ > tolerance_) {
            publish_invalid(*message, "STALE_OR_FUTURE_CAMERA");
            return;
          }
          if (stamp <= last_camera_) {
            return;
          }
          last_camera_ = stamp;
          append(pending_, PendingCamera{std::move(message), SteadyClock::now()});
        });
    info_sub_ = create_subscription<CameraInfo>("/camera/camera_info", qos,
                                                [this](CameraInfo::ConstSharedPtr message) {
                                                  update_clock();
                                                  append(info_, std::move(message));
                                                });
    timer_ = create_wall_timer(std::chrono::milliseconds(5), [this]() { drain(); });
  }

 private:
  int64_t duration_parameter(const std::string& name, double fallback) {
    const auto ms = declare_parameter(name, fallback);
    if (!std::isfinite(ms) || ms <= 0.0 || ms > 10'000.0) {
      throw std::invalid_argument("Invalid duration: " + name);
    }
    return static_cast<int64_t>(ms * 1e6);
  }

  void update_clock() {
    const auto now = get_clock()->now().nanoseconds();
    if (now < last_clock_) {
      tracks_.clear();
      info_.clear();
      pending_.clear();
      identities_.clear();
      last_camera_ = last_track_ = consumed_track_ = 0;
    }
    last_clock_ = now;
  }

  void drain() {
    update_clock();
    while (!pending_.empty()) {
      const auto& pending = pending_.front();
      const auto stamp = stamp_ns(pending.frame->header.stamp);
      const bool expired = SteadyClock::now() - pending.arrived >= wait_;
      if (!expired && !pending.frame->detections.empty() &&
          (last_track_ < stamp || !camera_info(*pending.frame))) {
        return;
      }

      const auto frame = pending.frame;
      pending_.pop_front();
      if (last_clock_ - stamp > max_age_ || stamp - last_clock_ > tolerance_) {
        publish_invalid(*frame, "STALE_OR_FUTURE_CAMERA");
      } else if (frame->detections.empty()) {
        publish_invalid(*frame, "NO_CAMERA_DETECTION");
      } else {
        associate(*frame, stamp);
      }
    }
  }

  const TrackArray* nearest_tracks(int64_t time) const {
    const TrackArray* nearest = nullptr;
    auto offset = tolerance_ + 1;
    for (const auto& msg : tracks_) {
      const auto stamp = stamp_ns(msg->header.stamp);
      const auto delta = std::abs(stamp - time);
      if (stamp > consumed_track_ && delta < offset && last_clock_ - stamp <= max_age_ &&
          stamp - last_clock_ <= tolerance_) {
        nearest = msg.get();
        offset = delta;
      }
    }
    return nearest;
  }

  const CameraInfo* camera_info(const CameraDetectionArray& frame) const {
    const CameraInfo* fixed = nullptr;
    for (auto it = info_.rbegin(); it != info_.rend(); ++it) {
      const auto& info = **it;
      if (info.header.frame_id == frame.header.frame_id && info.width > 0 && info.height > 0 &&
          std::all_of(info.k.begin(), info.k.end(), [](double v) { return std::isfinite(v); }) &&
          info.k[0] > 1e-6 && info.k[4] > 1e-6 && info.k[2] >= 0 && info.k[2] <= info.width &&
          info.k[5] >= 0 && info.k[5] <= info.height && info.k[6] == 0 && info.k[7] == 0 &&
          info.k[8] == 1) {
        if (info.header.stamp == frame.header.stamp)
          return &info;
        if (!fixed && stamp_ns(info.header.stamp) == 0)
          fixed = &info;
      }
    }
    return fixed;
  }

  double cost(const ProjectedTrack& candidate, const CameraDetection& detection,
              int64_t stamp) const {
    const auto& [track, position, projected, gate] = candidate;
    if ((detection.team != "R" && detection.team != "B") || detection.robot_id <= 0 ||
        detection.robot_id > 7 ||
        detection.class_name != detection.team + std::to_string(detection.robot_id) ||
        !(detection.confidence >= 0 && detection.confidence <= 1) ||
        !std::isfinite(detection.x_min) || !std::isfinite(detection.y_min) ||
        !std::isfinite(detection.x_max) || !std::isfinite(detection.y_max) ||
        detection.x_min >= detection.x_max || detection.y_min >= detection.y_max) {
      return kForbidden;
    }
    const auto identity = identities_.find(track.id);
    if (identity != identities_.end() && stamp - identity->second.stamp <= identity_ttl_ &&
        identity->second.label != detection.class_name) {
      return kForbidden;
    }
    if (detection.has_field_position) {
      const auto ground_distance = std::hypot(position.x - detection.field_position.x,
                                              position.y - detection.field_position.y);
      if (!std::isfinite(ground_distance) || ground_distance >= ground_gate_) {
        return kForbidden;
      }
    }

    if (!(track.confidence >= 0 && track.confidence <= 1)) {
      return kForbidden;
    }

    // The box covers armor, while the radar centroid may land on the chassis.
    // Use distance to the armor box with a depth-scaled allowance for that offset.
    const auto dx = std::max({detection.x_min - projected.x, projected.x - detection.x_max, 0.0});
    const auto dy = std::max({detection.y_min - projected.y, projected.y - detection.y_max, 0.0});
    const auto distance = std::hypot(dx, dy);
    if (!std::isfinite(distance) || distance >= gate) {
      return kForbidden;
    }
    const auto cx = (detection.x_min + detection.x_max) * 0.5;
    const auto cy = (detection.y_min + detection.y_max) * 0.5;
    return kBoxDistanceWeight * distance / gate +
           kCenterDistanceWeight *
               std::min(kCenterDistanceCap, std::hypot(projected.x - cx, projected.y - cy) / gate);
  }

  static bool valid_distortion(const CameraInfo& info) {
    const auto& model = info.distortion_model;
    const auto& d = info.d;
    return (model.empty() || model == "plumb_bob" || model == "rational_polynomial") &&
           (d.empty() || d.size() == 4 || d.size() == 5 || d.size() == 8 || d.size() == 12 ||
            d.size() == 14) &&
           std::all_of(d.begin(), d.end(), [](double value) { return std::isfinite(value); });
  }

  std::vector<ProjectedTrack> project_tracks(
      const TrackArray& scan, const CameraInfo& intrinsics,
      const geometry_msgs::msg::TransformStamped& optical_from_field, double dt) const {
    const cv::Matx33d k(intrinsics.k.data());
    const cv::Mat distortion = distorted_ ? cv::Mat(intrinsics.d) : cv::Mat();
    std::vector<ProjectedTrack> candidates;
    candidates.reserve(scan.tracks.size());
    for (const auto& track : scan.tracks) {
      if (track.status != "STATIONARY" && track.status != "DYNAMIC" && track.status != "COASTING") {
        continue;
      }
      auto position = track.pose.pose.position;
      position.x += track.twist.twist.linear.x * dt;
      position.y += track.twist.twist.linear.y * dt;
      position.z += track.twist.twist.linear.z * dt;
      geometry_msgs::msg::PointStamped point, optical;
      point.header = scan.header;
      point.point = position;
      tf2::doTransform(point, optical, optical_from_field);
      if (!std::isfinite(optical.point.x) || !std::isfinite(optical.point.y) ||
          !std::isfinite(optical.point.z) || optical.point.z <= kMinOpticalDepthM) {
        continue;
      }

      std::vector<cv::Point2d> projected;
      cv::projectPoints(
          std::vector<cv::Point3d>{{optical.point.x, optical.point.y, optical.point.z}},
          cv::Vec3d{}, cv::Vec3d{}, k, distortion, projected);
      const auto pixel = projected.front();
      if (!std::isfinite(pixel.x) || !std::isfinite(pixel.y) || pixel.x < 0 || pixel.y < 0 ||
          pixel.x >= intrinsics.width || pixel.y >= intrinsics.height) {
        continue;
      }

      const auto gate = std::max(min_pixel_gate_, k(0, 0) * gate_radius_ / optical.point.z);
      candidates.push_back({track, position, pixel, gate});
    }
    return candidates;
  }

  std::vector<Match> match_tracks(const std::vector<ProjectedTrack>& candidates,
                                  const CameraDetectionArray& frame, int64_t camera_stamp) const {
    std::vector<std::vector<double>> costs;
    costs.reserve(candidates.size());
    for (const auto& candidate : candidates) {
      auto& row = costs.emplace_back();
      row.reserve(frame.detections.size());
      for (const auto& detection : frame.detections) {
        row.push_back(cost(candidate, detection, camera_stamp));
      }
    }

    const auto columns = assign(costs);
    std::vector<Match> matches;
    for (std::size_t i = 0; i < columns.size(); ++i) {
      const auto column = columns[i];
      if (column >= 0) {
        matches.push_back({candidates[i], frame.detections[column], costs[i][column]});
      }
    }
    return matches;
  }

  void update_identities(const std::vector<Match>& matches, int64_t camera_stamp) {
    for (auto it = identities_.begin(); it != identities_.end();) {
      if (camera_stamp - it->second.stamp > identity_ttl_) {
        it = identities_.erase(it);
      } else {
        ++it;
      }
    }
    for (const auto& match : matches) {
      identities_[match.candidate.track.id] = Identity{match.detection.class_name, camera_stamp};
    }
  }

  static DiagnosticStatus match_status(const Match& match, int64_t camera_stamp,
                                       int64_t radar_stamp) {
    const double dt = (camera_stamp - radar_stamp) * 1e-9;
    DiagnosticStatus status;
    status.name = "fusion/association";
    status.level = DiagnosticStatus::OK;
    status.message = "MATCHED";
    add(status, "track_id", std::to_string(match.candidate.track.id));
    add(status, "class_name", match.detection.class_name);
    add(status, "camera_stamp_ns", std::to_string(camera_stamp));
    add(status, "radar_stamp_ns", std::to_string(radar_stamp));
    add(status, "delta_ms", std::to_string(dt * 1000));
    add(status, "cost", std::to_string(match.cost));
    add(status, "radar_state", match.candidate.track.status);
    return status;
  }

  ResolvedTarget resolve_target(const CameraDetectionArray& frame, const Match& match) const {
    const auto& track = match.candidate.track;
    const auto& detection = match.detection;
    ResolvedTarget item;
    item.target = target(frame);
    item.target.valid = true;
    item.target.track_id = track.id;
    item.target.status = track.status;
    item.target.confidence = std::min(track.confidence, detection.confidence);
    item.target.pose = track.pose;
    item.target.pose.pose.position = match.candidate.position;
    item.target.twist = track.twist;
    item.identity_valid = true;
    item.team = detection.team;
    item.robot_id = static_cast<uint8_t>(detection.robot_id);
    item.identity_confidence = detection.confidence;
    item.identity_stamp = frame.header.stamp;
    return item;
  }

  void publish_matches(const CameraDetectionArray& frame, const std::vector<Match>& matches,
                       int64_t camera_stamp, int64_t radar_stamp) {
    if (matches.empty()) {
      publish_invalid(frame, "NO_GATED_MATCH");
      return;
    }
    DiagnosticArray report;
    report.header = frame.header;
    TargetPosition best = target(frame);
    ResolvedTargetArray resolved;
    resolved.header = best.header;
    for (const auto& match : matches) {
      report.status.push_back(match_status(match, camera_stamp, radar_stamp));
      auto item = resolve_target(frame, match);
      if (!best.valid || item.target.confidence > best.confidence) {
        best = item.target;
      }
      resolved.targets.push_back(std::move(item));
    }

    consumed_track_ = radar_stamp;
    diagnostics_->publish(report);
    fused_->publish(best);
    fused_array_->publish(resolved);
  }

  void associate(const CameraDetectionArray& frame, int64_t camera_stamp) {
    const auto* scan = nearest_tracks(camera_stamp);
    if (!scan) {
      publish_invalid(frame, "NO_TIME_MATCH");
      return;
    }
    const auto* intrinsics = camera_info(frame);
    if (!intrinsics) {
      publish_invalid(frame, "NO_CAMERA_INFO");
      return;
    }
    if (!valid_distortion(*intrinsics)) {
      publish_invalid(frame, "INVALID_DISTORTION");
      return;
    }

    geometry_msgs::msg::TransformStamped optical_from_field;
    try {
      optical_from_field =
          tf_.lookupTransform(frame.header.frame_id, field_,
                              rclcpp::Time(frame.header.stamp, get_clock()->get_clock_type()));
    } catch (const tf2::TransformException&) {
      publish_invalid(frame, "NO_OPTICAL_TF");
      return;
    }

    const auto radar_stamp = stamp_ns(scan->header.stamp);
    const double dt = (camera_stamp - radar_stamp) * 1e-9;
    const auto candidates = project_tracks(*scan, *intrinsics, optical_from_field, dt);
    const auto matches = match_tracks(candidates, frame, camera_stamp);
    update_identities(matches, camera_stamp);
    publish_matches(frame, matches, camera_stamp, radar_stamp);
  }

  TargetPosition target(const CameraDetectionArray& frame) const {
    TargetPosition output;
    output.header = frame.header;
    output.header.frame_id = field_;
    output.status = "NONE";
    output.source = "fused";
    output.pose.pose.orientation.w = 1.0;
    return output;
  }

  void publish_invalid(const CameraDetectionArray& frame, const std::string& reason) {
    DiagnosticArray report;
    report.header = frame.header;
    auto& status = report.status.emplace_back();
    status.name = "fusion/association";
    status.level = DiagnosticStatus::WARN;
    status.message = reason;
    diagnostics_->publish(report);
    const auto invalid = target(frame);
    fused_->publish(invalid);
    ResolvedTargetArray empty;
    empty.header = invalid.header;
    fused_array_->publish(empty);
  }

  std::string field_;
  int64_t tolerance_, max_age_, identity_ttl_;
  std::chrono::nanoseconds wait_;
  bool distorted_;
  double min_pixel_gate_, gate_radius_, ground_gate_;
  int64_t last_clock_{0}, last_camera_{0}, last_track_{0}, consumed_track_{0};
  tf2_ros::Buffer tf_;
  tf2_ros::TransformListener listener_;
  std::deque<TrackArray::ConstSharedPtr> tracks_;
  std::deque<CameraInfo::ConstSharedPtr> info_;
  std::deque<PendingCamera> pending_;
  std::unordered_map<uint32_t, Identity> identities_;
  rclcpp::Publisher<TargetPosition>::SharedPtr fused_;
  rclcpp::Publisher<ResolvedTargetArray>::SharedPtr fused_array_;
  rclcpp::Publisher<DiagnosticArray>::SharedPtr diagnostics_;
  rclcpp::Subscription<TrackArray>::SharedPtr tracks_sub_;
  rclcpp::Subscription<CameraDetectionArray>::SharedPtr camera_sub_;
  rclcpp::Subscription<CameraInfo>::SharedPtr info_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace radar_fusion

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<radar_fusion::FusionNode>());
  rclcpp::shutdown();
  return 0;
}
