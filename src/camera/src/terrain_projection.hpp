#pragma once
#include <fstream>
#include <limits>
#include "frame_processing.hpp"

namespace camera {
// 二进制 STL 已烘焙在 field 米制坐标系，只作固定地形的射线求交。
class TerrainProjection {
 public:
  explicit TerrainProjection(const std::string& path) {
    if (path.empty()) return;
    std::ifstream file(path, std::ios::binary);
    file.seekg(80);
    uint32_t count = 0;
    file.read(reinterpret_cast<char*>(&count), 4);
    if (!file || count > 2000000) throw std::runtime_error("Invalid terrain STL: " + path);
    triangles_.reserve(count);
    for (uint32_t i = 0; i < count; ++i) {
      float values[12];
      uint16_t attribute;
      file.read(reinterpret_cast<char*>(values), sizeof(values));
      file.read(reinterpret_cast<char*>(&attribute), 2);
      if (!file) throw std::runtime_error("Truncated terrain STL: " + path);
      triangles_.push_back({cv::Vec3d(values[3],values[4],values[5]),
                            cv::Vec3d(values[6],values[7],values[8]),
                            cv::Vec3d(values[9],values[10],values[11])});
    }
  }
  bool enabled() const { return !triangles_.empty(); }
  radar::ProjectionResult project(const RawDetection& raw, const FrameGeometry& geometry,
                                  const CameraOptions& options) const {
    radar::ProjectionResult result;
    result.status = geometry.status;
    result.detail = geometry.detail;
    if (geometry.status != Status::OK) return result;
    const auto& box = raw.ground_box;
    const auto& intrinsics = geometry.intrinsics;
    cv::Point2d pixel(std::min(box.x + .5*box.width, intrinsics.width-1e-6),
                     std::min(box.y + (1+options.ground_contact_offset_ratio)*box.height,
                              intrinsics.height-1e-6));
    if (!options.ground_roi.Contains(pixel, {intrinsics.width,intrinsics.height})) {
      result.status=Status::OUT_OF_ROI;
      return result;
    }
    cv::Vec3d ray;
    if (!radar::UndistortPixel(intrinsics,pixel,&ray,&result.detail)) {
      result.status=Status::NUMERICAL_ERROR;
      return result;
    }
    const auto& tf=geometry.target_from_camera;
    cv::Vec3d origin(tf(0,3),tf(1,3),tf(2,3));
    cv::Vec3d direction;
    for(int i=0;i<3;++i) direction[i]=tf(i,0)*ray[0]+tf(i,1)*ray[1]+tf(i,2)*ray[2];
    direction/=cv::norm(direction);
    double closest=options.ground_max_range_m;
    bool hit=false;
    for(const auto& t:triangles_) {
      const auto edge=t[1]-t[0], other=t[2]-t[0], cross=direction.cross(other);
      const double determinant=edge.dot(cross);
      if(std::abs(determinant)<1e-10) continue;
      const auto offset=origin-t[0];
      const double u=offset.dot(cross)/determinant;
      if(u<0 || u>1) continue;
      const auto q=offset.cross(edge);
      const double v=direction.dot(q)/determinant;
      if(v<0 || u+v>1) continue;
      const double distance=other.dot(q)/determinant;
      if(distance>=options.ground_min_range_m && distance<closest) {
        closest=distance;
        hit=true;
      }
    }
    result.status=hit?Status::OK:Status::OUT_OF_RANGE;
    result.ok=hit;
    if(hit) result.point=cv::Point3d(origin+direction*closest);
    return result;
  }
 private:
  std::vector<std::array<cv::Vec3d,3>> triangles_;
};
} // namespace camera
