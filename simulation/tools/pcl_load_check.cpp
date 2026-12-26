// Verify that a reference PCD loads with PCL and contains finite XYZI points.
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>

#include <cmath>
#include <iostream>
#include <limits>

int main(int argc, char** argv) {
  if (argc != 2) {
    std::cerr << "usage: pcl_load_check <file.pcd>\n";
    return 2;
  }
  pcl::PointCloud<pcl::PointXYZI> cloud;
  if (pcl::io::loadPCDFile(argv[1], cloud) < 0) {
    std::cerr << "PCL failed to load " << argv[1] << "\n";
    return 3;
  }
  std::size_t finite = 0;
  double min_x = std::numeric_limits<double>::infinity();
  double min_y = min_x, min_z = min_x;
  double max_x = -min_x, max_y = -min_x, max_z = -min_x;
  for (const auto& point : cloud.points) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) {
      continue;
    }
    ++finite;
    min_x = std::min(min_x, static_cast<double>(point.x));
    min_y = std::min(min_y, static_cast<double>(point.y));
    min_z = std::min(min_z, static_cast<double>(point.z));
    max_x = std::max(max_x, static_cast<double>(point.x));
    max_y = std::max(max_y, static_cast<double>(point.y));
    max_z = std::max(max_z, static_cast<double>(point.z));
  }
  std::cout << "pcl_loaded=1"
            << " points=" << cloud.size()
            << " finite=" << finite
            << " is_dense=" << (cloud.is_dense ? 1 : 0)
            << " min=[" << min_x << "," << min_y << "," << min_z << "]"
            << " max=[" << max_x << "," << max_y << "," << max_z << "]\n";
  return finite == cloud.size() && cloud.size() > 0 ? 0 : 4;
}
