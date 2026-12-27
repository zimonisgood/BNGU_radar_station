#include <gtest/gtest.h>
#include <cstdio>
#include "terrain_projection.hpp"

TEST(Terrain, IntersectsNearestSurfaceInFieldMetres) {
  auto path=cv::tempfile(".stl");
  {
    std::ofstream f(path,std::ios::binary);
    char header[80]={};
    uint32_t count=2;
    f.write(header,80);
    f.write(reinterpret_cast<char*>(&count),4);
    for(float z:{0.f,1.f}) {
      float data[12]={0,0,1,-5,-5,z,5,-5,z,0,5,z};
      uint16_t attribute=0;
      f.write(reinterpret_cast<char*>(data),sizeof(data));
      f.write(reinterpret_cast<char*>(&attribute),2);
    }
  }
  camera::TerrainProjection terrain(path);
  std::remove(path.c_str());
  camera::FrameGeometry geometry;
  geometry.status=camera::Status::OK;
  geometry.intrinsics.width=geometry.intrinsics.height=100;
  geometry.intrinsics.K={100,0,50,0,100,50,0,0,1};
  geometry.target_from_camera={1,0,0,0,0,-1,0,0,0,0,-1,3,0,0,0,1};
  camera::RawDetection raw;
  raw.ground_box={40,30,20,20};
  camera::CameraOptions options;
  auto result=terrain.project(raw,geometry,options);
  ASSERT_TRUE(result.ok);
  EXPECT_NEAR(result.point.x,0,1e-9);
  EXPECT_NEAR(result.point.y,0,1e-9);
  EXPECT_NEAR(result.point.z,1,1e-9);
  geometry.status=camera::Status::NO_CAMERA_INFO;
  EXPECT_EQ(terrain.project(raw,geometry,options).status,camera::Status::NO_CAMERA_INFO);
}
