#include <gtest/gtest.h>
#include <unistd.h>
#include "registration/map_metadata.hpp"

namespace {
class MapMetadataTest : public testing::Test {
 protected:
  const std::filesystem::path dir =
      std::filesystem::temp_directory_path() / ("bngu-map-test-" + std::to_string(getpid()));
  const std::string pcd = (dir / "map.pcd").string();
  const std::string manifest = (dir / "map.json").string();
  std::string frame;
  bool created = false;

  void SetUp() override {
    created = std::filesystem::create_directory(dir);
    ASSERT_TRUE(created);
    std::ofstream(pcd) << "abc";
    std::ofstream(manifest)
        << R"({"map_frame":"field","length_unit":"m","pcd":{"points":1,"path":"/old/map.pcd",)"
           R"("sha256":"ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad"}})";
  }

  void TearDown() override {
    if (!created)
      return;
    std::filesystem::remove(manifest);
    std::filesystem::remove(pcd);
    std::filesystem::remove(dir);
  }
};

TEST_F(MapMetadataTest, RelocationPreservesContent) {
  EXPECT_EQ(registration::validateMapMetadata(manifest, pcd, 1, frame, true, true), "");
  EXPECT_EQ(frame, "field");
  std::ofstream(pcd) << "changed";
  EXPECT_NE(registration::validateMapMetadata(manifest, pcd, 1, frame, true, true), "");
}

TEST_F(MapMetadataTest, RejectsMismatchAndIncompleteManifest) {
  EXPECT_NE(registration::validateMapMetadata(manifest, pcd, 2, frame, true, true), "");
  EXPECT_TRUE(frame.empty());
  frame = "desk_south";
  EXPECT_NE(registration::validateMapMetadata(manifest, pcd, 1, frame, true, true), "");
  frame.clear();
  std::ofstream(manifest) << R"({"map_frame":"field"})";
  EXPECT_NE(registration::validateMapMetadata(manifest, pcd, 1, frame, true, true), "");
  std::ofstream(manifest) << R"({"map_frame":""})";
  EXPECT_NE(registration::validateMapMetadata(manifest, pcd, 1, frame, true, false), "");
  EXPECT_NE(registration::validateMapMetadata("", pcd, 1, frame, true, true), "");
  EXPECT_EQ(registration::validateMapMetadata("", pcd, 1, frame, false, false), "");
}
}  // namespace

TEST_F(MapMetadataTest, RejectsNonStaticReference) {
  std::ofstream(manifest)
      << R"({"map_frame":"field","dynamic_target_ids":["camera_red"],"pcd":{"points":1}})";
  EXPECT_EQ(registration::validateMapMetadata(manifest, pcd, 1, frame, true, false),
            "reference map contains test targets");
}
