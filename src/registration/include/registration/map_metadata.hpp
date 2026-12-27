// Static-map metadata helpers shared by the ICP and background-filter nodes.
#pragma once

#include <openssl/evp.h>

#include <boost/property_tree/json_parser.hpp>
#include <boost/property_tree/ptree.hpp>

#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <string>
#include <vector>

namespace registration {

inline std::string sha256File(const std::string& path) {
  std::ifstream stream(path, std::ios::binary);
  if (!stream)
    return {};
  EVP_MD_CTX* context = EVP_MD_CTX_new();
  if (context == nullptr)
    return {};
  unsigned char digest[EVP_MAX_MD_SIZE];
  unsigned int digest_len = 0;
  bool ok = EVP_DigestInit_ex(context, EVP_sha256(), nullptr) == 1;
  std::vector<char> buffer(1 << 20);
  while (ok && stream) {
    stream.read(buffer.data(), static_cast<std::streamsize>(buffer.size()));
    const std::streamsize count = stream.gcount();
    if (count > 0) {
      ok = EVP_DigestUpdate(context, buffer.data(), static_cast<std::size_t>(count)) == 1;
    }
  }
  ok = ok && EVP_DigestFinal_ex(context, digest, &digest_len) == 1;
  EVP_MD_CTX_free(context);
  if (!ok || stream.bad())
    return {};
  std::ostringstream text;
  text << std::hex << std::setfill('0');
  for (unsigned int i = 0; i < digest_len; ++i) {
    text << std::setw(2) << static_cast<int>(digest[i]);
  }
  return text.str();
}

// 返回空串表示通过。校验摘要时以内容为准，地图可随工作区搬迁。
inline std::string validateMapMetadata(const std::string& manifest, const std::string& pcd,
                                       std::size_t points, std::string& map_frame, bool required,
                                       bool verify_hash) {
  if (manifest.empty())
    return required ? "map metadata is required" : "";
  try {
    boost::property_tree::ptree root;
    boost::property_tree::read_json(manifest, root);
    const auto targets = root.get_child_optional("dynamic_target_ids");
    if (targets && !targets->empty())
      return "reference map contains test targets";
    const auto frame = root.get<std::string>("map_frame");
    if (frame.empty() || (!map_frame.empty() && frame != map_frame)) {
      return "map_frame mismatch: " + frame + " expected " + map_frame;
    }
    if (root.get<std::string>("length_unit", "m") != "m")
      return "map must use metres";
    if (root.get<std::size_t>("pcd.points", points) != points)
      return "PCD point count mismatch";
    if (verify_hash) {
      const auto digest = root.get<std::string>("pcd.sha256");
      if (digest.empty() || sha256File(pcd) != digest)
        return "PCD SHA-256 mismatch";
    } else {
      const auto path = root.get<std::string>("pcd.path", "");
      if (!path.empty() &&
          !std::filesystem::equivalent(pcd, std::filesystem::path(manifest).parent_path() / path)) {
        return "PCD path mismatch: " + path;
      }
    }
    map_frame = frame;
    return {};
  } catch (const std::exception& error) {
    return manifest + ": " + error.what();
  }
}

}  // namespace registration
