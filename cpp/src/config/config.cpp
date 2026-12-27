#include "radar/config/config.hpp"
#include <iostream>
#include <map>
#include <type_traits>
#include <yaml-cpp/yaml.h>

namespace radar {

std::string AppConfig::Resolve(const std::string& rel) const {
  if (rel.empty())
    return rel;
  if (rel[0] == '/')
    return rel;
  if (project_root.empty() || project_root == ".")
    return rel;
  return project_root.back() == '/' ? project_root + rel : project_root + "/" + rel;
}

namespace {
// 字符串允许空值或非标量回退，数值和布尔值格式错误仍交给 LoadConfig 报错。
template <typename T>
T get(const YAML::Node& node, const char* key, T fallback) {
  const auto value = node[key];
  if (!value) {
    return fallback;
  }
  if constexpr (std::is_same_v<T, std::string>) {
    if (!value.IsScalar()) {
      return fallback;
    }
  }
  return value.as<T>();
}

void loadDetection(const YAML::Node& node, DetectionConfig& out, const DetectionConfig& defaults) {
  out.conf_thres = get(node, "conf_thres", defaults.conf_thres);
  out.iou_thres = get(node, "iou_thres", defaults.iou_thres);
  out.max_det = get(node, "max_det", defaults.max_det);
  out.img_size = get(node, "img_size", defaults.img_size);
}

void loadSize(const YAML::Node& node, cv::Size& size) {
  if (node && node.size() >= 2) {
    size = cv::Size(node[0].as<int>(), node[1].as<int>());
  }
}
}  // namespace

bool LoadConfig(const std::string& path, AppConfig& o, std::string* err) {
  try {
    auto root = YAML::LoadFile(path);
    auto g = root["global"];
    if (!g || g.IsNull()) {
      g = YAML::Node(YAML::NodeType::Map);
    }
    o.state = get<std::string>(g, "state", "B");
    o.camera_mode = get<std::string>(g, "camera_mode", "test");
    o.multi_car_recognition = get(g, "multi_car_recognition", true);
    o.infer_backend = get<std::string>(g, "infer_backend", "auto");
    o.show_ui = get(g, "show_ui", true);
    loadSize(g["map_size"], o.map_size);
    if (auto t = g["test"]) {
      o.test_image_path = get<std::string>(t, "image_path", "");
      o.test_video_path = get<std::string>(t, "video_path", "");
      o.test_loop = get(t, "loop", false);
      o.playback_speed = get(t, "playback_speed", 1.0);
    }
    if (auto c = root["camera_params"]) {
      o.exposure_time = get(c, "exposure_time", 16000.0);
      o.gain = get(c, "gain", 17.9);
      o.device_serial = get<std::string>(c, "device_serial", "");
    }
    if (auto d = root["detection"]) {
      if (auto car = d["car"]) {
        loadDetection(car, o.car, {0.1f, 0.5f, 14, 640});
      }
      if (auto armor = d["armor"]) {
        loadDetection(armor, o.armor, {0.5f, 0.2f, 10, 640});
      }
      loadSize(d["canvas_size"], o.canvas_size);
      o.canvas_padding = get(d, "canvas_padding", 10);
    }
    if (auto p = root["paths"]) {
      o.project_root = get<std::string>(p, "project_root", "..");
      if (auto cal = p["calibration"]) {
        o.calib_red = get<std::string>(cal, "red", "");
        o.calib_blue = get<std::string>(cal, "blue", "");
        o.calib_red_yaml = get<std::string>(cal, "red_yaml", "");
        o.calib_blue_yaml = get<std::string>(cal, "blue_yaml", "");
      }
      if (auto m = p["map_images"]) {
        o.map_red = get<std::string>(m, "red", "");
        o.map_blue = get<std::string>(m, "blue", "");
        o.map_mask = get<std::string>(m, "mask", "");
        o.map_backup = get<std::string>(m, "backup", "");
      }
      if (auto md = p["models"]) {
        o.car_engine = get<std::string>(md, "car_engine", "");
        o.armor_engine = get<std::string>(md, "armor_engine", "");
        o.car_onnx = get<std::string>(md, "car_onnx", "");
        o.armor_onnx = get<std::string>(md, "armor_onnx", "");
      }
      if (auto n = p["class_names"]) {
        o.car_names_yaml = get<std::string>(n, "car", "");
        o.armor_names_yaml = get<std::string>(n, "armor", "");
      }
    }
    if (auto b = root["bench"]) {
      o.bench_warmup = get(b, "warmup_frames", 10);
      o.bench_measure = get(b, "measure_frames", 100);
      o.bench_report_path = get<std::string>(b, "report_path", o.bench_report_path);
    }
    return true;
  } catch (const std::exception& e) {
    if (err)
      *err = e.what();
    return false;
  }
}

std::vector<std::string> LoadClassNames(const std::string& path) {
  std::vector<std::string> names;
  try {
    auto root = YAML::LoadFile(path);
    auto n = root["names"];
    if (!n)
      return names;
    if (n.IsSequence()) {
      for (const auto& item : n) {
        names.push_back(item.as<std::string>());
      }
    } else if (n.IsMap()) {
      std::map<int, std::string> tmp;
      for (auto it = n.begin(); it != n.end(); ++it)
        tmp[it->first.as<int>()] = it->second.as<std::string>();
      for (auto& kv : tmp)
        names.push_back(kv.second);
    }
  } catch (const std::exception& e) {
    std::cerr << "LoadClassNames: " << e.what() << "\n";
  }
  return names;
}
}  // namespace radar
