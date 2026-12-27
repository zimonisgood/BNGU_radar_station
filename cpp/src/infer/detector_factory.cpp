#include "radar/infer/detector.hpp"
#include <stdexcept>
#include <opencv2/dnn.hpp>
#include <opencv2/imgproc.hpp>
#ifdef RADAR_WITH_TENSORRT
#include "yolo_trt.hpp"
#endif
namespace radar {
class YoloOnnxCv : public Detector {
 public:
  bool Init(const std::string& weights, const std::vector<std::string>& names,
            const DetectionConfig& cfg, std::string* err) override {
    names_ = names;
    cfg_ = cfg;
    try {
      net_ = cv::dnn::readNetFromONNX(weights);
      net_.setPreferableBackend(cv::dnn::DNN_BACKEND_OPENCV);
      net_.setPreferableTarget(cv::dnn::DNN_TARGET_CPU);
    } catch (const cv::Exception& e) {
      if (err)
        *err = std::string("DNN load: ") + e.what();
      return false;
    }
    return true;
  }
  std::vector<Detection> Predict(const cv::Mat& bgr) override {
    LetterboxInfo lb;
    cv::Mat lbimg = Letterbox(bgr, cfg_.img_size, lb, false);
    net_.setInput(cv::dnn::blobFromImage(lbimg, 1.0 / 255, {}, {}, true));
    cv::Mat out = net_.forward();
    if (out.dims == 3 && out.size[0] == 1)
      out = out.reshape(1, out.size[1]);
    const int fields = 5 + static_cast<int>(names_.size());
    if (out.rows == fields && out.cols != fields)
      out = out.t();
    if (out.dims != 2 || out.cols != fields || out.type() != CV_32F) {
      throw std::runtime_error("ONNX output must be [N,5+classes] or [5+classes]");
    }
    return NmsYoloV5(out.ptr<float>(), out.rows, fields, cfg_.conf_thres, cfg_.iou_thres,
                     cfg_.max_det, names_, lb, bgr.size());
  }
  std::string BackendName() const override { return "opencv_dnn"; }

 private:
  cv::dnn::Net net_;
  std::vector<std::string> names_;
  DetectionConfig cfg_;
};
std::unique_ptr<Detector> CreateDetector(const std::string& pref_in, std::string* chosen,
                                         std::string* err) {
  std::string pref = pref_in.empty() ? "auto" : pref_in;
#ifdef RADAR_WITH_TENSORRT
  if (pref == "tensorrt" || pref == "auto") {
    if (chosen)
      *chosen = "tensorrt";
    return std::make_unique<YoloTrt>();
  }
#else
  if (pref == "tensorrt") {
    if (err)
      *err = "no TensorRT";
    return nullptr;
  }
#endif
  if (pref == "opencv_dnn" || pref == "auto") {
    if (chosen)
      *chosen = "opencv_dnn";
    return std::make_unique<YoloOnnxCv>();
  }
  if (err)
    *err = "unknown backend";
  return nullptr;
}
}  // namespace radar
