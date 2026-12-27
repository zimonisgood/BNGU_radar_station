#pragma once
#include "radar/infer/detector.hpp"
#include <NvInfer.h>
#include <cuda_runtime_api.h>
#include <fstream>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <opencv2/imgproc.hpp>
namespace radar {
class TrtLogger : public nvinfer1::ILogger {
  void log(Severity s, const char* msg) noexcept override {
    if (s <= Severity::kWARNING)
      std::cerr << "[TRT] " << msg << "\n";
  }
};
struct TrtDel {
  template <class T>
  void operator()(T* p) const {
    delete p;
  }
};
class YoloTrt : public Detector {
 public:
  ~YoloTrt() override { Free(); }
  bool Init(const std::string& weights, const std::vector<std::string>& names,
            const DetectionConfig& cfg, std::string* err) override {
    names_ = names;
    cfg_ = cfg;
    std::ifstream f(weights, std::ios::binary);
    if (!f) {
      if (err)
        *err = "cannot open engine";
      return false;
    }
    f.seekg(0, std::ios::end);
    size_t sz = (size_t)f.tellg();
    f.seekg(0);
    std::vector<char> blob(sz);
    f.read(blob.data(), (std::streamsize)sz);
    runtime_.reset(nvinfer1::createInferRuntime(Logger()));
    if (!runtime_) {
      if (err)
        *err = "createInferRuntime";
      return false;
    }
    engine_.reset(runtime_->deserializeCudaEngine(blob.data(), sz));
    if (!engine_) {
      if (err)
        *err = "deserializeCudaEngine";
      return false;
    }
    context_.reset(engine_->createExecutionContext());
    if (!context_) {
      if (err)
        *err = "createExecutionContext";
      return false;
    }
    const int img = cfg_.img_size;
    const int fields = 5 + static_cast<int>(names_.size());
    nvinfer1::Dims input, output;
    nvinfer1::DataType input_type, output_type;
#if defined(NV_TENSORRT_MAJOR) && (NV_TENSORRT_MAJOR >= 10)
    if (engine_->getNbIOTensors() != 2) {
      if (err)
        *err = "expected one TensorRT input and one output";
      return false;
    }
    for (int i = 0; i < engine_->getNbIOTensors(); ++i) {
      const char* n = engine_->getIOTensorName(i);
      if (engine_->getTensorIOMode(n) == nvinfer1::TensorIOMode::kINPUT)
        in_name_ = n;
      else
        out_name_ = n;
    }
    input = engine_->getTensorShape(in_name_.c_str());
    output = engine_->getTensorShape(out_name_.c_str());
    input_type = engine_->getTensorDataType(in_name_.c_str());
    output_type = engine_->getTensorDataType(out_name_.c_str());
#else
    if (engine_->getNbBindings() != 2) {
      if (err)
        *err = "expected one TensorRT input and one output";
      return false;
    }
    for (int i = 0; i < engine_->getNbBindings(); ++i) {
      if (engine_->bindingIsInput(i)) {
        in_idx_ = i;
        in_name_ = engine_->getBindingName(i);
      } else {
        out_idx_ = i;
        out_name_ = engine_->getBindingName(i);
      }
    }
    input = engine_->getBindingDimensions(in_idx_);
    output = engine_->getBindingDimensions(out_idx_);
    input_type = engine_->getBindingDataType(in_idx_);
    output_type = engine_->getBindingDataType(out_idx_);
#endif
    if (input_type != nvinfer1::DataType::kFLOAT || output_type != nvinfer1::DataType::kFLOAT ||
        input.nbDims != 4 || input.d[0] != 1 || input.d[1] != 3 || input.d[2] != img ||
        input.d[3] != img || output.nbDims != 3 || output.d[0] != 1 || output.d[1] <= 0 ||
        output.d[2] != fields) {
      if (err)
        *err = "expected static FP32 YOLO tensors [1,3,H,W] and [1,N,5+classes]";
      return false;
    }
    in_n_ = static_cast<size_t>(3) * img * img;
    out_n_ = static_cast<size_t>(output.d[1]) * fields;
    hin_.assign(in_n_, 0);
    hout_.assign(out_n_, 0);
    if (cudaMalloc(&din_, in_n_ * sizeof(float)) != cudaSuccess ||
        cudaMalloc(&dout_, out_n_ * sizeof(float)) != cudaSuccess ||
        cudaStreamCreate(&stream_) != cudaSuccess) {
      if (err)
        *err = "cuda alloc";
      Free();
      return false;
    }
    return true;
  }
  std::vector<Detection> Predict(const cv::Mat& bgr) override {
    LetterboxInfo lb;
    cv::Mat lbimg = Letterbox(bgr, cfg_.img_size, lb, false);
    cv::Mat rgb;
    cv::cvtColor(lbimg, rgb, cv::COLOR_BGR2RGB);
    const int h = cfg_.img_size, w = cfg_.img_size;
    for (int c = 0; c < 3; ++c)
      for (int y = 0; y < h; ++y) {
        auto* row = rgb.ptr<cv::Vec3b>(y);
        for (int x = 0; x < w; ++x)
          hin_[(size_t)c * h * w + (size_t)y * w + x] = row[x][c] / 255.f;
      }
    CheckCuda(
        cudaMemcpyAsync(din_, hin_.data(), in_n_ * sizeof(float), cudaMemcpyHostToDevice, stream_));
#if defined(NV_TENSORRT_MAJOR) && (NV_TENSORRT_MAJOR >= 10)
    const bool enqueued = context_->setTensorAddress(in_name_.c_str(), din_) &&
                          context_->setTensorAddress(out_name_.c_str(), dout_) &&
                          context_->enqueueV3(stream_);
#else
    void* bindings[2] = {};
    bindings[in_idx_] = din_;
    bindings[out_idx_] = dout_;
    const bool enqueued = context_->enqueueV2(bindings, stream_, nullptr);
#endif
    if (!enqueued) {
      CheckCuda(cudaStreamSynchronize(stream_));
      throw std::runtime_error("TensorRT inference enqueue failed");
    }
    CheckCuda(cudaMemcpyAsync(hout_.data(), dout_, out_n_ * sizeof(float), cudaMemcpyDeviceToHost,
                              stream_));
    CheckCuda(cudaStreamSynchronize(stream_));
    const int nc = (int)names_.size(), na = 5 + nc, np = (int)(out_n_ / na);
    return NmsYoloV5(hout_.data(), np, na, cfg_.conf_thres, cfg_.iou_thres, cfg_.max_det, names_,
                     lb, bgr.size());
  }
  std::string BackendName() const override { return "tensorrt"; }

 private:
  static TrtLogger& Logger() {
    static TrtLogger logger;
    return logger;
  }

  static void CheckCuda(cudaError_t result) {
    if (result != cudaSuccess) {
      throw std::runtime_error(std::string("CUDA inference: ") + cudaGetErrorString(result));
    }
  }

  void Free() {
    if (stream_) {
      cudaStreamDestroy(stream_);
      stream_ = nullptr;
    }
    if (din_) {
      cudaFree(din_);
      din_ = nullptr;
    }
    if (dout_) {
      cudaFree(dout_);
      dout_ = nullptr;
    }
  }
  std::unique_ptr<nvinfer1::IRuntime, TrtDel> runtime_;
  std::unique_ptr<nvinfer1::ICudaEngine, TrtDel> engine_;
  std::unique_ptr<nvinfer1::IExecutionContext, TrtDel> context_;
  std::string in_name_ = "images", out_name_ = "output0";
  int in_idx_ = 0, out_idx_ = 1;
  std::vector<std::string> names_;
  DetectionConfig cfg_;
  std::vector<float> hin_, hout_;
  size_t in_n_ = 0, out_n_ = 0;
  void *din_ = nullptr, *dout_ = nullptr;
  cudaStream_t stream_ = nullptr;
};
}  // namespace radar
