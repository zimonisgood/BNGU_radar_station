// Offline Round-1 comparison with either native or reference vehicle ROIs.
#include "radar/infer/detector.hpp"
#include "radar/pipeline/roi_packer.hpp"
#ifdef RADAR_WITH_MVS
#include "radar/camera/frame_source.hpp"
#include <opencv2/highgui.hpp>
#endif

#include <onnxruntime_cxx_api.h>
#ifdef THREE_LAYER_WITH_TENSORRT
#include <NvInfer.h>
#include <cuda_runtime_api.h>
#endif
#include <opencv2/dnn.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <opencv2/videoio.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <iterator>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace {
using Clock = std::chrono::steady_clock;

double MillisecondsSince(Clock::time_point start) {
  return std::chrono::duration<double, std::milli>(Clock::now() - start).count();
}

struct Timings {
  double car = 0;
  double pack = 0;
  double armor = 0;
  double digit = 0;
};
class Model {
 public:
  virtual ~Model() = default;
  virtual Ort::Value Run(cv::Mat input) = 0;
  virtual std::string Metadata(const char* key) = 0;
};

class OnnxCpuModel final : public Model {
 public:
  OnnxCpuModel(Ort::Env& env, const char* path, const Ort::SessionOptions& options)
      : session_(env, path, options),
        input_(session_.GetInputNameAllocated(0, allocator_).get()),
        output_(session_.GetOutputNameAllocated(0, allocator_).get()) {}

  Ort::Value Run(cv::Mat input) override {
    const std::array<int64_t, 4> dims{input.size[0], input.size[1], input.size[2], input.size[3]};
    auto memory = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
    auto tensor = Ort::Value::CreateTensor<float>(memory, input.ptr<float>(), input.total(),
                                                 dims.data(), dims.size());
    const char* input_name = input_.c_str();
    const char* output_name = output_.c_str();
    auto outputs = session_.Run(Ort::RunOptions{nullptr}, &input_name, &tensor, 1, &output_name, 1);
    return std::move(outputs.front());
  }

  std::string Metadata(const char* key) override {
    auto value = session_.GetModelMetadata().LookupCustomMetadataMapAllocated(key, allocator_);
    if (!value) throw std::runtime_error(std::string("Missing model metadata: ") + key);
    return value.get();
  }

 private:
  Ort::Session session_;
  Ort::AllocatorWithDefaultOptions allocator_;
  std::string input_, output_;
};

enum class ModelKind { Car, Armor, Digit };

#ifdef THREE_LAYER_WITH_TENSORRT
void CheckCuda(cudaError_t result, const char* operation) {
  if (result != cudaSuccess) {
    throw std::runtime_error(std::string(operation) + ": " + cudaGetErrorString(result));
  }
}

class TrtLog final : public nvinfer1::ILogger {
 public:
  void log(Severity severity, const char* message) noexcept override {
    if (severity <= Severity::kERROR) std::cerr << "TensorRT: " << message << '\n';
  }
};

class CudaStream {
 public:
  CudaStream() { CheckCuda(cudaStreamCreate(&stream), "cudaStreamCreate"); }
  ~CudaStream() { cudaStreamDestroy(stream); }
  CudaStream(const CudaStream&) = delete;
  CudaStream& operator=(const CudaStream&) = delete;
  cudaStream_t stream{};
};

struct CudaFree {
  void operator()(void* ptr) const { cudaFree(ptr); }
};

class TrtModel final : public Model {
 public:
  TrtModel(const char* path, ModelKind kind) : kind_(kind) {
    std::ifstream file(path, std::ios::binary);
    if (!file) throw std::runtime_error(std::string("Could not open engine: ") + path);
    const std::vector<char> bytes((std::istreambuf_iterator<char>(file)), {});
    runtime_.reset(nvinfer1::createInferRuntime(log_));
    if (!runtime_) throw std::runtime_error("Could not create TensorRT runtime");
    engine_.reset(runtime_->deserializeCudaEngine(bytes.data(), bytes.size()));
    if (!engine_) throw std::runtime_error(std::string("Could not deserialize engine: ") + path);
    context_.reset(engine_->createExecutionContext());
    if (!context_) throw std::runtime_error("Could not create TensorRT execution context");
    if (engine_->getNbIOTensors() != 2) throw std::runtime_error("Expected one input and one output");
    for (int i = 0; i < engine_->getNbIOTensors(); ++i) {
      const char* name = engine_->getIOTensorName(i);
      if (engine_->getTensorDataType(name) != nvinfer1::DataType::kFLOAT ||
          engine_->getTensorFormat(name) != nvinfer1::TensorFormat::kLINEAR) {
        throw std::runtime_error("Expected linear FP32 TensorRT input and output");
      }
      if (engine_->getTensorIOMode(name) == nvinfer1::TensorIOMode::kINPUT) input_name_ = name;
      else output_name_ = name;
    }
    if (input_name_.empty() || output_name_.empty()) throw std::runtime_error("Missing engine I/O");
    const int side = kind == ModelKind::Digit ? 224 : 640;
    input_shape_ = {1, 3, side, side};
    switch (kind) {
      case ModelKind::Car: output_shape_ = {1, 25200, 10}; break;
      case ModelKind::Armor: output_shape_ = {1, 6, 8400}; break;
      case ModelKind::Digit: output_shape_ = {1, 6}; break;
    }
    if (Shape(input_name_) != input_shape_ || Shape(output_name_) != output_shape_) {
      throw std::runtime_error("Unexpected fixed shape for Round-1 engine");
    }
    input_ = Allocate(3 * side * side * sizeof(float));
    size_t elements = 1;
    for (auto dim : output_shape_) elements *= static_cast<size_t>(dim);
    output_ = Allocate(elements * sizeof(float));
    if (!context_->setTensorAddress(input_name_.c_str(), input_.get()) ||
        !context_->setTensorAddress(output_name_.c_str(), output_.get())) {
      throw std::runtime_error("Could not set engine tensor addresses");
    }
  }

  Ort::Value Run(cv::Mat input) override {
    if (input.dims != 4 || input.type() != CV_32F || !input.isContinuous() ||
        !std::equal(input_shape_.begin(), input_shape_.end(), input.size.p)) {
      throw std::runtime_error("Unexpected TensorRT input layout");
    }
    auto result = Ort::Value::CreateTensor<float>(allocator_, output_shape_.data(), output_shape_.size());
    auto stream = stream_.stream;
    CheckCuda(cudaMemcpyAsync(input_.get(), input.ptr<float>(), input.total() * sizeof(float),
                              cudaMemcpyHostToDevice, stream), "TensorRT upload");
    if (!context_->enqueueV3(stream)) {
      cudaStreamSynchronize(stream);
      throw std::runtime_error("TensorRT enqueueV3 failed");
    }
    const auto download = cudaMemcpyAsync(result.GetTensorMutableData<float>(), output_.get(),
      result.GetTensorTypeAndShapeInfo().GetElementCount() * sizeof(float), cudaMemcpyDeviceToHost, stream);
    const auto synchronized = cudaStreamSynchronize(stream);
    CheckCuda(download, "TensorRT download");
    CheckCuda(synchronized, "TensorRT synchronize");
    return result;
  }

  std::string Metadata(const char* key) override {
    if (kind_ == ModelKind::Digit && std::string(key) == "classes") return "123457";
    if (kind_ == ModelKind::Digit && std::string(key) == "image_size") return "224";
    throw std::runtime_error(std::string("Missing engine metadata: ") + key);
  }

 private:
  std::vector<int64_t> Shape(const std::string& name) const {
    const auto dims = engine_->getTensorShape(name.c_str());
    if (dims.nbDims <= 0) throw std::runtime_error("Invalid engine dimensions");
    return {dims.d, dims.d + dims.nbDims};
  }

  static std::unique_ptr<void, CudaFree> Allocate(size_t bytes) {
    void* ptr = nullptr;
    CheckCuda(cudaMalloc(&ptr, bytes), "cudaMalloc");
    return std::unique_ptr<void, CudaFree>(ptr);
  }

  ModelKind kind_;
  TrtLog log_;
  std::unique_ptr<nvinfer1::IRuntime> runtime_;
  std::unique_ptr<nvinfer1::ICudaEngine> engine_;
  std::unique_ptr<nvinfer1::IExecutionContext> context_;
  CudaStream stream_;
  std::unique_ptr<void, CudaFree> input_, output_;
  Ort::AllocatorWithDefaultOptions allocator_;
  std::string input_name_, output_name_;
  std::vector<int64_t> input_shape_, output_shape_;
};
#endif

std::unique_ptr<Model> LoadModel(Ort::Env& env, const char* path,
                                  const Ort::SessionOptions& options, bool trt, ModelKind kind) {
  if (!trt) return std::make_unique<OnnxCpuModel>(env, path, options);
#ifdef THREE_LAYER_WITH_TENSORRT
  return std::make_unique<TrtModel>(path, kind);
#else
  (void)kind;
  throw std::runtime_error("This tool was built without TensorRT support");
#endif
}

struct Detection {
  cv::Rect2d box;
  float score;
  int color;
};

std::vector<Detection> Detect(Model& model, const cv::Mat& canvas) {
  auto input = cv::dnn::blobFromImage(canvas, 1.0 / 255.0, {}, {}, true);
  auto output = model.Run(input);
  const auto shape = output.GetTensorTypeAndShapeInfo().GetShape();
  if (shape != std::vector<int64_t>{1, 6, 8400}) {
    throw std::runtime_error("Expected Round-1 detector output [1,6,8400]");
  }
  const float* values = output.GetTensorData<float>();
  constexpr int count = 8400;
  std::vector<Detection> candidates;
  for (int i = 0; i < count; ++i) {
    const int color = values[5 * count + i] > values[4 * count + i] ? 1 : 0;
    const float score = values[(4 + color) * count + i];
    if (score <= 0.25f) continue;
    const float width = values[2 * count + i];
    const float height = values[3 * count + i];
    candidates.push_back({{values[i] - width / 2, values[count + i] - height / 2, width, height},
                          score, color});
  }
  std::stable_sort(candidates.begin(), candidates.end(),
                   [](const auto& a, const auto& b) { return a.score > b.score; });
  std::vector<Detection> kept;
  for (const auto& candidate : candidates) {
    const bool suppressed = std::any_of(kept.begin(), kept.end(), [&](const auto& previous) {
      if (candidate.color != previous.color) return false;
      const double intersection = (candidate.box & previous.box).area();
      const double total = candidate.box.area() + previous.box.area() - intersection;
      return intersection > 0.7 * total;
    });
    if (!suppressed) kept.push_back(candidate);
    if (kept.size() == 300) break;
  }
  return kept;
}

std::pair<int, float> Classify(Model& model, const cv::Mat& crop, int size) {
  cv::Mat resized;
  cv::resize(crop, resized, {size, size}, 0, 0, cv::INTER_LINEAR_EXACT);
  auto input = cv::dnn::blobFromImage(resized, 1.0 / 255.0, {}, {}, true);
  constexpr std::array<float, 3> mean{0.485f, 0.456f, 0.406f};
  constexpr std::array<float, 3> deviation{0.229f, 0.224f, 0.225f};
  for (int c = 0; c < 3; ++c) {
    float* channel = input.ptr<float>(0, c);
    for (int p = 0; p < size * size; ++p) channel[p] = (channel[p] - mean[c]) / deviation[c];
  }
  auto output = model.Run(input);
  if (output.GetTensorTypeAndShapeInfo().GetShape() != std::vector<int64_t>{1, 6}) {
    throw std::runtime_error("Expected digit classifier output [1,6]");
  }
  const float* logits = output.GetTensorData<float>();
  const float* best = std::max_element(logits, logits + 6);
  float denominator = 0;
  for (int i = 0; i < 6; ++i) denominator += std::exp(logits[i] - *best);
  return {static_cast<int>(best - logits), 1 / denominator};
}

std::vector<cv::Rect> ReadRegions(const char* path, cv::Size size) {
  std::ifstream input(path);
  if (!input) throw std::runtime_error("Could not open vehicle ROI file");
  const cv::Rect frame({0, 0}, size);
  std::vector<cv::Rect> regions;
  std::string text;
  while (std::getline(input, text)) {
    std::istringstream line(text);
    int left, top, right, bottom;
    std::string extra;
    if (!(line >> left >> top >> right >> bottom) || (line >> extra) ||
        left < 0 || top < 0 || right > size.width || bottom > size.height ||
        right <= left || bottom <= top) {
      throw std::runtime_error("Invalid ROI. Expected four in-frame xyxy coordinates per line");
    }
    regions.push_back(cv::Rect(left, top, right - left, bottom - top) & frame);
  }
  return regions;
}

std::vector<cv::Rect> DetectCars(const cv::Mat& frame, Model& car, double expand) {
  radar::LetterboxInfo padding;
  const cv::Mat input = radar::Letterbox(frame, 640, padding);
  auto output = car.Run(cv::dnn::blobFromImage(input, 1.0 / 255.0, {}, {}, true));
  const auto shape = output.GetTensorTypeAndShapeInfo().GetShape();
  if (shape.size() != 3 || shape[0] != 1 || shape[2] != 10 ||
      shape[1] <= 0 || shape[1] > 30000) {
    throw std::runtime_error("Expected legacy car model output [1,N,10]");
  }
  const std::vector<std::string> labels{"car", "armor", "ignore", "watcher", "base"};
  const auto candidates = radar::NmsYoloV5(output.GetTensorData<float>(),
      static_cast<int>(shape[1]), static_cast<int>(shape[2]), 0.1f, 0.5f, 14,
      labels, padding, frame.size());
  const cv::Rect bounds({0, 0}, frame.size());
  std::vector<cv::Rect> regions;
  for (const auto& candidate : candidates) {
    // Match the Python legacy wrapper: round center, then subtract half the integer size.
    cv::Rect box = candidate.xywh;
    box.x = cvRound(box.x + box.width / 2.0) - box.width / 2;
    box.y = cvRound(box.y + box.height / 2.0) - box.height / 2;
    box &= bounds;
    if (candidate.cls != "car" || box.width <= 1 || box.height <= 1) continue;
    const int dx = cvRound(box.width * expand);
    const int dy = cvRound(box.height * expand);
    regions.push_back(cv::Rect(box.x - dx, box.y - dy, box.width + 2 * dx,
                               box.height + 2 * dy) & bounds);
  }
  return regions;
}

std::pair<std::string, int> DigitSpec(Model& digit) {
  const auto labels = digit.Metadata("classes");
  std::string digits;
  for (char ch : labels) {
    if (ch >= '0' && ch <= '9') digits += ch;
  }
  auto sorted = digits;
  std::sort(sorted.begin(), sorted.end());
  if (sorted != "123457") throw std::runtime_error("Unexpected digit class metadata");
  const int size = std::stoi(digit.Metadata("image_size"));
  if (size <= 0 || size > 2048) throw std::runtime_error("Invalid digit input size");
  return {digits, size};
}

double ReadRoiScale() {
  const char* value = std::getenv("PFA_ARMOR_ROI_SCALE");
  if (!value) return 1.0;
  size_t parsed = 0;
  const double scale = std::stod(value, &parsed);
  if (value[parsed] != '\0' || !(scale >= 0.25 && scale <= 1.0)) {
    throw std::runtime_error("PFA_ARMOR_ROI_SCALE must be between 0.25 and 1.0");
  }
  return scale;
}

struct FrameResults {
  size_t armor_count = 0;
  std::vector<std::string> top_ids;
  std::vector<cv::Rect> top_boxes;
};

FrameResults Compare(const cv::Mat& frame, const std::vector<cv::Rect>& regions,
                     Model& armor, Model& digit, Timings& timings, std::ostream* output,
                     double roi_scale = 1.0) {
  FrameResults results{0, std::vector<std::string>(regions.size()), std::vector<cv::Rect>(regions.size())};
  const auto [digits, size] = DigitSpec(digit);
  const auto pack_start = Clock::now();
  cv::Mat scaled = frame;
  if (roi_scale != 1.0) {
    cv::resize(frame, scaled, {std::max(1, cvRound(frame.cols * roi_scale)),
                               std::max(1, cvRound(frame.rows * roi_scale))},
               0, 0, cv::INTER_AREA);
  }
  const double sx = static_cast<double>(scaled.cols) / frame.cols;
  const double sy = static_cast<double>(scaled.rows) / frame.rows;
  std::vector<cv::Mat> crops;
  std::vector<cv::Rect> packed_regions;
  for (const auto& roi : regions) {
    const cv::Point start(cvRound(roi.x * sx), cvRound(roi.y * sy));
    const cv::Point end(cvRound(roi.br().x * sx), cvRound(roi.br().y * sy));
    packed_regions.emplace_back(start, end);
    crops.push_back(packed_regions.back().empty() ? cv::Mat{} : scaled(packed_regions.back()));
  }
  const auto [canvases, placements] = radar::PackRoisToCanvas(crops, {640, 640}, 10);
  timings.pack = MillisecondsSince(pack_start);
  const cv::Rect image_bounds({0, 0}, frame.size());
  if (output) *output << "region\tx1\ty1\tx2\ty2\tcolor\tarmor_score\tdigit\tdigit_score\tid\n"
            << std::setprecision(9);
  for (size_t i = 0; i < canvases.size(); ++i) {
    const auto armor_start = Clock::now();
    const auto detections = Detect(armor, canvases[i]);
    timings.armor += MillisecondsSince(armor_start);
    for (const auto& detection : detections) {
      const auto& box = detection.box;
      const double cx = std::clamp(box.x, 0.0, 640.0) / 2 +
                        std::clamp(box.x + box.width, 0.0, 640.0) / 2;
      const double cy = std::clamp(box.y, 0.0, 640.0) / 2 +
                        std::clamp(box.y + box.height, 0.0, 640.0) / 2;
      for (const auto& place : placements[i]) {
        if (cx < place.rx || cx >= place.rx + place.rw ||
            cy < place.ry || cy >= place.ry + place.rh) continue;
        const auto& roi = regions[place.roi_idx];
        const auto& packed = packed_regions[place.roi_idx];
        const auto restore = [](double coord, int offset, int length, int origin, double factor) {
          return cvRound((std::clamp(coord - offset, 0.0, static_cast<double>(length)) + origin) / factor);
        };
        const int x1 = roi_scale == 1.0 ? roi.x + std::max(0, cvRound(box.x - place.rx)) : std::max(roi.x, restore(box.x, place.rx, place.rw, packed.x, sx));
        const int y1 = roi_scale == 1.0 ? roi.y + std::max(0, cvRound(box.y - place.ry)) : std::max(roi.y, restore(box.y, place.ry, place.rh, packed.y, sy));
        const int x2 = roi_scale == 1.0 ? roi.x + std::min(roi.width, cvRound(box.x + box.width - place.rx)) : std::min(roi.br().x, restore(box.x + box.width, place.rx, place.rw, packed.x, sx));
        const int y2 = roi_scale == 1.0 ? roi.y + std::min(roi.height, cvRound(box.y + box.height - place.ry)) : std::min(roi.br().y, restore(box.y + box.height, place.ry, place.rh, packed.y, sy));
        if (x2 <= x1 || y2 <= y1) break;
        const int dx = cvRound((x2 - x1) * 0.15);
        const int dy = cvRound((y2 - y1) * 0.15);
        const cv::Rect crop = cv::Rect(x1 - dx, y1 - dy, x2 - x1 + 2 * dx,
                                      y2 - y1 + 2 * dy) & image_bounds;
        const auto digit_start = Clock::now();
        const auto [index, digit_score] = Classify(digit, frame(crop), size);
        timings.digit += MillisecondsSince(digit_start);
        const char color = detection.color == 0 ? 'B' : 'R';
        const std::string id = digit_score >= 0.5f ? std::string{color, digits[index]} : "?";
        ++results.armor_count;
        auto& top_id = results.top_ids[place.roi_idx];
        if (top_id.empty() || (top_id == "?" && id != "?")) {
          top_id = id;
          results.top_boxes[place.roi_idx] = cv::Rect(x1, y1, x2 - x1, y2 - y1);
        }
        if (output) *output << place.roi_idx << '\t' << x1 << '\t' << y1 << '\t' << x2 << '\t' << y2
                  << '\t' << color << '\t' << detection.score << '\t' << digits[index]
                  << '\t' << digit_score << '\t' << id << '\n';
        break;
      }
    }
  }
  return results;
}

double Percentile(std::vector<double> values, double percentile) {
  if (values.empty()) throw std::runtime_error("No measured frames");
  std::sort(values.begin(), values.end());
  const double rank = percentile * (values.size() - 1);
  const size_t low = static_cast<size_t>(rank);
  const size_t high = std::min(low + 1, values.size() - 1);
  return values[low] + (values[high] - values[low]) * (rank - low);
}

void RunVideo(const char* path, Model& car, Model& armor, Model& digit, double expand, int limit) {
  cv::VideoCapture capture(path);
  if (!capture.isOpened()) throw std::runtime_error("Could not open video file");
  const double source_fps = capture.get(cv::CAP_PROP_FPS);
  std::vector<double> processing;
  std::vector<double> decoding;
  size_t vehicles = 0, candidates = 0, accepted = 0;
  std::cout << "frame\tdecode_ms\tcar_ms\tpack_ms\tarmor_ms\tdigit_ms\ttotal_ms"
               "\tvehicles\tarmor_candidates\ttop1_ids\n";
  cv::Mat frame;
  for (int index = 1; index <= limit; ++index) {
    const auto decode_start = Clock::now();
    if (!capture.read(frame) || frame.empty()) break;
    const double decode_ms = MillisecondsSince(decode_start);
    const auto start = Clock::now();
    Timings timing;
    const auto regions = DetectCars(frame, car, expand);
    timing.car = MillisecondsSince(start);
    const auto results = Compare(frame, regions, armor, digit, timing, nullptr);
    const double total = MillisecondsSince(start);
    processing.push_back(total);
    decoding.push_back(decode_ms);
    vehicles += regions.size();
    candidates += results.armor_count;
    std::cout << index << '\t' << decode_ms << '\t' << timing.car << '\t' << timing.pack
              << '\t' << timing.armor << '\t' << timing.digit << '\t' << total << '\t'
              << regions.size() << '\t' << results.armor_count << '\t';
    bool first = true;
    for (size_t i = 0; i < results.top_ids.size(); ++i) {
      const auto& id = results.top_ids[i];
      if (id.empty()) continue;
      if (id != "?") ++accepted;
      if (!first) std::cout << ',';
      std::cout << i << ':' << id;
      first = false;
    }
    std::cout << '\n';
  }
  if (processing.empty()) throw std::runtime_error("No video frames decoded");
  const size_t warmup = std::min<size_t>(5, processing.size() / 2);
  const std::vector<double> measured(processing.begin() + warmup, processing.end());
  const std::vector<double> measured_decode(decoding.begin() + warmup, decoding.end());
  std::vector<double> decode_and_process;
  for (size_t i = 0; i < measured.size(); ++i) decode_and_process.push_back(measured[i] + measured_decode[i]);
  std::cerr << "video_summary frames=" << processing.size() << " warmup=" << warmup
            << " source_fps=" << source_fps << " vehicle_rois=" << vehicles
            << " armor_candidates=" << candidates << " accepted_top1_ids=" << accepted
            << " processing_p50_ms=" << Percentile(measured, 0.50)
            << " processing_p95_ms=" << Percentile(measured, 0.95)
            << " decode_and_process_p95_ms=" << Percentile(decode_and_process, 0.95) << '\n';
}
#ifdef RADAR_WITH_MVS
void RunHikPreview(const char* config, Model& car, Model& armor, Model& digit, double expand) {
  const double roi_scale = ReadRoiScale();
  std::cout << "[live] armor_roi_scale=" << roi_scale << std::endl;
  radar::AppConfig cfg;
  std::string error;
  if (!radar::LoadConfig(config, cfg, &error)) throw std::runtime_error("Camera config: " + error);
  radar::HikCamera camera(cfg.device_serial, cfg.exposure_time, cfg.gain);
  if (!camera.Start()) throw std::runtime_error("Could not start Hikvision camera");
  constexpr char window[] = "Three-layer Hikvision preview (S to save, Esc to close)";
  cv::namedWindow(window, cv::WINDOW_NORMAL | cv::WINDOW_KEEPRATIO);
  cv::resizeWindow(window, 960, 600);
  std::uint64_t sequence = 0;
  std::uint64_t processed = 0;
  double fps = 0;
  auto interval_start = Clock::now();
  auto last_frame = interval_start;
  unsigned interval_frames = 0;
  cv::Mat frame;
  size_t last_vehicles = 0, last_armor = 0;
  for (;;) {
    if (camera.GetNewFrame(frame, sequence)) {
      last_frame = Clock::now();
      Timings timing;
      const auto regions = DetectCars(frame, car, expand);
      const auto result = Compare(frame, regions, armor, digit, timing, nullptr, roi_scale);
      const double elapsed = MillisecondsSince(last_frame);
      last_vehicles = regions.size();
      last_armor = result.armor_count;
      cv::Mat preview = frame.clone();
      ++processed;
      ++interval_frames;
      const double interval = MillisecondsSince(interval_start);
      if (interval >= 1000) {
        fps = 1000.0 * interval_frames / interval;
        interval_start = Clock::now();
        interval_frames = 0;
      }
      for (size_t i = 0; i < regions.size(); ++i) {
        cv::rectangle(preview, regions[i], {0, 200, 255}, 2);
        const auto& id = result.top_ids[i];
        if (id.empty()) continue;
        const auto& box = result.top_boxes[i];
        const cv::Scalar color = id.front() == 'R' ? cv::Scalar(0, 0, 255)
                              : id.front() == 'B' ? cv::Scalar(255, 135, 0)
                                                  : cv::Scalar(200, 200, 200);
        cv::rectangle(preview, box, color, 2);
        cv::putText(preview, id, {box.x, std::max(22, box.y - 5)}, cv::FONT_HERSHEY_SIMPLEX,
                    0.8, color, 2, cv::LINE_AA);
      }
      const auto caption = cv::format("Processed %.1f FPS | %.1f ms | vehicles: %zu | armor: %zu",
                                      fps, elapsed, regions.size(), result.armor_count);
      cv::putText(preview, caption, {15, 35}, cv::FONT_HERSHEY_SIMPLEX, 0.8,
                  {255, 255, 255}, 2, cv::LINE_AA);
      cv::imshow(window, preview);
      if (processed == 1) {
        std::cout << "[live] first inference " << frame.cols << 'x' << frame.rows
                  << " processing_ms=" << elapsed << std::endl;
      }
    } else if (MillisecondsSince(last_frame) > 5000) {
      throw std::runtime_error("No new Hikvision frame for 5 seconds");
    }
    const int key = cv::waitKey(5);
    if ((key == 's' || key == 'S') && processed > 0) {
      const char* directory = std::getenv("PFA_CAPTURE_DIR");
      const std::filesystem::path root = directory ? directory : ".";
      const auto timestamp = std::chrono::duration_cast<std::chrono::milliseconds>(
          std::chrono::system_clock::now().time_since_epoch()).count();
      const auto path = root / ("hik-" + std::to_string(timestamp) + ".png");
      try {
        std::filesystem::create_directories(root);
        if (!cv::imwrite(path.string(), frame)) throw std::runtime_error("PNG write failed");
        std::cout << "[live] saved " << std::filesystem::absolute(path).string()
                  << " vehicles=" << last_vehicles << " armor=" << last_armor << std::endl;
      } catch (const std::exception& error) {
        std::cerr << "[live] could not save frame: " << error.what() << '\n';
      }
    }
    if (key == 27 || key == 'q' || cv::getWindowProperty(window, cv::WND_PROP_VISIBLE) < 1) break;
  }
  camera.Stop();
  cv::destroyAllWindows();
  std::cout << "[live] processed frames=" << processed << " last_fps=" << fps << '\n';
}
#endif
}  // namespace

int main(int argc, char** argv) {
  const bool trt = argc > 1 && std::string(argv[1]) == "--trt";
  if (trt) {
    --argc;
    ++argv;
  }
  const bool video = argc > 1 && std::string(argv[1]) == "--video";
  const bool hik = argc > 1 && std::string(argv[1]) == "--hik";
  if (video || hik) {
    --argc;
    ++argv;
  }
  const bool car_trt = argc == (video ? 8 : 7) && std::string(argv[4]) == "--car-engine";
  const bool native_car = argc == (video ? 8 : 7) && (std::string(argv[4]) == "--car" || car_trt);
  const bool digit_only = argc == 4 && std::string(argv[1]) == "--digit-crop";
  if (((video || hik) && !native_car) || (argc != 5 && !native_car && !digit_only)) {
    std::cerr << "Usage: three_layer_offline [--trt] ARMOR DIGIT IMAGE ROIS.tsv\n"
              << "   or: three_layer_offline [--trt] ARMOR DIGIT IMAGE --car CAR.onnx ROI_EXPAND\n"
              << "   or: three_layer_offline --trt ARMOR DIGIT IMAGE --car-engine CAR.engine ROI_EXPAND\n"
              << "   or: three_layer_offline [--trt] --video ARMOR DIGIT VIDEO --car[-engine] CAR ROI_EXPAND MAX_FRAMES\n"
              << "   or: three_layer_offline [--trt] --hik ARMOR DIGIT CONFIG.yaml --car[-engine] CAR ROI_EXPAND\n"
              << "   or: three_layer_offline [--trt] --digit-crop DIGIT CROP.png\n";
    return 2;
  }
  try {
    cv::setNumThreads(2);
    const cv::Mat frame = (video || hik) ? cv::Mat{} : cv::imread(argv[3]);
    if (!video && !hik && frame.empty()) throw std::runtime_error("Could not open image");
    Ort::Env env(ORT_LOGGING_LEVEL_WARNING, "three_layer_offline");
    Ort::SessionOptions options;
    options.SetIntraOpNumThreads(2);
    auto digit = LoadModel(env, argv[2], options, trt, ModelKind::Digit);
    if (digit_only) {
      const auto [digits, size] = DigitSpec(*digit);
      const auto [index, score] = Classify(*digit, frame, size);
      std::cout << digits[index] << '\t' << std::setprecision(9) << score << '\n';
      return 0;
    }
    auto armor = LoadModel(env, argv[1], options, trt, ModelKind::Armor);
    std::vector<cv::Rect> regions;
    Timings timings;
    auto start = Clock::now();
    if (native_car) {
      size_t parsed = 0;
      const std::string value = argv[6];
      const double expand = std::stod(value, &parsed);
      if (parsed != value.size() || !(expand >= 0 && expand <= 1)) {
        throw std::runtime_error("Expected ROI expansion between 0 and 1");
      }
      auto car = LoadModel(env, argv[5], options, car_trt, ModelKind::Car);
      if (video) {
        const std::string limit_value = argv[7];
        const int limit = std::stoi(limit_value, &parsed);
        if (parsed != limit_value.size() || limit <= 0) {
          throw std::runtime_error("Expected a positive frame limit");
        }
        RunVideo(argv[3], *car, *armor, *digit, expand, limit);
        return 0;
      }
      if (hik) {
#ifdef RADAR_WITH_MVS
        RunHikPreview(argv[3], *car, *armor, *digit, expand);
        return 0;
#else
        throw std::runtime_error("This tool was built without the Hikvision MVS SDK");
#endif
      }
      start = Clock::now();
      regions = DetectCars(frame, *car, expand);
      timings.car = MillisecondsSince(start);
    } else {
      regions = ReadRegions(argv[4], frame.size());
      start = Clock::now();
    }
    const auto results = Compare(frame, regions, *armor, *digit, timings, &std::cout, ReadRoiScale());
    const double total = MillisecondsSince(start);
    for (size_t i = 0; i < regions.size(); ++i) {
      const auto& region = regions[i];
      std::cerr << "roi " << i << ' ' << region.x << ' ' << region.y << ' '
                << region.br().x << ' ' << region.br().y << '\n';
      if (!results.top_ids[i].empty()) {
        std::cerr << "selected_id " << i << ' ' << results.top_ids[i] << '\n';
      }
    }
    std::cerr << "ms car=" << timings.car << " pack=" << timings.pack << " armor=" << timings.armor
              << " digit=" << timings.digit << " total=" << total << '\n';
    return 0;
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
