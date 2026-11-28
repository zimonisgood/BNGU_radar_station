# Round-1 子集训练说明

目标：用约 **25% 检测图** + **每类最多 4000 张数字裁图** 快速验证三层训练链路。  
正式模型再改用全量 `datasets/armor_det` / `datasets/digit_cls`。

## 0. 生成子集（已可重复执行）

在仓库根目录：

```bash
cd ~/下载/PFA_radar-2026-main
python3 cpp/tools/make_round1_subset.py \
  --det-src datasets/armor_det \
  --digit-src datasets/digit_cls \
  --out datasets/round1 \
  --det-ratio 0.25 \
  --digit-per-class 4000 \
  --seed 42
```

产物：

- `datasets/round1/armor_det/` + `armor_det_round1.yaml`
- `datasets/round1/digit_cls/{train,val}/{1,2,3,4,5,7}/`
- `datasets/round1/MANIFEST.txt`

子集多为**软链接**，勿删除 `datasets/armor_det`、`digit_cls` 与 `/home/chen/下载/DJI_ROCO`。

## 1. 装甲检测 — 推荐用「安全脚本」（省显存）

**不要同时开两个训练**，也不要一边训一边玩 3A / 开很多 Chrome，以免整机卡死。

一键（先后训检测 + 数字）：

```bash
cd ~/下载/PFA_radar-2026-main
bash cpp/tools/train_round1_safe.sh both
```

只训其中一个：

```bash
bash cpp/tools/train_round1_safe.sh det
bash cpp/tools/train_round1_safe.sh digit
```

安全脚本默认：

| 任务 | 模型 | batch | workers | epochs |
|------|------|-------|---------|--------|
| 检测 | yolov8n | **4** | 2 | 30 |
| 数字 | resnet18 | **32** | 2 | 20 |

权重：

- `runs/armor_det/round1_yolov8n_safe/weights/best.pt`
- `runs/digit_cls_round1_safe/best.pt`

若仍 OOM：把脚本里检测 `batch=4` 改成 `2`，数字 `--batch 32` 改成 `16`。

### 手动命令（与脚本等价）

```bash
cd ~/下载/PFA_radar-2026-main
nvidia-smi
python3 -c "import torch; print(torch.cuda.is_available())"

yolo detect train \
  model=yolov8n.pt \
  data=datasets/round1/armor_det/armor_det_round1.yaml \
  imgsz=640 epochs=30 batch=4 workers=2 cache=False amp=True device=0 \
  project=runs/armor_det name=round1_yolov8n_safe exist_ok=true
```

导出 ONNX：

```bash
yolo export model=runs/armor_det/round1_yolov8s/weights/best.pt format=onnx opset=12 simplify=True
# 得到同目录 best.onnx，可再拷到 models/armor_det_fp32.onnx
```

### 可选：YOLOv5（仓库自带风格）

若你更习惯原 PFA 的 YOLOv5：

```bash
# 需单独 clone yolov5 或把本仓库当 yolov5 根（本仓库含 models/yolo.py 等，但不完整 train 入口时请用 ultralytics）
# 推荐仍用上面的 YOLOv8 命令。
```

## 2. 数字分类 — ResNet18（小 batch）

```bash
cd ~/下载/PFA_radar-2026-main
# 加 --no-pretrained：不下载 ImageNet 权重（网慢时必用）
python3 cpp/tools/train_digit_cls.py \
  --data datasets/round1/digit_cls \
  --backbone resnet18 \
  --epochs 25 \
  --batch 32 \
  --workers 2 \
  --imgsz 224 \
  --no-pretrained \
  --out runs/digit_cls_round1_safe
```

产物：`runs/digit_cls_round1_safe/best.pt`（含 `classes` 列表）。

检测权重实际路径可能是：  
`runs/detect/runs/armor_det/round1_yolov8n_safe/weights/best.pt`（Ultralytics 会多一层 `detect/`）。

## 3. 训练完后自检

```bash
# 检测：对一张 val 图推理
yolo detect predict model=runs/armor_det/round1_yolov8s/weights/best.pt \
  source=datasets/round1/armor_det/images/val imgsz=640 device=0 save=True max_det=20

# 分类：看 history.json 里 val_acc
python3 -c "import json; print(json.load(open('runs/digit_cls_round1/history.json'))[-1])"
```

建议第 1 轮门槛（未达也没关系，先打通）：

- armor_det val：能稳定出蓝/红框  
- digit val_acc ≳ **0.90**

## 4. 注意

1. 当前 Cursor 沙箱里 `torch.cuda` 可能为 False；请在本机终端直接跑训练。  
2. 第 2 轮全量：把 `data=` 换成 `datasets/armor_det/armor_det_data.yaml`，digit 换成 `datasets/digit_cls`。  
3. 类 `5` 样本少，全量轮次再考虑过采样/类别权重。

## 4. 离线三层演示

在仓库根目录运行，`IMAGE` 替换为 ROCO 验证图或海康录像抽帧路径。默认设备为 CPU。

```bash
python3 cpp/tools/demo_three_layer.py "$IMAGE" --out runs/demo_armor_digit
python3 cpp/tools/demo_three_layer.py "$IMAGE" --with-car --out runs/demo_car_armor_digit
```

每次指定新的输出目录。第一条对整图检测装甲，第二条使用现有车辆模型，将车辆 ROI 拼到 640×640 黑色画布上，再把装甲框还原至原图后裁图分类。
两者都保存标注图、预测框裁图和 JSON。JSON 记录原图坐标、车辆 ROI、颜色分数、数字分数和最终 ID。
数字低于门限时标注图显示 `?`，JSON 的 `id` 为 `null`。
两种模式使用同一套 Round‑1 权重，便于定位车辆 ROI 或数字裁图导致的问题。
需要对照逐车裁剪时，在第二条命令中加 `--roi-mode per-car` 并另设输出目录。拼接方式保留全部候选，超出画布尺寸的 ROI 会跳过。

车辆框四边各外扩 10% 的对照选项是 `--roi-expand 0.10`，需与 `--with-car` 同用。
默认外扩比例为 0。以下命令可在 CPU 上导出并离线运行 ONNX：

```bash
python3 cpp/tools/export_three_layer_onnx.py --out runs/round1_onnx
python3 cpp/tools/demo_three_layer.py "$IMAGE" --with-car --roi-expand 0.10 \
  --armor-weights runs/round1_onnx/armor_det_fp32.onnx \
  --digit-weights runs/round1_onnx/digit_cls_fp32.onnx \
  --out runs/demo_onnx_10pct
```

Round‑1 装甲检测输出为 `1×6×8400`，包含四个框坐标和两个类别分数，NMS 在模型外执行。
数字分类器输出为 `1×6` logits，输入采用训练脚本的 RGB、像素缩放和归一化，类别顺序记录在 ONNX 元数据。

## 5. C++ 离线对照

使用 OpenCV 4 和与库版本匹配的 ONNX Runtime C++ SDK。先用第 4 节脚本生成 Python 参考结果。
设置 `ORT_HOME` 指向包含 `include/` 和 `lib/` 的 SDK 目录，在仓库根目录执行：

```bash
g++ -std=c++17 -O2 -Icpp/include -I"$ORT_HOME/include" \
  cpp/tools/three_layer_offline.cpp cpp/src/pipeline/roi_packer.cpp cpp/src/infer/preprocess.cpp \
  $(pkg-config --cflags --libs opencv4) -L"$ORT_HOME/lib" -lonnxruntime \
  -Wl,-rpath,"$ORT_HOME/lib" -o /tmp/three_layer_offline
python3 -c 'import json,sys; [print(*r["box"]) for r in json.load(open(sys.argv[1]))["regions"]]' \
  runs/demo_onnx_10pct/results.json > /tmp/demo_rois.tsv
/tmp/three_layer_offline runs/round1_onnx/armor_det_fp32.onnx \
  runs/round1_onnx/digit_cls_fp32.onnx "$IMAGE" /tmp/demo_rois.tsv
```

ROI 文件每行四个整数，按 Python 参考结果中的顺序记录原图坐标 `x1 y1 x2 y2`，
已包含该次运行选择的外扩比例。C++ 使用仓库里的画布拼接函数，输出可与 Python 对照的 TSV。
数字裁图使用 OpenCV 双线性缩放，Python 使用 Pillow。临界置信度样例应单独核对。

若要由 C++ 自己检测车辆，用 `--car` 模式。最后一个参数是每边外扩比例：

```bash
/tmp/three_layer_offline runs/round1_onnx/armor_det_fp32.onnx \
  runs/round1_onnx/digit_cls_fp32.onnx "$IMAGE" --car models/car_fp32.onnx 0.10
```

识别结果仍输出到 stdout。车辆 ROI 与各阶段耗时输出到 stderr，耗时单位为毫秒。
计时从模型加载及读图完成后开始，包括该次首帧推理。此工具用于静态图片对照。

排查数字分类差异时，可以对同一张无损装甲裁图单独运行分类器：

```bash
/tmp/three_layer_offline --digit-crop runs/round1_onnx/digit_cls_fp32.onnx "$CROP_PNG"
```

输出两列，分别为最高分数字和 softmax 分数。这个模式保留低分候选，便于对照 0.50 的拒识门限。

### C++ 离线 TensorRT 后端

在前面的 g++ 命令中增加 `-DTHREE_LAYER_WITH_TENSORRT`，并加入 TensorRT 10 和 CUDA 的头文件、链接库。

```bash
g++ -std=c++17 -O2 -DTHREE_LAYER_WITH_TENSORRT \
  -Icpp/include -I"$ORT_HOME/include" \
  -I"$TRT_HOME/include" -I"$CUDA_HOME/include" \
  cpp/tools/three_layer_offline.cpp cpp/src/pipeline/roi_packer.cpp cpp/src/infer/preprocess.cpp \
  $(pkg-config --cflags --libs opencv4) \
  -L"$ORT_HOME/lib" -lonnxruntime -L"$TRT_HOME/lib" -lnvinfer \
  -L"$CUDA_HOME/lib64" -lcudart \
  -Wl,-rpath,"$ORT_HOME/lib:$TRT_HOME/lib:$CUDA_HOME/lib64" -o /tmp/three_layer_offline_trt
```

`--trt` 放在其他参数前，装甲和数字模型改传 Round‑1 的 FP32 引擎。
车辆检测仍由同一个 ONNX Runtime CPU 模型运行，便于对照装甲和数字后端。

```bash
/tmp/three_layer_offline_trt --trt "$ARMOR_ENGINE" "$DIGIT_ENGINE" "$IMAGE" \
  --car models/car_fp32.onnx 0.10
```

要对照所有三层都用 TensorRT 的路径，用同一台显卡从 `models/car_fp32.onnx` 构建
FP32 车辆引擎，然后将参数 `--car models/car_fp32.onnx` 改为
`--car-engine "$CAR_ENGINE"`。车辆输出按原 YOLOv5 格式解码，其他阶段沿用原流程。

连续录像回放使用 `--video`，模型只加载一次。最后一个参数限制读取帧数：

```bash
/tmp/three_layer_offline_trt --trt --video "$ARMOR_ENGINE" "$DIGIT_ENGINE" "$VIDEO" \
  --car-engine "$CAR_ENGINE" 0.10 300 > replay.tsv
```

标准输出逐帧记录解码耗时、三层处理耗时、候选数和每个 ROI 最高分的 ID。
标准错误输出预热后的 P50、P95。录像按解码顺序尽快处理，统计反映离线吞吐。
ROI 序号只在单帧内有效，跨帧不能用该序号统计 ID 跳变。
