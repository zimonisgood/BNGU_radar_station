# 双层 → 三层识别路线图（已冻结决策）

## 最终效果

相机实时画面：**检出装甲板框 + 输出完整 ID**（如 `R3`、`B1`），数字由独立分类器给出。

## 已冻结的三项决定

| # | 决定 | 选择 |
|---|------|------|
| 1 | 颜色归属 | **方案 B**：第②层检测 `armor_blue` / `armor_red`；第③层只分类数字 |
| 2 | 输出格式 | **完整 ID**（颜色字母 + 数字），例如 `R3`，不是单独一个 `3` |
| 3 | 旧模型回退 | 保留 **`use_digit_cls` 开关**：`false` 时仍走现有 12 类 `armor` YOLO |

## 目标管线

```
整图 → ① YOLO_car
     → ROI canvas → ② YOLO_armor_det（armor_blue / armor_red）
     → 裁装甲小图 → ③ DigitCls（1/2/3/4/5/7）
     → 合成 ID = ColorChar + Digit（B/R + 数字）
     → 可视化 /（后续）投地图 / 串口
```

`use_digit_cls: false` 时：

```
整图 → YOLO_car → ROI → YOLO_armor（B1…R7 十二类）→ 同现 MVP
```

## 类别定义（冻结）

见仓库：

- `yaml/car.yaml` — 沿用
- `yaml/armor_det.yaml` — 新建，2 类
- `yaml/digit.yaml` — 新建，6 类
- `yaml/armor.yaml` — **仅回退路径**使用，勿删

哨兵：继续用数字 `7`（与现 `B7`/`R7` 一致）。若赛季规则变更再改 `digit.yaml`。

## 阶段与交付

### Phase A — 基线（2–3 天）

- [x] 评测清单已写：`cpp/tools/PHASE_A_BASELINE.md`
- [ ] 录实场视频，跑当前双层，统计漏检 / 错号（**需你本地完成**）
- [ ] 写下通过指标（编号准确率、FPS）

### Phase B — 数据（1–2 周）

- [x] 脚本：`cpp/tools/convert_armor_twelve_to_three_layer.py`（冒烟已通过）
- [x] 脚本：`cpp/tools/convert_roco_to_three_layer.py`（DJI ROCO XML → 三层）
- [x] 目录说明：`datasets/README.md`
- [x] 已用 DJI ROCO 转换出 `datasets/armor_det/`、`datasets/digit_cls/`（见 `datasets/roco_convert_stats.txt`）
- [ ] （可选）按视频/场次再细分 train/val，减少同场泄漏；当前为随机 8:2

### Phase C — 训练（1–2 周）

- [x] Round-1 子集：`datasets/round1/` + `cpp/tools/make_round1_subset.py` + `TRAIN_ROUND1.md`
- [ ] 训/导出 `armor_det`（YOLO）→ `models/armor_det_fp32.onnx` / `.engine`
- [ ] 训/导出 `digit_cls`（ResNet18 或 MobileNet）→ `models/digit_cls_fp32.onnx` / `.engine`
- [ ] 车模型可先复用现有 `car.*`
- [ ] 离线：检测 mAP + 分类 Accuracy / 混淆矩阵

### Phase D — Python 原型（约 1 周）

- [ ] `use_digit_cls` 开关接入 `config.yaml` / `main.py`
- [ ] 合成 ID、阈值、同车多装甲取最高分
- [ ] UI：框 + `R3` 文本；与双层 A/B 对比后再切默认

### Phase E — C++ 落地（约 1 周）

- [ ] 见下方「文件级改造清单」
- [ ] TRT 三模型；海康实时演示框 + 完整 ID
- [ ] `--bench` 增加 `digit_ms`

### Phase F — 稳定化（3–5 天）

- [ ] Track 级数字投票防抖（可选）
- [ ] 难例回灌（1↔7 等）
- [ ] 文档：如何训练 / 导出 / 开关回退

## 配置草案（实现时写入 `cpp/configs/config.yaml`）

```yaml
detection:
  use_digit_cls: true          # false = 回退 12 类 armor
  armor:                       # 回退路径 / 或 armor_det 共用部分阈值
    conf_thres: 0.50
    ...
  armor_det:                   # 三层：第②层
    conf_thres: 0.50
    iou_thres: 0.2
    max_det: 10
    img_size: 192
  digit:
    conf_thres: 0.50           # 分类置信度门限
    img_size: 224
    pad_ratio: 0.15            # 裁框外扩比例

paths:
  models:
    armor_det_engine: 'models/armor_det.engine'
    armor_det_onnx: 'models/armor_det_fp32.onnx'
    digit_engine: 'models/digit_cls.engine'
    digit_onnx: 'models/digit_cls_fp32.onnx'
    # 回退仍用 armor_engine / armor_onnx
  class_names:
    armor_det: 'yaml/armor_det.yaml'
    digit: 'yaml/digit.yaml'
    armor: 'yaml/armor.yaml'   # 回退
```

ID 合成规则（冻结）：

- 检测类 `armor_blue` → 前缀 `B`
- 检测类 `armor_red` → 前缀 `R`
- 分类类 `1|2|3|4|5|7` → 后缀数字
- 输出字符串：`B`/`R` + 数字，如 `R3`

## C++ 文件级改造清单

| 文件 | 动作 |
|------|------|
| `yaml/armor_det.yaml` | ✅ 已建类别定义 |
| `yaml/digit.yaml` | ✅ 已建类别定义 |
| `cpp/configs/config.yaml` | 增加 `use_digit_cls`、armor_det/digit、模型路径 |
| `include/radar/config/config.hpp` | 增加对应字段 |
| `src/config/config.cpp` | 解析上述字段 |
| `include/radar/infer/detector.hpp` | 保持检测接口；新增分类结果结构（可同文件或新头） |
| `include/radar/infer/classifier.hpp` | **新建** `Classifier` 接口 |
| `src/infer/classifier_dnn.cpp`（或并入 factory） | OpenCV DNN 分类实现 |
| `src/infer/classifier_trt.hpp` / factory | TRT 分类（可选与检测共用后端选择） |
| `src/infer/detector_factory.cpp` | 按 `use_digit_cls` 加载 armor vs armor_det |
| `apps/radar_main.cpp` | 装甲框后裁图 → 分类 → 合成 ID → 绘制/`map` |
| `apps/yolo_bench.cpp` | 可选：增加 digit 单模 bench |
| `cpp/README.md` | 三层说明与回退开关 |
| `tools/export_digit_dataset.py` | **待建**：旧 armor 标签转 digit 裁图 |
| `tools/export_armor_det_labels.py` | **待建**：B*/R* → armor_blue/red |

Python 侧（原型优先时）：`config.yaml`、`main.py`、`detect_function.py` 同步开关与合成逻辑。

## 明确不在本路线图内

- 场地透视标定工具（继续用 `calibration.py`）
- 滤波 / 串口 / 双倍易伤（见 `ROADMAP_PHASE5.md`）
- 激光雷达融合（朋友仓库 Livox 线，另立项）

## 推荐实施顺序（与仓库现状）

1. 数据脚本 + 训出 `armor_det` / `digit_cls`（没有权重前，C++ 开关保持 `false`）
2. Python 打通三层与 A/B
3. C++ 接分类器 + TRT
4. 默认 `use_digit_cls: true`，保留一键回退
