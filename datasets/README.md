# Datasets（三层识别）

本目录默认 **不进大文件 git**（可按需调整）。用于存放转换后的训练数据。

## 输入：旧版 12 类 armor（YOLOv5）

```text
armor_dataset/
  images/train/*.jpg
  labels/train/*.txt    # cls cx cy w h，cls 见 yaml/armor.yaml
  images/val/...
  labels/val/...
```

当前开源仓库 **未附带** `armor_dataset`。请把队内已有标注放到任意路径，或自行标注。

## 一键转换

在仓库根目录：

```bash
python3 cpp/tools/convert_armor_twelve_to_three_layer.py \
  --src /path/to/armor_dataset \
  --out-det datasets/armor_det \
  --out-digit datasets/digit_cls \
  --val-ratio 0.2
```

输出：

- `datasets/armor_det/` — YOLO 检测（`armor_blue` / `armor_red`）+ `armor_det_data.yaml`
- `datasets/digit_cls/{train,val}/{1,2,3,4,5,7}/*.jpg` — 数字分类文件夹
- `datasets/convert_stats.txt` 或与 `--out-digit` 同级的 `convert_stats.txt` — 数量统计

类别定义见 `yaml/armor_det.yaml`、`yaml/digit.yaml`。

## 冒烟测试夹具

```bash
python3 cpp/tools/convert_armor_twelve_to_three_layer.py \
  --src datasets/_smoke_armor12 \
  --out-det datasets/_smoke_out/armor_det \
  --out-digit datasets/_smoke_out/digit_cls
```

## 从 DJI ROCO（已解压）转换

```bash
python3 cpp/tools/convert_roco_to_three_layer.py \
  --src "/home/chen/下载/DJI_ROCO/DJI ROCO" \
  --out-det datasets/armor_det \
  --out-digit datasets/digit_cls \
  --symlink-images \
  --val-ratio 0.2
```

- 只用 `armor_color=red/blue` 且数字可辨的装甲  
- ROCO 哨兵 `armor_class=6` → 数字类 `7`  
- 统计见 `datasets/roco_convert_stats.txt`

## Round-1 子集训练

```bash
python3 cpp/tools/make_round1_subset.py
# 详见 cpp/tools/TRAIN_ROUND1.md
```
