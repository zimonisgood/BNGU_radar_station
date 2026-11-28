#!/usr/bin/env bash
# Round-1 低负载训练（省显存，降低卡死风险）
# 用法：
#   bash cpp/tools/train_round1_safe.sh det     # 只训检测
#   bash cpp/tools/train_round1_safe.sh digit   # 只训数字
#   bash cpp/tools/train_round1_safe.sh both    # 先后训（不要并行）

set -euo pipefail
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
cd "$ROOT"

MODE="${1:-both}"

echo "== GPU check =="
nvidia-smi || { echo "nvidia-smi 失败，请先装好驱动再训"; exit 1; }
python3 -c "import torch; assert torch.cuda.is_available(), 'CUDA 不可用'; print('cuda OK', torch.cuda.get_device_name(0))"

train_det() {
  echo "== train armor_det (yolov8n, batch=4, workers=2) =="
  # 轻量模型 + 小 batch；cache=False 减少内存暴涨
  yolo detect train \
    model=yolov8n.pt \
    data=datasets/round1/armor_det/armor_det_round1.yaml \
    imgsz=640 \
    epochs=30 \
    batch=4 \
    workers=2 \
    cache=False \
    amp=True \
    device=0 \
    project=runs/armor_det \
    name=round1_yolov8n_safe \
    exist_ok=true
}

train_digit() {
  echo "== train digit_cls (resnet18, batch=32, workers=2, no-pretrained) =="
  # --no-pretrained: 避免从 pytorch.org 下 44MB 权重时卡住/极慢
  python3 cpp/tools/train_digit_cls.py \
    --data datasets/round1/digit_cls \
    --backbone resnet18 \
    --epochs 25 \
    --batch 32 \
    --imgsz 224 \
    --workers 2 \
    --no-pretrained \
    --out runs/digit_cls_round1_safe
}

case "$MODE" in
  det) train_det ;;
  digit) train_digit ;;
  both)
    train_det
    train_digit
    ;;
  *)
    echo "usage: $0 [det|digit|both]"
    exit 1
    ;;
esac

echo "== done =="
