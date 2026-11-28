#!/usr/bin/env python3
"""Export the two Round-1 recognition models as fixed-size FP32 ONNX."""

import argparse
import json
import shutil
from pathlib import Path

import onnx
import torch
from ultralytics import YOLO

from demo_three_layer import ARMOR_WEIGHTS, DIGIT_WEIGHTS, DigitClassifier


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", required=True, type=Path, help="New export directory")
    parser.add_argument("--armor-weights", type=Path, default=ARMOR_WEIGHTS)
    parser.add_argument("--digit-weights", type=Path, default=DIGIT_WEIGHTS)
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=False)

    armor_path = args.out / "armor_det_fp32.onnx"
    # Ultralytics writes next to its input. Use a temporary checkpoint copy.
    from tempfile import TemporaryDirectory
    with TemporaryDirectory() as temporary:
        checkpoint = Path(temporary) / "armor_det.pt"
        shutil.copyfile(args.armor_weights, checkpoint)
        exported = YOLO(str(checkpoint), task="detect").export(
            format="onnx", imgsz=640, opset=13, simplify=False, dynamic=False,
            half=False, nms=False, device="cpu",
        )
        shutil.copyfile(exported, armor_path)

    digit = DigitClassifier(args.digit_weights, "cpu")
    digit_path = args.out / "digit_cls_fp32.onnx"
    shape = (1, 3, digit.image_size, digit.image_size)
    torch.onnx.export(
        digit.model, torch.zeros(shape), str(digit_path), opset_version=13,
        input_names=["images"], output_names=["logits"], dynamo=False,
    )
    model = onnx.load(str(digit_path))
    onnx.helper.set_model_props(model, {
        "classes": json.dumps(digit.classes),
        "image_size": str(digit.image_size),
    })
    onnx.checker.check_model(model)
    onnx.save(model, str(digit_path))
    onnx.checker.check_model(str(armor_path))
    print(f"Exported {armor_path} and {digit_path}")


if __name__ == "__main__":
    main()
