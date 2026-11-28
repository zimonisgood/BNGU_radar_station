#!/usr/bin/env python3
"""Offline RoboMaster recognition demo for a single local image."""

import argparse
import json
import sys
from pathlib import Path

import cv2
import numpy as np
import yaml
import torch
from PIL import Image
from torchvision import transforms
from ultralytics import YOLO

from train_digit_cls import CLASS_NAMES, make_model

ROOT = Path(__file__).resolve().parents[2]
ARMOR_WEIGHTS = ROOT / "runs/detect/runs/armor_det/round1_yolov8n_safe/weights/best.pt"
DIGIT_WEIGHTS = ROOT / "runs/digit_cls_round1_safe/best.pt"
PREFIX = {"armor_blue": "B", "armor_red": "R"}


class DigitClassifier:
    def __init__(self, weights, device):
        checkpoint = torch.load(weights, map_location="cpu", weights_only=True)
        self.classes = checkpoint["classes"]
        if sorted(self.classes) != CLASS_NAMES:
            raise ValueError(f"Unexpected digit classes: {self.classes}")
        self.device = device
        self.model = make_model(len(self.classes), checkpoint["backbone"], pretrained=False)
        self.model.load_state_dict(checkpoint["model"])
        self.model.to(device).eval()
        self.image_size = checkpoint["imgsz"]
        self.transform = digit_transform(self.image_size)

    @torch.inference_mode()
    def predict(self, crop):
        tensor = digit_tensor(crop, self.transform).to(self.device)
        score, index = self.model(tensor).softmax(dim=1).max(dim=1)
        return self.classes[index.item()], score.item()


def digit_transform(size):
    return transforms.Compose([
        transforms.Resize((size, size)),
        transforms.ToTensor(),
        transforms.Normalize([0.485, 0.456, 0.406], [0.229, 0.224, 0.225]),
    ])


def digit_tensor(crop, transform):
    rgb = Image.fromarray(cv2.cvtColor(crop, cv2.COLOR_BGR2RGB))
    return transform(rgb).unsqueeze(0)


class OnnxDigitClassifier:
    def __init__(self, weights):
        import onnxruntime

        self.session = onnxruntime.InferenceSession(str(weights), providers=["CPUExecutionProvider"])
        self.input_name = self.session.get_inputs()[0].name
        metadata = self.session.get_modelmeta().custom_metadata_map
        self.classes = json.loads(metadata["classes"])
        if sorted(self.classes) != CLASS_NAMES:
            raise ValueError(f"Unexpected digit classes: {self.classes}")
        self.transform = digit_transform(int(metadata["image_size"]))

    def predict(self, crop):
        pixels = digit_tensor(crop, self.transform).numpy()
        logits, = self.session.run(["logits"], {self.input_name: pixels})
        score, index = torch.from_numpy(logits).softmax(dim=1).max(dim=1)
        return self.classes[index.item()], score.item()


def clip_box(box, width, height):
    x1, y1, x2, y2 = (round(n) for n in box)
    return (max(0, x1), max(0, y1), min(width, x2), min(height, y2))


def load_car_detector(device, weights):
    # The legacy model is loaded only when --with-car is requested.
    sys.path.insert(0, str(ROOT))
    from detect_function import YOLOv5Detector

    config = yaml.safe_load((ROOT / "cpp/configs/config.yaml").read_text())["detection"]["car"]
    return YOLOv5Detector(
        str(weights), data=str(ROOT / "yaml/car.yaml"), device=device,
        conf_thres=config["conf_thres"], iou_thres=config["iou_thres"],
        max_det=config["max_det"], img_size=(config["img_size"],) * 2,
    )


def car_regions(frame, detector):
    regions = []
    height, width = frame.shape[:2]
    for name, (x, y, w, h), score in sorted(detector.predict(frame), key=lambda det: -det[2]):
        if name != "car":
            continue
        x1, y1, x2, y2 = clip_box((x, y, x + w, y + h), width, height)
        if x2 - x1 > 1 and y2 - y1 > 1:
            regions.append({"box": (x1, y1, x2, y2), "score": score})
    return regions


def expand_regions(regions, width, height, ratio):
    expanded = []
    for region in regions:
        x1, y1, x2, y2 = region["box"]
        dx, dy = round((x2 - x1) * ratio), round((y2 - y1) * ratio)
        box = clip_box((x1 - dx, y1 - dy, x2 + dx, y2 + dy), width, height)
        expanded.append({**region, "box": box})
    return expanded


def save_image(path, image):
    if not cv2.imwrite(str(path), image):
        raise OSError(f"Could not write {path}")


def pack_rois(frame, regions, width, height, pad):
    canvas = np.zeros((height, width, 3), dtype=np.uint8)
    placed = []
    x = y = row = 0
    for i, region in enumerate(regions):
        left, top, right, bottom = region["box"]
        roi_width, roi_height = right - left, bottom - top
        padded_width = roi_width + 2 * pad
        padded_height = roi_height + 2 * pad
        if padded_width > width or padded_height > height:
            continue
        if x + padded_width > width:
            x, y, row = 0, y + row, 0
        if y + padded_height > height:
            yield canvas, placed
            canvas = np.zeros_like(canvas)
            placed = []
            x = y = row = 0
        px, py = x + pad, y + pad
        px2, py2 = px + roi_width, py + roi_height
        canvas[py:py2, px:px2] = frame[top:bottom, left:right]
        placed.append((i, (px, py, px2, py2)))
        x += padded_width
        row = max(row, padded_height)
    if placed:
        yield canvas, placed


def armor_inputs(frame, regions, mode):
    if mode == "packed":
        yield from pack_rois(frame, regions, 640, 640, 10)
    else:
        for index, region in enumerate(regions):
            x1, y1, x2, y2 = region["box"]
            yield frame[y1:y2, x1:x2], [(index, (0, 0, x2 - x1, y2 - y1))]


def recognize(frame, regions, mode, armor, digit, device, armor_conf, digit_conf):
    height, width = frame.shape[:2]
    for image, placed in armor_inputs(frame, regions, mode):
        result = armor.predict(image, imgsz=640, conf=armor_conf, device=str(device), verbose=False)[0]
        boxes = result.boxes.cpu()
        for box, score, class_index in zip(boxes.xyxy.tolist(), boxes.conf.tolist(), boxes.cls.tolist()):
            center_x = (box[0] + box[2]) / 2
            center_y = (box[1] + box[3]) / 2
            for region_index, (left, top, right, bottom) in placed:
                if not (left <= center_x < right and top <= center_y < bottom):
                    continue
                x, y, _, _ = regions[region_index]["box"]
                local = (box[0] - left, box[1] - top, box[2] - left, box[3] - top)
                a, b, c, d = clip_box(local, right - left, bottom - top)
                if c <= a or d <= b:
                    break
                x1, y1, x2, y2 = a + x, b + y, c + x, d + y
                pad_x, pad_y = round((x2 - x1) * 0.15), round((y2 - y1) * 0.15)
                cx1, cy1, cx2, cy2 = clip_box(
                    (x1 - pad_x, y1 - pad_y, x2 + pad_x, y2 + pad_y), width, height
                )
                crop = frame[cy1:cy2, cx1:cx2]
                number, digit_score = digit.predict(crop)
                color = result.names[int(class_index)]
                yield {
                    "region": region_index,
                    "box": (x1, y1, x2, y2),
                    "crop_box": (cx1, cy1, cx2, cy2),
                    "armor_class": color,
                    "armor_score": score,
                    "digit": number,
                    "digit_score": digit_score,
                    "id": PREFIX[color] + number if digit_score >= digit_conf else None,
                }, crop
                break


def run(args):
    frame = cv2.imread(str(args.image))
    if frame is None:
        raise ValueError(f"Could not read image: {args.image}")

    device = torch.device(args.device)
    armor = YOLO(str(args.armor_weights), task="detect")
    if set(armor.names.values()) != PREFIX.keys():
        raise ValueError(f"Unexpected armor classes: {armor.names}")
    digit = (OnnxDigitClassifier(args.digit_weights) if args.digit_weights.suffix == ".onnx"
             else DigitClassifier(args.digit_weights, device))
    height, width = frame.shape[:2]
    regions = (
        car_regions(frame, load_car_detector(str(device), args.car_weights)) if args.with_car
        else [{"box": (0, 0, width, height), "score": None}]
    )
    roi_expand = getattr(args, "roi_expand", 0.0) if args.with_car else 0.0
    if roi_expand:
        regions = expand_regions(regions, width, height, roi_expand)
    args.out.mkdir(parents=True, exist_ok=False)
    vis = frame.copy()
    detections = []
    mode = getattr(args, "roi_mode", "packed") if args.with_car else "full"
    for detection, crop in recognize(frame, regions, mode, armor, digit, device,
                                     args.armor_conf, args.digit_conf):
        crop_name = f"crop_{len(detections):03d}.jpg"
        save_image(args.out / crop_name, crop)
        detection["crop"] = crop_name
        detections.append(detection)
        x1, y1, x2, y2 = detection["box"]
        color = (255, 80, 0) if detection["armor_class"] == "armor_blue" else (0, 0, 255)
        cv2.rectangle(vis, (x1, y1), (x2, y2), color, 2)
        cv2.putText(vis, detection["id"] or "?", (x1, max(16, y1 - 5)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.6, color, 2)

    save_image(args.out / "annotated.jpg", vis)
    report = {"image": str(args.image.resolve()), "with_car": args.with_car, "roi_mode": mode, "roi_expand": roi_expand,
              "armor_conf": args.armor_conf, "digit_conf": args.digit_conf,
              "regions": regions, "detections": detections}
    (args.out / "results.json").write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n",
                                         encoding="utf-8")
    print(f"{len(regions)} region(s), {len(detections)} armor box(es). Results: {args.out}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("image", type=Path)
    parser.add_argument("--out", required=True, type=Path, help="New directory for this run")
    parser.add_argument("--with-car", action="store_true", help="Run the legacy car model first")
    parser.add_argument("--roi-mode", choices=("packed", "per-car"), default="packed",
                        help="How to process vehicle ROIs with --with-car")
    parser.add_argument("--roi-expand", type=float, default=0.0,
                        help="Expand each edge of the vehicle ROI by this fraction")
    parser.add_argument("--car-weights", type=Path, default=ROOT / "models/car_fp32.onnx")
    parser.add_argument("--armor-weights", type=Path, default=ARMOR_WEIGHTS)
    parser.add_argument("--digit-weights", type=Path, default=DIGIT_WEIGHTS)
    parser.add_argument("--device", default="cpu", help="PyTorch device such as cpu or cuda:0")
    parser.add_argument("--armor-conf", type=float, default=0.25)
    parser.add_argument("--digit-conf", type=float, default=0.50)
    args = parser.parse_args()
    if not (0 <= args.armor_conf <= 1 and 0 <= args.digit_conf <= 1):
        parser.error("confidence thresholds must be between 0 and 1")
    if not 0 <= args.roi_expand <= 1:
        parser.error("--roi-expand must be between 0 and 1")
    if args.roi_expand and not args.with_car:
        parser.error("--roi-expand requires --with-car")
    run(args)


if __name__ == "__main__":
    main()
