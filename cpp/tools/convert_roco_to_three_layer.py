#!/usr/bin/env python3
"""Convert DJI ROCO XML annotations to three-layer training sets.

ROCO armor fields (see DJI ROCO readme):
  armor_color: red | blue | grey
  armor_class: 1-5 (car), 6 (watcher/sentry), 7, 8 (base), none

Our frozen scheme (yaml/armor_det.yaml + yaml/digit.yaml):
  det: armor_blue / armor_red
  digit: 1,2,3,4,5,7   (PFA uses 7 for sentry → map ROCO 6 → 7; drop 8/none/grey)

Example::

    python3 cpp/tools/convert_roco_to_three_layer.py \\
      --src "/home/chen/下载/DJI_ROCO/DJI ROCO" \\
      --out-det datasets/armor_det \\
      --out-digit datasets/digit_cls \\
      --symlink-images
"""

from __future__ import annotations

import argparse
import random
import shutil
import xml.etree.ElementTree as ET
from collections import Counter
from pathlib import Path
from typing import List, Optional, Tuple

import cv2

DET_NAMES = ["armor_blue", "armor_red"]
DIGIT_NAMES = ["1", "2", "3", "4", "5", "7"]


def map_digit(armor_class: str) -> Optional[str]:
    ac = armor_class.strip().lower()
    if ac in {"1", "2", "3", "4", "5"}:
        return ac
    if ac == "6":  # ROCO watcher → PFA "7"
        return "7"
    if ac == "7":  # keep as 7 (aerial / other in ROCO)
        return "7"
    return None  # 8 base, none, ...


def map_det(color: str) -> Optional[str]:
    c = color.strip().lower()
    if c == "blue":
        return "armor_blue"
    if c == "red":
        return "armor_red"
    return None  # grey / gray


def clamp_box(xmin: float, ymin: float, xmax: float, ymax: float, W: int, H: int) -> Optional[Tuple[int, int, int, int]]:
    x1 = int(round(max(0.0, min(float(W), xmin))))
    y1 = int(round(max(0.0, min(float(H), ymin))))
    x2 = int(round(max(0.0, min(float(W), xmax))))
    y2 = int(round(max(0.0, min(float(H), ymax))))
    if x2 <= x1 or y2 <= y1:
        return None
    return x1, y1, x2, y2


def xyxy_to_yolo(x1: int, y1: int, x2: int, y2: int, W: int, H: int) -> Tuple[float, float, float, float]:
    cx = ((x1 + x2) / 2.0) / W
    cy = ((y1 + y2) / 2.0) / H
    w = (x2 - x1) / W
    h = (y2 - y1) / H
    return cx, cy, w, h


def expand_box(x1: int, y1: int, x2: int, y2: int, W: int, H: int, pad_ratio: float) -> Tuple[int, int, int, int]:
    bw, bh = x2 - x1, y2 - y1
    px = int(round(bw * pad_ratio))
    py = int(round(bh * pad_ratio))
    return max(0, x1 - px), max(0, y1 - py), min(W, x2 + px), min(H, y2 + py)


def find_image(xml_path: Path, filename: str) -> Optional[Path]:
    # sibling image/ directory
    img_dir = xml_path.parent.parent / "image"
    if not img_dir.is_dir():
        return None
    # prefer xml stem (actual file names often match xml stem)
    for name in (xml_path.stem + ".jpg", filename, Path(filename).name):
        p = img_dir / name
        if p.is_file():
            return p
    # case-insensitive
    lower = {p.name.lower(): p for p in img_dir.iterdir() if p.is_file()}
    for name in (xml_path.stem + ".jpg", filename, Path(filename).name):
        if name.lower() in lower:
            return lower[name.lower()]
    return None


def parse_armor_objects(xml_path: Path, max_difficulty: int):
    tree = ET.parse(xml_path)
    root = tree.getroot()
    filename = (root.findtext("filename") or xml_path.stem + ".jpg").strip()
    size = root.find("size")
    W = int(float(size.findtext("width"))) if size is not None else 1920
    H = int(float(size.findtext("height"))) if size is not None else 1080
    items = []
    for obj in root.findall("object"):
        if (obj.findtext("name") or "").strip() != "armor":
            continue
        if (obj.findtext("is_incorrect") or "0").strip() == "1":
            continue
        diff = int(float(obj.findtext("difficulty") or "0"))
        if diff > max_difficulty:
            continue
        det = map_det(obj.findtext("armor_color") or "")
        digit = map_digit(obj.findtext("armor_class") or "")
        if det is None or digit is None:
            continue
        box = obj.find("bndbox")
        if box is None:
            continue
        clamped = clamp_box(
            float(box.findtext("xmin")),
            float(box.findtext("ymin")),
            float(box.findtext("xmax")),
            float(box.findtext("ymax")),
            W,
            H,
        )
        if clamped is None:
            continue
        items.append((det, digit, clamped, W, H))
    return filename, W, H, items


def ensure_dirs(out_det: Path, out_digit: Path) -> None:
    for sp in ("train", "val"):
        (out_det / "images" / sp).mkdir(parents=True, exist_ok=True)
        (out_det / "labels" / sp).mkdir(parents=True, exist_ok=True)
        for d in DIGIT_NAMES:
            (out_digit / sp / d).mkdir(parents=True, exist_ok=True)


def place_image(src: Path, dst: Path, symlink: bool) -> None:
    if dst.exists() or dst.is_symlink():
        return
    if symlink:
        try:
            dst.symlink_to(src.resolve())
            return
        except OSError:
            pass
    shutil.copy2(src, dst)


def convert(
    src: Path,
    out_det: Path,
    out_digit: Path,
    val_ratio: float,
    seed: int,
    pad_ratio: float,
    max_difficulty: int,
    symlink_images: bool,
    min_crop: int,
) -> None:
    xmls = sorted(src.rglob("*.xml"))
    if not xmls:
        raise FileNotFoundError(f"no xml under {src}")
    rng = random.Random(seed)
    rng.shuffle(xmls)
    n_val = int(round(len(xmls) * val_ratio))
    split_of = {p: ("val" if i < n_val else "train") for i, p in enumerate(xmls)}

    ensure_dirs(out_det, out_digit)
    det_c: Counter = Counter()
    digit_c: Counter = Counter()
    images_ok = images_skip = boxes_ok = 0

    for xml_path in xmls:
        sp = split_of[xml_path]
        try:
            filename, W, H, items = parse_armor_objects(xml_path, max_difficulty)
        except Exception as e:
            print(f"[warn] parse fail {xml_path}: {e}")
            images_skip += 1
            continue
        img_path = find_image(xml_path, filename)
        if img_path is None:
            print(f"[warn] missing image for {xml_path.name}")
            images_skip += 1
            continue
        # unique stem across competitions
        region = xml_path.parent.parent.name.replace(" ", "_")
        stem = f"{region}__{xml_path.stem}"

        img = None
        if items:
            img = cv2.imread(str(img_path))
            if img is None:
                print(f"[warn] cannot read {img_path}")
                images_skip += 1
                continue
            H_img, W_img = img.shape[:2]
            # prefer real image size for YOLO normalize
            W, H = W_img, H_img

        det_lines: List[str] = []
        crop_i = 0
        for det_name, digit, (x1, y1, x2, y2), _, _ in items:
            # re-clamp to actual image
            box = clamp_box(x1, y1, x2, y2, W, H)
            if box is None:
                continue
            x1, y1, x2, y2 = box
            cx, cy, bw, bh = xyxy_to_yolo(x1, y1, x2, y2, W, H)
            det_id = DET_NAMES.index(det_name)
            det_lines.append(f"{det_id} {cx:.6f} {cy:.6f} {bw:.6f} {bh:.6f}")
            det_c[det_name] += 1

            ex1, ey1, ex2, ey2 = expand_box(x1, y1, x2, y2, W, H, pad_ratio)
            crop = img[ey1:ey2, ex1:ex2]
            if crop.size == 0 or crop.shape[0] < min_crop or crop.shape[1] < min_crop:
                continue
            out_crop = out_digit / sp / digit / f"{stem}_{crop_i:02d}_{det_name[-4:]}{digit}.jpg"
            cv2.imwrite(str(out_crop), crop)
            digit_c[digit] += 1
            crop_i += 1
            boxes_ok += 1

        # keep image even if no usable armor (empty label) — optional: skip empties
        if not det_lines:
            images_skip += 1
            continue

        ext = img_path.suffix.lower() or ".jpg"
        dst_img = out_det / "images" / sp / f"{stem}{ext}"
        place_image(img_path, dst_img, symlink_images)
        (out_det / "labels" / sp / f"{stem}.txt").write_text("\n".join(det_lines) + "\n", encoding="utf-8")
        images_ok += 1
        if images_ok % 500 == 0:
            print(f"... images_ok={images_ok} boxes_ok={boxes_ok}")

    det_yaml = out_det / "armor_det_data.yaml"
    det_yaml.write_text(
        "\n".join(
            [
                f"path: {out_det.resolve()}",
                "train: images/train",
                "val: images/val",
                f"nc: {len(DET_NAMES)}",
                f"names: {DET_NAMES}",
                "",
            ]
        ),
        encoding="utf-8",
    )
    stats = out_det.parent / "roco_convert_stats.txt"
    lines = [
        f"source={src.resolve()}",
        f"images_with_armor={images_ok}",
        f"images_skipped={images_skip}",
        f"armor_boxes={boxes_ok}",
        "det_counts=" + ", ".join(f"{k}:{v}" for k, v in sorted(det_c.items())),
        "digit_counts=" + ", ".join(f"{k}:{v}" for k, v in sorted(digit_c.items())),
        "note=ROCO armor_class 6 (watcher) mapped to digit 7",
        f"out_det={out_det.resolve()}",
        f"out_digit={out_digit.resolve()}",
    ]
    stats.write_text("\n".join(lines) + "\n", encoding="utf-8")
    print("\n".join(lines))


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--src", type=Path, required=True, help="DJI ROCO root (contains competition folders)")
    ap.add_argument("--out-det", type=Path, default=Path("datasets/armor_det"))
    ap.add_argument("--out-digit", type=Path, default=Path("datasets/digit_cls"))
    ap.add_argument("--val-ratio", type=float, default=0.2)
    ap.add_argument("--seed", type=int, default=42)
    ap.add_argument("--pad-ratio", type=float, default=0.15)
    ap.add_argument("--max-difficulty", type=int, default=2, help="0..2, include boxes with difficulty <= this")
    ap.add_argument("--symlink-images", action="store_true")
    ap.add_argument("--min-crop", type=int, default=8)
    args = ap.parse_args()
    convert(
        src=args.src,
        out_det=args.out_det,
        out_digit=args.out_digit,
        val_ratio=args.val_ratio,
        seed=args.seed,
        pad_ratio=args.pad_ratio,
        max_difficulty=args.max_difficulty,
        symlink_images=args.symlink_images,
        min_crop=args.min_crop,
    )


if __name__ == "__main__":
    main()
