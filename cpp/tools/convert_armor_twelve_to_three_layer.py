#!/usr/bin/env python3
"""Convert legacy 12-class armor YOLO labels (B1..R7) into:

1) armor_det: YOLO detect labels with classes armor_blue / armor_red
2) digit_cls: cropped images in class folders 1/2/3/4/5/7

Expected source layout (YOLOv5-style)::

    SRC/
      images/train/*.jpg
      labels/train/*.txt   # each line: cls cx cy w h  (normalized)
      images/val/...
      labels/val/...

Legacy class order (yaml/armor.yaml)::

    0:B1 1:B2 2:B3 3:B4 4:B5 5:B7 6:R1 7:R2 8:R3 9:R4 10:R5 11:R7

Example::

    python3 cpp/tools/convert_armor_twelve_to_three_layer.py \\
        --src /path/to/armor_dataset \\
        --out-det datasets/armor_det \\
        --out-digit datasets/digit_cls \\
        --val-ratio 0.2
"""

from __future__ import annotations

import argparse
import random
import shutil
from collections import Counter
from pathlib import Path
from typing import Dict, Iterable, List, Optional, Tuple

import cv2

# Must match yaml/armor.yaml
LEGACY_NAMES = [
    "B1",
    "B2",
    "B3",
    "B4",
    "B5",
    "B7",
    "R1",
    "R2",
    "R3",
    "R4",
    "R5",
    "R7",
]
# Must match yaml/armor_det.yaml / yaml/digit.yaml
DET_NAMES = ["armor_blue", "armor_red"]
DIGIT_NAMES = ["1", "2", "3", "4", "5", "7"]

IMG_EXTS = {".jpg", ".jpeg", ".png", ".bmp", ".tif", ".tiff", ".webp"}


def parse_legacy(cls_id: int) -> Tuple[str, str]:
    """Return (det_name, digit_str)."""
    if cls_id < 0 or cls_id >= len(LEGACY_NAMES):
        raise ValueError(f"class id out of range: {cls_id}")
    name = LEGACY_NAMES[cls_id]
    color, digit = name[0], name[1:]
    det = "armor_blue" if color == "B" else "armor_red"
    if digit not in DIGIT_NAMES:
        raise ValueError(f"unexpected digit in {name}")
    return det, digit


def yolo_to_xyxy(cx: float, cy: float, w: float, h: float, W: int, H: int) -> Tuple[int, int, int, int]:
    x1 = int(round((cx - w / 2.0) * W))
    y1 = int(round((cy - h / 2.0) * H))
    x2 = int(round((cx + w / 2.0) * W))
    y2 = int(round((cy + h / 2.0) * H))
    x1 = max(0, min(W - 1, x1))
    y1 = max(0, min(H - 1, y1))
    x2 = max(0, min(W, x2))
    y2 = max(0, min(H, y2))
    if x2 <= x1:
        x2 = min(W, x1 + 1)
    if y2 <= y1:
        y2 = min(H, y1 + 1)
    return x1, y1, x2, y2


def expand_box(x1: int, y1: int, x2: int, y2: int, W: int, H: int, pad_ratio: float) -> Tuple[int, int, int, int]:
    bw, bh = x2 - x1, y2 - y1
    px = int(round(bw * pad_ratio))
    py = int(round(bh * pad_ratio))
    return (
        max(0, x1 - px),
        max(0, y1 - py),
        min(W, x2 + px),
        min(H, y2 + py),
    )


def find_image_for_label(label_path: Path, images_dir: Path) -> Optional[Path]:
    stem = label_path.stem
    for ext in IMG_EXTS:
        p = images_dir / f"{stem}{ext}"
        if p.is_file():
            return p
        p2 = images_dir / f"{stem}{ext.upper()}"
        if p2.is_file():
            return p2
    # case-insensitive scan once
    for p in images_dir.iterdir():
        if p.suffix.lower() in IMG_EXTS and p.stem == stem:
            return p
    return None


def iter_split_pairs(src: Path, split: str) -> Iterable[Tuple[Path, Path]]:
    labels_dir = src / "labels" / split
    images_dir = src / "images" / split
    if not labels_dir.is_dir():
        return
    if not images_dir.is_dir():
        raise FileNotFoundError(f"missing images dir: {images_dir}")
    for lp in sorted(labels_dir.glob("*.txt")):
        ip = find_image_for_label(lp, images_dir)
        if ip is None:
            print(f"[warn] no image for label {lp}")
            continue
        yield ip, lp


def collect_all_pairs(src: Path) -> List[Tuple[str, Path, Path]]:
    """List of (orig_split, image, label)."""
    pairs: List[Tuple[str, Path, Path]] = []
    splits = []
    labels_root = src / "labels"
    if not labels_root.is_dir():
        raise FileNotFoundError(f"expect {labels_root} (YOLOv5 layout)")
    for d in sorted(labels_root.iterdir()):
        if d.is_dir():
            splits.append(d.name)
    if not splits:
        raise FileNotFoundError(f"no split dirs under {labels_root}")
    for sp in splits:
        for ip, lp in iter_split_pairs(src, sp):
            pairs.append((sp, ip, lp))
    return pairs


def assign_splits(
    pairs: List[Tuple[str, Path, Path]],
    val_ratio: float,
    seed: int,
    respect_existing: bool,
) -> List[Tuple[str, Path, Path]]:
    """Return list of (new_split, image, label)."""
    if respect_existing and any(sp in ("train", "val", "test") for sp, _, _ in pairs):
        out = []
        for sp, ip, lp in pairs:
            if sp == "test":
                out.append(("val", ip, lp))  # fold test into val for simplicity
            elif sp in ("train", "val"):
                out.append((sp, ip, lp))
            else:
                out.append((sp, ip, lp))
        # if only train exists, re-split by file stem
        splits_present = {s for s, _, _ in out}
        if splits_present == {"train"} or (val_ratio > 0 and "val" not in splits_present):
            return random_split([(ip, lp) for _, ip, lp in out], val_ratio, seed)
        return out
    return random_split([(ip, lp) for _, ip, lp in pairs], val_ratio, seed)


def random_split(items: List[Tuple[Path, Path]], val_ratio: float, seed: int) -> List[Tuple[str, Path, Path]]:
    rng = random.Random(seed)
    # split by image stem to keep multi-label file together (already 1 label file per image)
    items = list(items)
    rng.shuffle(items)
    n_val = int(round(len(items) * val_ratio)) if val_ratio > 0 else 0
    n_val = min(max(n_val, 0), len(items))
    out: List[Tuple[str, Path, Path]] = []
    for i, (ip, lp) in enumerate(items):
        sp = "val" if i < n_val else "train"
        out.append((sp, ip, lp))
    return out


def read_yolo_labels(path: Path) -> List[Tuple[int, float, float, float, float]]:
    rows = []
    text = path.read_text(encoding="utf-8", errors="ignore").strip()
    if not text:
        return rows
    for line in text.splitlines():
        parts = line.split()
        if len(parts) < 5:
            continue
        cls = int(float(parts[0]))
        cx, cy, w, h = map(float, parts[1:5])
        rows.append((cls, cx, cy, w, h))
    return rows


def ensure_dirs(out_det: Path, out_digit: Path) -> None:
    for sp in ("train", "val"):
        (out_det / "images" / sp).mkdir(parents=True, exist_ok=True)
        (out_det / "labels" / sp).mkdir(parents=True, exist_ok=True)
    for d in DIGIT_NAMES:
        for sp in ("train", "val"):
            (out_digit / sp / d).mkdir(parents=True, exist_ok=True)


def convert(
    src: Path,
    out_det: Path,
    out_digit: Path,
    pad_ratio: float,
    val_ratio: float,
    seed: int,
    respect_existing: bool,
    symlink_images: bool,
    min_crop: int,
) -> None:
    pairs = collect_all_pairs(src)
    assigned = assign_splits(pairs, val_ratio, seed, respect_existing)
    ensure_dirs(out_det, out_digit)

    det_counter: Counter = Counter()
    digit_counter: Counter = Counter()
    skipped = 0
    images_done = 0

    for sp, ip, lp in assigned:
        rows = read_yolo_labels(lp)
        img = cv2.imread(str(ip))
        if img is None:
            print(f"[warn] cannot read image {ip}")
            skipped += 1
            continue
        H, W = img.shape[:2]
        det_lines: List[str] = []
        crop_i = 0
        for cls, cx, cy, w, h in rows:
            try:
                det_name, digit = parse_legacy(cls)
            except ValueError as e:
                print(f"[warn] {lp.name}: {e}")
                skipped += 1
                continue
            det_id = DET_NAMES.index(det_name)
            det_lines.append(f"{det_id} {cx:.6f} {cy:.6f} {w:.6f} {h:.6f}")
            det_counter[det_name] += 1

            x1, y1, x2, y2 = yolo_to_xyxy(cx, cy, w, h, W, H)
            x1, y1, x2, y2 = expand_box(x1, y1, x2, y2, W, H, pad_ratio)
            crop = img[y1:y2, x1:x2]
            if crop.size == 0 or crop.shape[0] < min_crop or crop.shape[1] < min_crop:
                skipped += 1
                continue
            out_name = f"{ip.stem}_{crop_i:02d}_{LEGACY_NAMES[cls]}.jpg"
            crop_i += 1
            out_path = out_digit / sp / digit / out_name
            cv2.imwrite(str(out_path), crop)
            digit_counter[digit] += 1

        # copy / link image + write det label (even if empty — keeps alignment)
        dst_img = out_det / "images" / sp / ip.name
        if not dst_img.exists():
            if symlink_images:
                try:
                    dst_img.symlink_to(ip.resolve())
                except OSError:
                    shutil.copy2(ip, dst_img)
            else:
                shutil.copy2(ip, dst_img)
        dst_lbl = out_det / "labels" / sp / f"{ip.stem}.txt"
        dst_lbl.write_text("\n".join(det_lines) + ("\n" if det_lines else ""), encoding="utf-8")
        images_done += 1

    # write data yaml helpers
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
    stats = out_det.parent / "convert_stats.txt"
    # prefer next to both outputs
    stats = Path(out_digit).parent / "convert_stats.txt"
    lines = [
        f"source={src.resolve()}",
        f"images_processed={images_done}",
        f"skipped_boxes={skipped}",
        "det_counts=" + ", ".join(f"{k}:{v}" for k, v in sorted(det_counter.items())),
        "digit_counts=" + ", ".join(f"{k}:{v}" for k, v in sorted(digit_counter.items())),
        f"out_det={out_det.resolve()}",
        f"out_digit={out_digit.resolve()}",
    ]
    stats.write_text("\n".join(lines) + "\n", encoding="utf-8")
    print("\n".join(lines))
    print(f"wrote {det_yaml}")
    print(f"wrote {stats}")


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--src", type=Path, required=True, help="legacy armor_dataset root")
    ap.add_argument("--out-det", type=Path, default=Path("datasets/armor_det"))
    ap.add_argument("--out-digit", type=Path, default=Path("datasets/digit_cls"))
    ap.add_argument("--pad-ratio", type=float, default=0.15, help="crop expand ratio around box")
    ap.add_argument("--val-ratio", type=float, default=0.2, help="used when src has no val split")
    ap.add_argument("--seed", type=int, default=42)
    ap.add_argument(
        "--ignore-existing-split",
        action="store_true",
        help="reshuffle train/val even if src already has splits",
    )
    ap.add_argument("--symlink-images", action="store_true", help="symlink det images instead of copy")
    ap.add_argument("--min-crop", type=int, default=8, help="skip crops smaller than this (px)")
    args = ap.parse_args()

    convert(
        src=args.src,
        out_det=args.out_det,
        out_digit=args.out_digit,
        pad_ratio=args.pad_ratio,
        val_ratio=args.val_ratio,
        seed=args.seed,
        respect_existing=not args.ignore_existing_split,
        symlink_images=args.symlink_images,
        min_crop=args.min_crop,
    )


if __name__ == "__main__":
    main()
