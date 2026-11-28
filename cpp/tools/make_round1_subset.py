#!/usr/bin/env python3
"""Build Round-1 training subsets from full ROCO-converted datasets.

Defaults (pipeline smoke-test, not final model):
  - armor_det: 25% of train images + 25% of val images (seeded)
  - digit_cls: up to --digit-per-class crops per split/class (class 5 keeps all if fewer)

Outputs under datasets/round1/ with symlinks (no file copy).
"""

from __future__ import annotations

import argparse
import random
import shutil
from pathlib import Path


DIGIT_NAMES = ["1", "2", "3", "4", "5", "7"]


def link_or_copy(src: Path, dst: Path, copy: bool) -> None:
    dst.parent.mkdir(parents=True, exist_ok=True)
    if dst.exists() or dst.is_symlink():
        dst.unlink()
    if copy:
        shutil.copy2(src, dst)
    else:
        dst.symlink_to(src.resolve())


def sample_list(items: list, ratio: float, seed: int) -> list:
    rng = random.Random(seed)
    items = list(items)
    rng.shuffle(items)
    n = max(1, int(round(len(items) * ratio))) if items else 0
    return items[:n]


def build_det_subset(src: Path, out: Path, ratio: float, seed: int, copy: bool) -> dict:
    stats = {}
    for sp in ("train", "val"):
        label_dir = src / "labels" / sp
        image_dir = src / "images" / sp
        labels = sorted(label_dir.glob("*.txt"))
        picked = sample_list(labels, ratio, seed + (0 if sp == "train" else 1))
        out_img = out / "images" / sp
        out_lbl = out / "labels" / sp
        out_img.mkdir(parents=True, exist_ok=True)
        out_lbl.mkdir(parents=True, exist_ok=True)
        n_ok = 0
        for lp in picked:
            # find image with same stem
            img = None
            for ext in (".jpg", ".jpeg", ".png", ".bmp"):
                cand = image_dir / f"{lp.stem}{ext}"
                if cand.exists() or cand.is_symlink():
                    img = cand
                    break
            if img is None:
                continue
            link_or_copy(img, out_img / img.name, copy)
            link_or_copy(lp, out_lbl / lp.name, copy)
            n_ok += 1
        stats[sp] = {"labels_total": len(labels), "subset": n_ok}
    yaml_path = out / "armor_det_round1.yaml"
    yaml_path.write_text(
        "\n".join(
            [
                f"path: {out.resolve()}",
                "train: images/train",
                "val: images/val",
                "nc: 2",
                "names: ['armor_blue', 'armor_red']",
                "",
            ]
        ),
        encoding="utf-8",
    )
    stats["yaml"] = str(yaml_path)
    return stats


def build_digit_subset(
    src: Path, out: Path, per_class_train: int, per_class_val: int, seed: int, copy: bool
) -> dict:
    stats = {}
    caps = {"train": per_class_train, "val": per_class_val}
    for sp in ("train", "val"):
        stats[sp] = {}
        rng = random.Random(seed + (0 if sp == "train" else 99))
        cap = caps[sp]
        for d in DIGIT_NAMES:
            src_dir = src / sp / d
            files = sorted(src_dir.glob("*.jpg")) + sorted(src_dir.glob("*.png"))
            rng.shuffle(files)
            picked = files if len(files) <= cap else files[:cap]
            dst_dir = out / sp / d
            dst_dir.mkdir(parents=True, exist_ok=True)
            for f in picked:
                link_or_copy(f, dst_dir / f.name, copy)
            stats[sp][d] = {"total": len(files), "subset": len(picked)}
    return stats


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--det-src", type=Path, default=Path("datasets/armor_det"))
    ap.add_argument("--digit-src", type=Path, default=Path("datasets/digit_cls"))
    ap.add_argument("--out", type=Path, default=Path("datasets/round1"))
    ap.add_argument("--det-ratio", type=float, default=0.25)
    ap.add_argument("--digit-per-class", type=int, default=4000, help="max crops per class in train")
    ap.add_argument("--digit-per-class-val", type=int, default=1000, help="max crops per class in val")
    ap.add_argument("--seed", type=int, default=42)
    ap.add_argument("--copy", action="store_true", help="copy files instead of symlink")
    args = ap.parse_args()

    if args.out.exists():
        shutil.rmtree(args.out)
    args.out.mkdir(parents=True)

    det_stats = build_det_subset(
        args.det_src, args.out / "armor_det", args.det_ratio, args.seed, args.copy
    )
    digit_stats = build_digit_subset(
        args.digit_src,
        args.out / "digit_cls",
        args.digit_per_class,
        args.digit_per_class_val,
        args.seed + 7,
        args.copy,
    )

    manifest = args.out / "MANIFEST.txt"
    lines = [
        f"det_ratio={args.det_ratio}",
        f"digit_per_class_train={args.digit_per_class}",
        f"digit_per_class_val={args.digit_per_class_val}",
        f"seed={args.seed}",
        f"det={det_stats}",
        f"digit={digit_stats}",
        "",
        "Train with: cpp/tools/TRAIN_ROUND1.md",
    ]
    manifest.write_text("\n".join(str(x) for x in lines) + "\n", encoding="utf-8")
    print(manifest.read_text())


if __name__ == "__main__":
    main()
