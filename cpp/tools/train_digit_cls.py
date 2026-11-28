#!/usr/bin/env python3
"""Train a small digit classifier (1/2/3/4/5/7) on ImageFolder data.

Example::

    python3 cpp/tools/train_digit_cls.py \\
      --data datasets/round1/digit_cls \\
      --epochs 30 --batch 128 --imgsz 224 \\
      --out runs/digit_cls_round1
"""

from __future__ import annotations

import argparse
import json
import time
from pathlib import Path

import torch
import torch.nn as nn
from torch.utils.data import DataLoader
from torchvision import datasets, models, transforms


CLASS_NAMES = ["1", "2", "3", "4", "5", "7"]


def build_loaders(data_root: Path, imgsz: int, batch: int, workers: int):
    train_tf = transforms.Compose(
        [
            transforms.Resize((imgsz, imgsz)),
            transforms.ColorJitter(0.2, 0.2, 0.2, 0.05),
            transforms.RandomRotation(10),
            transforms.RandomHorizontalFlip(p=0.0),  # digits: no hflip
            transforms.ToTensor(),
            transforms.Normalize([0.485, 0.456, 0.406], [0.229, 0.224, 0.225]),
        ]
    )
    val_tf = transforms.Compose(
        [
            transforms.Resize((imgsz, imgsz)),
            transforms.ToTensor(),
            transforms.Normalize([0.485, 0.456, 0.406], [0.229, 0.224, 0.225]),
        ]
    )
    train_ds = datasets.ImageFolder(str(data_root / "train"), transform=train_tf)
    val_ds = datasets.ImageFolder(str(data_root / "val"), transform=val_tf)
    # Ensure class order matches CLASS_NAMES when possible
    print("train classes:", train_ds.classes)
    train_loader = DataLoader(
        train_ds,
        batch_size=batch,
        shuffle=True,
        num_workers=workers,
        pin_memory=torch.cuda.is_available(),
        persistent_workers=workers > 0,
    )
    val_loader = DataLoader(
        val_ds,
        batch_size=batch,
        shuffle=False,
        num_workers=workers,
        pin_memory=torch.cuda.is_available(),
        persistent_workers=workers > 0,
    )
    return train_loader, val_loader, train_ds.classes


def make_model(num_classes: int, backbone: str, pretrained: bool) -> nn.Module:
    """If pretrained download fails (slow network), use --no-pretrained."""
    if backbone == "resnet18":
        weights = models.ResNet18_Weights.DEFAULT if pretrained else None
        m = models.resnet18(weights=weights)
        m.fc = nn.Linear(m.fc.in_features, num_classes)
        return m
    if backbone == "mobilenet_v3_small":
        weights = models.MobileNet_V3_Small_Weights.DEFAULT if pretrained else None
        m = models.mobilenet_v3_small(weights=weights)
        m.classifier[-1] = nn.Linear(m.classifier[-1].in_features, num_classes)
        return m
    raise ValueError(backbone)


@torch.no_grad()
def evaluate(model, loader, device):
    model.eval()
    correct = total = 0
    for x, y in loader:
        x, y = x.to(device), y.to(device)
        pred = model(x).argmax(1)
        correct += (pred == y).sum().item()
        total += y.numel()
    return correct / max(total, 1)


def main() -> None:
    ap = argparse.ArgumentParser()
    ap.add_argument("--data", type=Path, default=Path("datasets/round1/digit_cls"))
    ap.add_argument("--epochs", type=int, default=30)
    ap.add_argument("--batch", type=int, default=128)
    ap.add_argument("--imgsz", type=int, default=224)
    ap.add_argument("--lr", type=float, default=1e-3)
    ap.add_argument("--workers", type=int, default=4)
    ap.add_argument("--backbone", choices=["resnet18", "mobilenet_v3_small"], default="resnet18")
    ap.add_argument(
        "--no-pretrained",
        action="store_true",
        help="do not download ImageNet weights (use when network is slow)",
    )
    ap.add_argument("--out", type=Path, default=Path("runs/digit_cls_round1"))
    args = ap.parse_args()

    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    print("device:", device, "pretrained:", not args.no_pretrained)
    train_loader, val_loader, classes = build_loaders(args.data, args.imgsz, args.batch, args.workers)
    model = make_model(len(classes), args.backbone, pretrained=not args.no_pretrained).to(device)
    opt = torch.optim.AdamW(model.parameters(), lr=args.lr)
    crit = nn.CrossEntropyLoss()
    args.out.mkdir(parents=True, exist_ok=True)

    best = 0.0
    history = []
    for epoch in range(1, args.epochs + 1):
        model.train()
        loss_sum = n = 0
        t0 = time.time()
        for x, y in train_loader:
            x, y = x.to(device), y.to(device)
            opt.zero_grad(set_to_none=True)
            logits = model(x)
            loss = crit(logits, y)
            loss.backward()
            opt.step()
            loss_sum += loss.item() * y.size(0)
            n += y.size(0)
        train_loss = loss_sum / max(n, 1)
        val_acc = evaluate(model, val_loader, device)
        history.append({"epoch": epoch, "train_loss": train_loss, "val_acc": val_acc})
        print(f"epoch {epoch}/{args.epochs} loss={train_loss:.4f} val_acc={val_acc:.4f} time={time.time()-t0:.1f}s")
        ckpt = {
            "model": model.state_dict(),
            "classes": classes,
            "backbone": args.backbone,
            "imgsz": args.imgsz,
            "val_acc": val_acc,
        }
        torch.save(ckpt, args.out / "last.pt")
        if val_acc >= best:
            best = val_acc
            torch.save(ckpt, args.out / "best.pt")
            print(f"  saved best.pt acc={best:.4f}")

    (args.out / "history.json").write_text(json.dumps(history, indent=2), encoding="utf-8")
    (args.out / "classes.json").write_text(json.dumps(classes, indent=2), encoding="utf-8")
    print(f"done best_val_acc={best:.4f} out={args.out}")


if __name__ == "__main__":
    main()
