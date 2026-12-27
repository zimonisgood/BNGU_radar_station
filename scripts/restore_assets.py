#!/usr/bin/env python3
"""从集成前的固定快照恢复缺失的模型和录制，不覆盖已有文件。"""
import argparse
from pathlib import Path
import subprocess
from tempfile import NamedTemporaryFile

ROOT = Path(__file__).resolve().parents[1]
SNAPSHOT = "3340611f628802846e23c66b4168632068491eda"
GROUPS = {"models": ("models/", (".onnx", ".pt")), "bags": ("data/bags/", (".mcap",)),
          "pcd": ("data/pcd/", (".pcd",)), "engines": ("models/", (".engine",))}


def git(*args):
    return subprocess.check_output(["git", *args], cwd=ROOT, text=True).strip()


def restore(blob, path):
    if path.is_symlink():
        raise SystemExit(f"拒绝写入符号链接 {path}")
    if path.exists():
        if git("hash-object", "--no-filters", str(path)) != blob:
            raise SystemExit(f"{path} 与快照不同，已保留本地文件。")
        return False
    path.parent.mkdir(parents=True, exist_ok=True)
    with NamedTemporaryFile(dir=path.parent) as tmp:
        subprocess.run(["git", "cat-file", "blob", blob], cwd=ROOT, stdout=tmp, check=True)
        if git("hash-object", "--no-filters", tmp.name) != blob:
            raise SystemExit(f"校验失败，未写入 {path}")
        # 硬链接只在目标不存在时创建，避免并发恢复覆盖已有录制。
        path.hardlink_to(tmp.name)
    return True


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("group", choices=[*GROUPS, "all"])
    args = parser.parse_args()
    groups = list(GROUPS.values()) if args.group == "all" else [GROUPS[args.group]]
    try:
        entries = git("ls-tree", "-r", SNAPSHOT, "--", "models", "data").splitlines()
    except subprocess.CalledProcessError:
        raise SystemExit("找不到资产快照。浅克隆请先执行 git fetch --unshallow。") from None
    total = restored = 0
    for entry in entries:
        info, name = entry.split("\t", 1)
        if any(name.startswith(prefix) and name.endswith(ext) for prefix, ext in groups):
            total += 1
            restored += restore(info.split()[2], ROOT / name)
    print(f"校验 {total} 个文件，恢复 {restored} 个，已有文件未改写。")


if __name__ == "__main__":
    main()
