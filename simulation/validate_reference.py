#!/usr/bin/env python3
"""Validate two reference captures and their manifests.

Checks PCD parsing, field frame/unit declarations, voxel Jaccard, control-point
errors, dynamic-target count, and manifest/PCD hashes.
"""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

PCD_DTYPES = {
    ("F", 4): "<f4",
    ("F", 8): "<f8",
    ("U", 1): "u1",
    ("U", 2): "<u2",
    ("U", 4): "<u4",
    ("I", 1): "i1",
    ("I", 2): "<i2",
    ("I", 4): "<i4",
}


def sha256(path):
    digest = hashlib.sha256()
    with Path(path).open("rb") as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def read_pcd(path):
    path = Path(path)
    header = {}
    with path.open("rb") as handle:
        while True:
            line = handle.readline()
            if not line:
                raise RuntimeError(f"{path}: missing DATA line")
            text = line.decode("ascii", "replace").strip()
            if not text or text.startswith("#"):
                continue
            key, *values = text.split()
            header[key.upper()] = values
            if key.upper() == "DATA":
                break
        data_start = handle.tell()
        raw = handle.read()
    fields = header["FIELDS"]
    sizes = [int(v) for v in header["SIZE"]]
    types = header["TYPE"]
    counts = [int(v) for v in header["COUNT"]]
    points = int(header["POINTS"][0])
    if header["DATA"][0].lower() != "binary":
        raise RuntimeError(f"{path}: only binary PCD supported")
    if not len(fields) == len(sizes) == len(types) == len(counts) or min(counts) < 1:
        raise RuntimeError(f"{path}: inconsistent field descriptors")
    if points < 0 or points != int(header["WIDTH"][0]) * int(header["HEIGHT"][0]):
        raise RuntimeError(f"{path}: inconsistent dimensions")
    dtype = []
    for name, size, kind, count in zip(fields, sizes, types, counts):
        try:
            base = PCD_DTYPES[(kind, size)]
        except KeyError as exc:
            raise RuntimeError(f"{path}: unsupported field {name} {kind}{size}") from exc
        dtype.append((name, base, (count,)) if count > 1 else (name, base))
    if len(raw) != np.dtype(dtype).itemsize * points:
        raise RuntimeError(f"{path}: payload length disagrees with POINTS")
    arr = np.frombuffer(raw, dtype=np.dtype(dtype), count=points)
    xyz = np.column_stack([arr[name] for name in ("x", "y", "z")]).astype(np.float64)
    finite = np.isfinite(xyz).all(axis=1)
    return arr, xyz, finite, header, data_start


def voxel_set(xyz, voxel):
    keys = np.floor(xyz / voxel).astype(np.int64)
    return {tuple(int(v) for v in row) for row in np.unique(keys, axis=0)}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("run_a_pcd", type=Path)
    parser.add_argument("run_b_pcd", type=Path)
    parser.add_argument("--manifest-a", type=Path, required=True)
    parser.add_argument("--manifest-b", type=Path, required=True)
    parser.add_argument("--voxel", type=float, help="默认使用清单中的采集体素边长（米）")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()

    reports = []
    for label, pcd_path, manifest_path in (
            ("a", args.run_a_pcd, args.manifest_a),
            ("b", args.run_b_pcd, args.manifest_b)):
        manifest = json.loads(manifest_path.read_text())
        arr, xyz, finite, header, data_start = read_pcd(pcd_path)
        if manifest["map_frame"] != "field":
            raise RuntimeError(f"{manifest_path}: map_frame is not field")
        if manifest["length_unit"] != "m":
            raise RuntimeError(f"{manifest_path}: length_unit is not m")
        if not len(arr) or not finite.all() or len(arr) != manifest["pcd"]["points"]:
            raise RuntimeError(f"{pcd_path}: invalid coordinates or point count")
        captured_voxel = manifest["acquisition"]["voxel_m"]
        voxel = captured_voxel if args.voxel is None else args.voxel
        if not np.isfinite(voxel) or voxel <= 0:
            raise RuntimeError("voxel size must be finite and positive")
        actual_hash = sha256(pcd_path)
        if manifest["pcd"]["sha256"] != actual_hash:
            raise RuntimeError(f"{manifest_path}: PCD hash mismatch")
        dynamic = manifest.get("dynamic_target_ids", [])
        if dynamic:
            raise RuntimeError(f"{manifest_path}: dynamic targets present: {dynamic}")
        measures = manifest["control_points"]["measures"]
        max_distance_error = max(abs(item["distance_error_m"]) for item in measures.values())
        max_direction_error = max(abs(item["direction_error_deg"]) for item in measures.values())
        if max_distance_error > 0.01:
            raise RuntimeError(
                f"{manifest_path}: control point distance error {max_distance_error:.6f} m > 0.01 m")
        reports.append({
            "label": label,
            "pcd": str(pcd_path.resolve()),
            "manifest": str(manifest_path.resolve()),
            "points": int(arr.shape[0]),
            "finite_points": int(finite.sum()),
            "fields": list(header["FIELDS"]),
            "data_offset": data_start,
            "sha256": actual_hash,
            "map_frame": manifest["map_frame"],
            "voxel_m": manifest["acquisition"]["voxel_m"],
            "coverage_fraction": manifest["coverage"]["coverage_fraction"],
            "floor_coverage_fraction": manifest["coverage"]["floor_coverage_fraction"],
            "max_control_distance_error_m": max_distance_error,
            "max_control_direction_error_deg": max_direction_error,
            "dynamic_target_ids": dynamic,
            "frames": manifest["acquisition"]["frames"],
            "sim_duration_s": manifest["acquisition"]["sim_duration_s"],
            "wall_duration_s": manifest["acquisition"]["wall_duration_s"],
            "voxels": voxel_set(xyz, voxel),
        })

    a, b = reports
    intersection = len(a["voxels"] & b["voxels"])
    union = len(a["voxels"] | b["voxels"])
    jaccard = intersection / union if union else 0.0
    if a["voxel_m"] != b["voxel_m"]:
        raise RuntimeError("capture voxel sizes differ")
    if jaccard < 0.9:
        raise RuntimeError(f"coverage voxel Jaccard {jaccard:.4f} < 0.90")
    result = {
        "runs": [{k: v for k, v in report.items() if k != "voxels"} for report in reports],
        "comparison": {
            "voxel_m": voxel,
            "intersection": intersection,
            "union": union,
            "jaccard": round(jaccard, 6),
            "passes_0_90": jaccard >= 0.9,
        },
        "acceptance": {
            "control_points_distance_le_0_01_m": max(
                a["max_control_distance_error_m"], b["max_control_distance_error_m"]) <= 0.01,
            "voxel_jaccard_ge_0_90": jaccard >= 0.9,
            "pcd_parsed": True,
            "dynamic_target_ids_zero": not a["dynamic_target_ids"] and not b["dynamic_target_ids"],
        },
    }
    text = json.dumps(result, indent=2)
    print(text)
    if args.output:
        args.output.write_text(text + "\n")


if __name__ == "__main__":
    main()
