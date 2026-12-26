#!/usr/bin/env python3
"""Build the lightweight RMUC 2026 static field scene from the official STEP extract.

The field mesh is baked into the temporary ``field`` frame (metres).  The world
keeps the existing radar-station assembly at the world origin and places the
field with a fixed ``world -> field`` transform, so the existing assembly TF is
not modified.
"""
import argparse
import copy
import hashlib
import json
import math
import struct
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import yaml

STL_DTYPE = np.dtype([("normal", "<3f4"), ("vertices", "<9f4"), ("attr", "<u2")])


def sha256(path):
    digest = hashlib.sha256()
    with Path(path).open("rb") as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def read_stl(path):
    raw = Path(path).read_bytes()
    count = struct.unpack_from("<I", raw, 80)[0]
    records = np.frombuffer(raw, dtype=STL_DTYPE, count=count, offset=84)
    return records.copy()


def write_stl(path, records, header):
    header_bytes = header.encode("ascii")[:80].ljust(80, b" ")
    Path(path).parent.mkdir(parents=True, exist_ok=True)
    with Path(path).open("wb") as handle:
        handle.write(header_bytes)
        handle.write(struct.pack("<I", len(records)))
        handle.write(records.tobytes())


def bake_stl(source, destination, origin_mm, header):
    records = read_stl(source)
    vertices = records["vertices"].reshape(-1, 3, 3).astype(np.float64)
    vertices[..., 0] = vertices[..., 0] / 1000.0
    vertices[..., 1] = (vertices[..., 1] - origin_mm[1]) / 1000.0
    vertices[..., 2] = (vertices[..., 2] - origin_mm[2]) / 1000.0
    out = np.empty(len(records), dtype=STL_DTYPE)
    out["normal"] = records["normal"]
    out["vertices"] = vertices.reshape(-1, 9).astype(np.float32)
    out["attr"] = records["attr"]
    write_stl(destination, out, header)
    return out


def matrix_from_pose(xyz, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0.0, xyz[0]],
                     [s, c, 0.0, xyz[1]],
                     [0.0, 0.0, 1.0, xyz[2]],
                     [0.0, 0.0, 0.0, 1.0]])


def distance(a, b):
    return math.sqrt(sum((a[i] - b[i]) ** 2 for i in range(3)))


def direction_deg(a, b):
    return math.degrees(math.atan2(b[1] - a[1], b[0] - a[0])) % 360.0


def control_measures(points, nominal, measured):
    result = {}
    for name, (p, q) in {"AB": (points["A"], points["B"]),
                         "BC": (points["B"], points["C"]),
                         "AC": (points["A"], points["C"])}.items():
        nominal_distance = distance(nominal[name[0]], nominal[name[1]])
        measured_distance = distance(p, q)
        nominal_direction = direction_deg(nominal[name[0]], nominal[name[1]])
        measured_direction = direction_deg(p, q)
        result[name] = {
            "nominal_m": round(nominal_distance, 6),
            "measured_m": round(measured_distance, 6),
            "distance_error_m": round(measured_distance - nominal_distance, 6),
            "nominal_direction_deg": round(nominal_direction, 4),
            "measured_direction_deg": round(measured_direction, 4),
            "direction_error_deg": round(measured_direction - nominal_direction, 4),
        }
    return result


def sanitize_link_names(world):
    """Make visual/collision/sensor names unique within each link."""
    for link in world.iter("link"):
        seen = set()
        for child in link:
            if child.tag not in ("visual", "collision", "sensor", "light"):
                continue
            name = child.get("name")
            if name in seen:
                child.set("name", f"{name}_{child.tag}")
            seen.add(child.get("name"))


def world_properties(assembly_world):
    world = ET.Element("world", {"name": "radar_station_assembly"})
    for tag in ("plugin", "scene", "gravity", "magnetic_field", "atmosphere", "physics"):
        for element in assembly_world.findall(tag):
            world.append(copy.deepcopy(element))
    return world


def field_model(mesh_uri, world_from_field, field_size):
    model = ET.Element("model", {"name": "rmuc2026_field"})
    ET.SubElement(model, "static").text = "true"
    ET.SubElement(model, "pose").text = " ".join(
        f"{value:.15g}" for value in (world_from_field[0, 3], world_from_field[1, 3],
                                     world_from_field[2, 3], 0.0, 0.0,
                                     math.atan2(world_from_field[1, 0], world_from_field[0, 0])))
    link = ET.SubElement(model, "link", {"name": "field_link"})
    visual = ET.SubElement(link, "visual", {"name": "field_visual"})
    geometry = ET.SubElement(visual, "geometry")
    mesh = ET.SubElement(geometry, "mesh")
    ET.SubElement(mesh, "uri").text = mesh_uri
    ET.SubElement(mesh, "scale").text = "1 1 1"
    material = ET.SubElement(visual, "material")
    ET.SubElement(material, "ambient").text = "0.62 0.62 0.62 1"
    ET.SubElement(material, "diffuse").text = "0.72 0.72 0.72 1"
    ET.SubElement(material, "specular").text = "0.10 0.10 0.10 1"
    # Static floor collision in the field frame; the GPU LiDAR uses the visual mesh.
    collision = ET.SubElement(link, "collision", {"name": "field_collision"})
    ET.SubElement(collision, "pose").text = "0 0 -0.05 0 0 0"
    cgeometry = ET.SubElement(collision, "geometry")
    box = ET.SubElement(cgeometry, "box")
    ET.SubElement(box, "size").text = f"{field_size[0] + 1.0:.6f} {field_size[1] + 1.0:.6f} 0.10"
    return model


def ground_model():
    model = ET.Element("model", {"name": "ground_plane"})
    ET.SubElement(model, "static").text = "true"
    ET.SubElement(model, "pose").text = "0 0 -0.35 0 0 0"
    link = ET.SubElement(model, "link", {"name": "ground_link"})
    for kind in ("collision", "visual"):
        element = ET.SubElement(link, kind, {"name": kind})
        geometry = ET.SubElement(element, "geometry")
        plane = ET.SubElement(geometry, "plane")
        ET.SubElement(plane, "normal").text = "0 0 1"
        ET.SubElement(plane, "size").text = "100 100"
        if kind == "visual":
            material = ET.SubElement(element, "material")
            ET.SubElement(material, "ambient").text = "0.55 0.55 0.55 1"
            ET.SubElement(material, "diffuse").text = "0.62 0.62 0.62 1"
    return model


def target_model(target, world_from_field):
    x, y = target["field_xy_m"]
    height = float(target["height_m"])
    radius = float(target["radius_m"])
    world_x = world_from_field[0, 0] * x + world_from_field[0, 1] * y + world_from_field[0, 3]
    world_y = world_from_field[1, 0] * x + world_from_field[1, 1] * y + world_from_field[1, 3]
    model = ET.Element("model", {"name": f"test_target_{target['name']}"})
    ET.SubElement(model, "static").text = "true"
    ET.SubElement(model, "pose").text = f"{world_x:.6f} {world_y:.6f} {height / 2:.6f} 0 0 0"
    link = ET.SubElement(model, "link", {"name": "target_link"})
    for kind in ("collision", "visual"):
        element = ET.SubElement(link, kind, {"name": kind})
        geometry = ET.SubElement(element, "geometry")
        cylinder = ET.SubElement(geometry, "cylinder")
        ET.SubElement(cylinder, "radius").text = f"{radius:.6f}"
        ET.SubElement(cylinder, "length").text = f"{height:.6f}"
        if kind == "visual":
            material = ET.SubElement(element, "material")
            color = " ".join(f"{v:.4f}" for v in target["color_rgba"])
            ET.SubElement(material, "ambient").text = color
            ET.SubElement(material, "diffuse").text = color
    return model


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--scenario", type=Path,
                        default=Path(__file__).resolve().parent / "scenario.yaml")
    parser.add_argument("--force", action="store_true")
    args = parser.parse_args()
    scenario_path = args.scenario.resolve()
    root = scenario_path.parent
    config = yaml.safe_load(scenario_path.read_text())

    origin = [float(v) for v in config["field"]["origin_cad_mm"]]
    source_stl = (root / config["source"]["extracted_stl"]).resolve()
    mesh_path = root / "meshes" / "field.stl"
    source_hash = sha256(source_stl)
    if source_hash != config["source"]["extracted_stl_sha256"]:
        raise SystemExit(f"source STL hash mismatch: {source_hash}")
    if args.force or not mesh_path.exists():
        bake_stl(source_stl, mesh_path, origin,
                 "RMUC2026 field, field frame, metres, origin=floor center")
    mesh_hash = sha256(mesh_path)
    mesh_records = read_stl(mesh_path)
    triangles = len(mesh_records)
    mesh_vertices = mesh_records["vertices"].reshape(-1, 3)
    mesh_bounds = {"min": [float(v) for v in mesh_vertices.min(axis=0)],
                   "max": [float(v) for v in mesh_vertices.max(axis=0)]}

    assembly_sdf = (root / config["radar_station"]["assembly_sdf"]).resolve()
    assembly_root = ET.parse(assembly_sdf).getroot()
    assembly_world = assembly_root.find("world")
    station = assembly_world.find("model[@name='radar_station_assembly']")
    if station is None:
        raise SystemExit(f"radar_station_assembly not found in {assembly_sdf}")

    world_from_field = matrix_from_pose(
        config["world_from_field"]["translation_m"],
        float(config["world_from_field"]["yaw_rad"]))
    field_from_world = np.linalg.inv(world_from_field)
    field_size = config["field"]["measured_size_m"]
    nominal_size = config["field"]["nominal_size_m"]

    half_y_measured = field_size[1] / 2.0
    measured_points = {
        "A": [-field_size[0] / 2.0, -half_y_measured, 0.0],
        "B": [field_size[0] / 2.0, -half_y_measured, 0.0],
        "C": [field_size[0] / 2.0, half_y_measured, 0.0],
        "O": [0.0, 0.0, 0.0],
    }
    nominal_points = {
        "A": [-nominal_size[0] / 2.0, -nominal_size[1] / 2.0, 0.0],
        "B": [nominal_size[0] / 2.0, -nominal_size[1] / 2.0, 0.0],
        "C": [nominal_size[0] / 2.0, nominal_size[1] / 2.0, 0.0],
        "O": [0.0, 0.0, 0.0],
    }
    measures = control_measures(measured_points, nominal_points, measured_points)

    official_path = root / "official_placements.json"
    official = json.loads(official_path.read_text()) if official_path.exists() else []
    for entry in official:
        origin_cad = entry.get("origin_cad_mm")
        if not origin_cad:
            entry["field"] = None
            continue
        entry["field"] = {
            "x_m": round(origin_cad[0] / 1000.0, 6),
            "y_m": round((origin_cad[1] - origin[1]) / 1000.0, 6),
            "z_m": round((origin_cad[2] - origin[2]) / 1000.0, 6),
        }

    mesh_uri = "../meshes/field.stl"
    test_targets = config["targets"]["test"]
    camera_targets = config["targets"].get("camera", [])
    for world_name, world_targets in (
            ("field_static", []),
            ("field_single_target", test_targets[:1]),
            ("field_with_targets", test_targets),
            ("field_camera_target", camera_targets)):
        world = world_properties(assembly_world)
        world.append(ground_model())
        world.append(field_model(mesh_uri, world_from_field, field_size))
        world.append(copy.deepcopy(station))
        for target in world_targets:
            world.append(target_model(target, world_from_field))
        sanitize_link_names(world)
        output = root / "worlds" / f"{world_name}.sdf"
        output.parent.mkdir(parents=True, exist_ok=True)
        sdf = ET.Element("sdf", {"version": "1.10"})
        sdf.append(world)
        tree = ET.ElementTree(sdf)
        ET.indent(tree, space="  ")
        tree.write(output, encoding="utf-8", xml_declaration=True)

    layout = {
        "name": config["name"],
        "map_frame": config["map_frame"],
        "length_unit": config["length_unit"],
        "scenario_yaml": scenario_path.name,
        "datum": {
            "official_datum": "missing",
            "temporary_datum": "field origin = measured centre of the 28 x 15 m floor top; "
                               "+X = CAD +X (length), +Y = CAD +Y (width), +Z = up",
            "missing_information": [
                "The STEP file declares only SI_UNIT(.MILLI.,.METRE.) and a CREO assembly; "
                "it has no named field frame, georeference or installation datum.",
                "The radar-station installation pose relative to the field is not in the STEP.",
                "The 17.0 m world->field distance is a P0 nominal choice, not an official value.",
            ],
        },
        "field": {
            "origin_cad_mm": origin,
            "origin_cad_m": [v / 1000.0 for v in origin],
            "nominal_size_m": nominal_size,
            "measured_size_m": field_size,
            "half_extent_m": {"x": field_size[0] / 2.0, "y": field_size[1] / 2.0},
            "axes": config["field"]["axes"],
        },
        "world_from_field": {
            "translation_m": config["world_from_field"]["translation_m"],
            "yaw_rad": config["world_from_field"]["yaw_rad"],
            "pose_world": " ".join(f"{v:.15g}" for v in (
                world_from_field[0, 3], world_from_field[1, 3], world_from_field[2, 3],
                0.0, 0.0, math.atan2(world_from_field[1, 0], world_from_field[0, 0]))),
            "matrix": world_from_field.tolist(),
        },
        "field_from_world": {"matrix": field_from_world.tolist()},
        "radar_station": {
            "assembly_sdf": config["radar_station"]["assembly_sdf"],
            "assembly_sdf_sha256": sha256(assembly_sdf),
            "pose_world": config["radar_station"]["pose_world"],
            "note": config["radar_station"]["note"],
        },
        "control_points": {
            "measured": measured_points,
            "nominal": nominal_points,
            "measures": measures,
        },
        "static_obstacles_official": official,
        "source": {
            "official_step": config["source"]["official_step"],
            "step_sha256": config["source"]["step_sha256"],
            "step_entity_range": config["source"]["step_entity_range"],
            "step_deflection_mm": config["source"]["step_deflection_mm"],
            "extracted_stl": str(source_stl.relative_to(root)),
            "extracted_stl_sha256": source_hash,
        },
        "mesh": {
            "path": str(mesh_path.relative_to(root)),
            "sha256": mesh_hash,
            "triangles": triangles,
            "bounds_m": mesh_bounds,
        },
        "world_files": {
            "static": "worlds/field_static.sdf",
            "single_target": "worlds/field_single_target.sdf",
            "with_targets": "worlds/field_with_targets.sdf",
            "camera_target": "worlds/field_camera_target.sdf",
        },
        "targets": {
            "static_reference_dynamic_targets": [],
            "test": config["targets"]["test"],
        },
        "coverage": {
            "expected_blind_spots": [
                "near-field corners outside the Mid-70 70-degree circular FOV",
                "areas occluded behind the central core and the end bases",
            ],
            "note": "export_reference.py writes the measured coverage and blind-spot cells.",
        },
    }
    layout_path = root / "layout.json"
    layout_path.write_text(json.dumps(layout, indent=2, ensure_ascii=False) + "\n")
    print(json.dumps({
        "layout": str(layout_path),
        "mesh": str(mesh_path.relative_to(root)),
        "mesh_sha256": mesh_hash,
        "triangles": triangles,
        "worlds": layout["world_files"],
        "control_measures": measures,
    }, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
