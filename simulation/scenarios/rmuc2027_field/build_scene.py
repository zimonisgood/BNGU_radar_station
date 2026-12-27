#!/usr/bin/env python3
"""Build the RMUC 2027 static field worlds from the official STEP-derived meshes.

The field mesh keeps the STEP face colours and is built into the temporary
``field`` frame (metres): origin on the centreline floor top, +X along the
field's long side, +Y along the short side, +Z up.  Collision uses the
simplified terrain mesh (``field_collision.stl``), not a flat slab.
"""
import argparse
import copy
import hashlib
import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import yaml


def sha256(path):
    digest = hashlib.sha256()
    with Path(path).open("rb") as handle:
        for chunk in iter(lambda: handle.read(1 << 20), b""):
            digest.update(chunk)
    return digest.hexdigest()


def matrix_from_pose(xyz, yaw):
    c, s = math.cos(yaw), math.sin(yaw)
    return [[c, -s, 0.0, xyz[0]],
            [s, c, 0.0, xyz[1]],
            [0.0, 0.0, 1.0, xyz[2]],
            [0.0, 0.0, 0.0, 1.0]]


def sanitize_link_names(world):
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


def field_model(palette, world_from_field):
    model = ET.Element("model", {"name": "rmuc2027_field"})
    ET.SubElement(model, "static").text = "true"
    ET.SubElement(model, "pose").text = " ".join(
        f"{value:.15g}" for value in (world_from_field[0][3], world_from_field[1][3],
                                     world_from_field[2][3], 0.0, 0.0,
                                     math.atan2(world_from_field[1][0], world_from_field[0][0])))
    link = ET.SubElement(model, "link", {"name": "field_link"})
    for entry in palette["palette"]:
        color = entry["color"]
        rgba = f"{color[0]:.6f} {color[1]:.6f} {color[2]:.6f} 1"
        visual = ET.SubElement(link, "visual", {"name": f"field_color_{entry['index']:02d}"})
        geometry = ET.SubElement(visual, "geometry")
        mesh = ET.SubElement(geometry, "mesh")
        ET.SubElement(mesh, "uri").text = f"../meshes/{entry['file']}"
        ET.SubElement(mesh, "scale").text = "1 1 1"
        material = ET.SubElement(visual, "material")
        ET.SubElement(material, "ambient").text = rgba
        ET.SubElement(material, "diffuse").text = rgba
        ET.SubElement(material, "specular").text = "0.08 0.08 0.08 1"
    collision = ET.SubElement(link, "collision", {"name": "field_collision"})
    cgeometry = ET.SubElement(collision, "geometry")
    cmesh = ET.SubElement(cgeometry, "mesh")
    ET.SubElement(cmesh, "uri").text = f"../meshes/{palette['collision']['file']}"
    ET.SubElement(cmesh, "scale").text = "1 1 1"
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
    world_x = world_from_field[0][0] * x + world_from_field[0][1] * y + world_from_field[0][3]
    world_y = world_from_field[1][0] * x + world_from_field[1][1] * y + world_from_field[1][3]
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
    palette = json.loads((root / "meshes" / "palette.json").read_text())
    assembly_sdf = (root / config["radar_station"]["assembly_sdf"]).resolve()
    assembly_world = ET.parse(assembly_sdf).getroot().find("world")
    station = assembly_world.find("model[@name='radar_station_assembly']")
    if station is None:
        raise SystemExit(f"radar_station_assembly not found in {assembly_sdf}")

    world_from_field = matrix_from_pose(
        config["world_from_field"]["translation_m"],
        float(config["world_from_field"]["yaw_rad"]))
    field_size = config["field"]["measured_size_m"]
    nominal_size = config["field"]["nominal_size_m"]
    half_x, half_y = field_size[0] / 2.0, field_size[1] / 2.0
    measured_points = {
        "A": [-half_x, -half_y, 0.0], "B": [half_x, -half_y, 0.0],
        "C": [half_x, half_y, 0.0], "O": [0.0, 0.0, 0.0],
    }
    nominal_points = {
        "A": [-nominal_size[0] / 2.0, -nominal_size[1] / 2.0, 0.0],
        "B": [nominal_size[0] / 2.0, -nominal_size[1] / 2.0, 0.0],
        "C": [nominal_size[0] / 2.0, nominal_size[1] / 2.0, 0.0],
        "O": [0.0, 0.0, 0.0],
    }

    def distance(a, b):
        return math.sqrt(sum((a[i] - b[i]) ** 2 for i in range(3)))

    def direction_deg(a, b):
        return math.degrees(math.atan2(b[1] - a[1], b[0] - a[0])) % 360.0

    measures = {}
    for name, (p, q) in {"AB": (measured_points["A"], measured_points["B"]),
                         "BC": (measured_points["B"], measured_points["C"]),
                         "AC": (measured_points["A"], measured_points["C"])}.items():
        nominal_distance = distance(nominal_points[name[0]], nominal_points[name[1]])
        measured_distance = distance(p, q)
        nominal_direction = direction_deg(nominal_points[name[0]], nominal_points[name[1]])
        measured_direction = direction_deg(p, q)
        measures[name] = {
            "nominal_m": round(nominal_distance, 6),
            "measured_m": round(measured_distance, 6),
            "distance_error_m": round(measured_distance - nominal_distance, 6),
            "nominal_direction_deg": round(nominal_direction, 4),
            "measured_direction_deg": round(measured_direction, 4),
            "direction_error_deg": round(measured_direction - nominal_direction, 4),
        }

    test_targets = config["targets"]["test"]
    camera_targets = config["targets"].get("camera", [])
    for world_name, world_targets in (
            ("field_static", []),
            ("field_single_target", test_targets[:1]),
            ("field_with_targets", test_targets),
            ("field_camera_target", camera_targets)):
        world = world_properties(assembly_world)
        world.append(ground_model())
        world.append(field_model(palette, world_from_field))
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
            "temporary_datum": "field origin = measured centre of the 28 x 15 m floor "
                               "top on the centreline; +X = CAD +X (length), +Y = CAD +Y "
                               "(width), +Z = up",
            "missing_information": [
                "The STEP file declares SI_UNIT(.MILLI.,.METRE.) and a CREO assembly; "
                "it has no named field frame, georeference or installation datum.",
                "The radar-station installation pose relative to the field is not in the STEP.",
                "The 17.0 m world->field distance is a P0 nominal choice, not an official value.",
            ],
        },
        "field": {
            "origin_cad_mm": config["field"]["origin_cad_mm"],
            "origin_cad_m": [v / 1000.0 for v in config["field"]["origin_cad_mm"]],
            "nominal_size_m": nominal_size,
            "measured_size_m": field_size,
            "half_extent_m": {"x": half_x, "y": half_y},
            "axes": config["field"]["axes"],
        },
        "world_from_field": {
            "translation_m": config["world_from_field"]["translation_m"],
            "yaw_rad": config["world_from_field"]["yaw_rad"],
            "pose_world": " ".join(f"{v:.15g}" for v in (
                world_from_field[0][3], world_from_field[1][3], world_from_field[2][3],
                0.0, 0.0, math.atan2(world_from_field[1][0], world_from_field[0][0]))),
            "matrix": world_from_field,
        },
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
        "static_obstacles_official": [],
        "source": {
            "official_step": config["source"]["official_step"],
            "step_sha256": config["source"]["step_sha256"],
            "step_md5": config["source"]["step_md5"],
            "step_entity_range": config["source"].get("step_entity_range", []),
            "step_deflection_mm": config["source"].get("step_deflection_mm", 80),
            "note": config["source"]["note"],
        },
        "mesh": {
            "palette": palette["palette"],
            "collision": palette["collision"],
            "bounds_m": palette.get("bounds_m"),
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
    (root / "layout.json").write_text(json.dumps(layout, indent=2, ensure_ascii=False) + "\n")
    print(json.dumps({"layout": str(root / "layout.json"), "worlds": layout["world_files"],
                      "colors": len(palette["palette"])}, indent=2, ensure_ascii=False))


if __name__ == "__main__":
    main()
