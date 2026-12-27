"""Create two rule-based placement worlds with one sensor assembly and two platforms each."""
import copy
import json
from math import pi, radians
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

root = Path(__file__).resolve().parent
source = root.parent / "rmuc2027_field/worlds/field_static.sdf"
old_meta, output = Path(sys.argv[1]), Path(sys.argv[2])
output.mkdir(parents=True, exist_ok=True)


def put(node, name, value):
    el = node.find(name)
    if el is None:
        el = ET.SubElement(node, name)
    el.text = str(value)


def box(model, name, size, position, color):
    link = ET.SubElement(model, "link", name=name)
    put(link, "pose", f"{position} 0 0 0")
    for kind in ("visual", "collision"):
        item = ET.SubElement(link, kind, name=f"{name}_{kind}")
        geometry = ET.SubElement(ET.SubElement(item, "geometry"), "box")
        put(geometry, "size", size)
        if kind == "visual":
            mat = ET.SubElement(item, "material")
            put(mat, "ambient", color)
            put(mat, "diffuse", color)


def absolute_mesh_uris(model, world_path):
    for uri in model.iter("uri"):
        if not uri.text:
            continue
        text = uri.text.strip()
        if text.startswith("file:") or text.startswith("model:") or text.startswith("package:"):
            continue
        path = Path(text)
        if not path.is_absolute():
            uri.text = (world_path.parent / path).resolve().as_uri()


for side in (-1, 1):
    xml = ET.parse(source)
    world = xml.find("world")
    # This new variant uses field coordinates as world coordinates.
    field = world.find("model[@name='rmuc2027_field']")
    if field is None:
        raise SystemExit(f"rmuc2027_field model not found in {source}")
    put(field, "pose", "0 0 0 0 0 0")
    absolute_mesh_uris(field, source)
    scene = world.find("scene")
    put(scene, "grid", "false")
    put(scene, "ambient", ".43 .45 .50 1")
    put(scene, "background", ".74 .82 .90 1")
    light = ET.SubElement(world, "light", name="daylight", type="directional")
    put(light, "direction", "-.55 .3 -1")
    put(light, "diffuse", ".9 .9 .9 1")
    put(light, "cast_shadows", "true")
    station = world.find("model[@name='radar_station_assembly']")
    world.remove(station)
    meta = json.loads(old_meta.read_text())
    meta["tf"][0] = ["world", "radar_station_link",
                     [15.50*side, 0.0, 3.84, pi/2, radians(14), pi if side > 0 else 0.0]]
    meta["tf"].insert(1, ["world", "field", [0.0]*6])
    for end in (-1, 1):
        suffix = "east" if end > 0 else "west"
        x = 15.50 * end
        mount = ET.SubElement(world, "model", name=f"radar_platform_{suffix}")
        put(mount, "static", "true")
        put(mount, "pose", f"{x} 0 0 0 0 0")
        box(mount, "deck", "1.16 3.40 .12", "0 0 2.44", ".21 .34 .42 1")
        for name, y in (("left", -1.56), ("right", 1.56)):
            box(mount, f"leg_{name}", "1.04 .22 2.38", f"0 {y} 1.19", ".25 .30 .34 1")
        for name, rail_x in (("front", -.54), ("back", .54)):
            box(mount, f"rail_{name}", ".055 3.40 .055", f"{rail_x} 0 3.5725", ".75 .49 .13 1")
            for index, y in enumerate((-1.66, -.83, 0, .83, 1.66)):
                box(mount, f"post_{name}_{index}", ".045 .045 1.10", f"{rail_x} {y} 3.05", ".65 .41 .11 1")
        if end == side:
            pose = meta["tf"][0][2]
            put(station, "pose", " ".join(str(v) for v in pose))
            world.append(station)
    ET.indent(xml)
    name = "east" if side > 0 else "west"
    xml.write(output / f"{name}.sdf", encoding="utf-8", xml_declaration=True)
    (output / f"{name}.json").write_text(json.dumps(meta, indent=2) + "\n")

# 导出参考点云时沿用本场景的坐标系和装配位姿。
layout = json.loads((source.parent.parent / "layout.json").read_text())
west = json.loads((output / "west.json").read_text())
reference = {
    "name": "rmuc2027_west", "field": layout["field"], "map_frame": "field",
    "length_unit": "m", "world_from_field": {"pose_world": "0 0 0 0 0 0"},
    "radar_station": west["tf"][0][2], "world_files": {"static": "west.sdf"},
    "mesh": layout.get("mesh"),
}
(output / "west.layout.json").write_text(json.dumps(reference, indent=2) + "\n")

# 单独保留无车世界，避免把机器人采进背景地图。机器人与位姿保持原样。
if len(sys.argv) > 3 and sys.argv[3] == "robots":
    assets = root.parents[1] / "models/rmua19"
    xml = ET.parse(output / "west.sdf")
    for number, pose in [(3, "-2.0 -2.0 0.38 0 0 2.69"),
                         (4, "-2.0 2.0 0.38 0 0 2.69")]:
        robot = ET.parse(assets / "robot.sdf").find("model")
        robot.set("name", f"rmua19_red{number}")
        put(robot, "pose", pose)
        for tag in ("uri", "albedo_map", "emissive_map"):
            for item in robot.iter(tag):
                path = assets / item.text.replace("small_num3", f"small_num{number}")
                item.text = path.resolve(strict=True).as_uri()
        xml.find("world").append(robot)
    ET.indent(xml)
    xml.write(output / "robots.sdf", encoding="utf-8", xml_declaration=True)
