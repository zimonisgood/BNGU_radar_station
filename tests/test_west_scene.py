"""默认场景使用 2027 场地，保留西侧装配和两台位置、模型不变的机器人。"""
import hashlib
import json
from pathlib import Path
import subprocess
import sys
from urllib.parse import unquote, urlparse
import xml.etree.ElementTree as ET

import yaml


ROOT = Path(__file__).resolve().parents[1]
SIM = ROOT / "simulation"


def test_west_scene(tmp_path):
    station = tmp_path / "station.json"
    station.write_text(json.dumps({"tf": [["world", "radar_station_link", [0.0] * 6]]}))
    subprocess.run([sys.executable, str(SIM / "scenarios/rmuc2027_radar_baseline/generate.py"),
                    str(station), str(tmp_path), "robots"], check=True)
    layout = json.loads((tmp_path / "west.layout.json").read_text())
    empty = ET.parse(tmp_path / layout["world_files"]["static"])
    assert not any(m.get("name").startswith("rmua19_") for m in empty.iter("model"))
    scene = ET.parse(tmp_path / "robots.sdf")
    pose = scene.findtext(".//model[@name='radar_station_assembly']/pose")
    manifest = json.loads((SIM / "maps/west.manifest.json").read_text())
    assert list(map(float, pose.split())) == layout["radar_station"] == manifest["scenario"]["radar_station"]
    assert layout["radar_station"][:3] == [-15.5, 0.0, 3.84]
    pcd = SIM / "maps" / manifest["pcd"]["path"]
    assert hashlib.sha256(pcd.read_bytes()).hexdigest() == manifest["pcd"]["sha256"]
    field = scene.find(".//model[@name='rmuc2027_field']")
    assert len({e.text for e in field.findall(".//visual/material/diffuse")}) == 42
    collision = field.find(".//collision[@name='field_collision']")
    assert collision is not None and collision.find("geometry/box") is None
    collision_uri = collision.findtext("geometry/mesh/uri")
    assert collision_uri and collision_uri.endswith("field_collision.stl")
    collision_path = Path(unquote(urlparse(collision_uri).path))
    assert collision_path.is_file()
    data = collision_path.read_bytes()
    import struct
    count = struct.unpack_from("<I", data, 80)[0]
    vertices = [
        struct.unpack_from("<3f", data, 84 + i * 50 + 12 + 12 * k)
        for i in range(count) for k in range(3)
    ]
    zs = [v[2] for v in vertices]
    assert max(zs) - min(zs) > 1.0, "2027 collision must have height, not a flat slab"
    for number, x in ((3, -2.0), (4, -2.0)):
        robot = scene.find(f".//model[@name='rmua19_red{number}']")
        assert list(map(float, robot.findtext("pose").split())) == [
            x, -2.0 if number == 3 else 2.0, 0.38, 0.0, 0.0, 2.69]
        textures = robot.findall(".//albedo_map")
        assert textures and all(t.text.endswith(f"small_num{number}.png") for t in textures)
        for item in textures + robot.findall(".//uri"):
            assert Path(unquote(urlparse(item.text).path)).is_file()


def test_2027_reference_and_palette():
    layout = json.loads((SIM / "scenarios/rmuc2027_field/layout.json").read_text())
    palette = layout["mesh"]["palette"]
    assert len(palette) == 42
    for entry in palette:
        mesh = SIM / "scenarios/rmuc2027_field/meshes" / entry["file"]
        assert mesh.is_file()
        assert hashlib.sha256(mesh.read_bytes()).hexdigest() == entry["sha256"]
    manifest = json.loads((SIM / "maps/rmuc2027_field.manifest.json").read_text())
    assert manifest["scenario"]["name"] == "rmuc2027_field"
    pcd = SIM / "maps" / manifest["pcd"]["path"]
    assert hashlib.sha256(pcd.read_bytes()).hexdigest() == manifest["pcd"]["sha256"]
    assert manifest["dynamic_target_ids"] == []


def test_rviz_field_colors():
    view = yaml.safe_load((SIM / "p0.rviz").read_text())["Visualization Manager"]
    assert view["Global Options"]["Fixed Frame"] == "field"
    cloud = next(d for d in view["Displays"] if d.get("Topic", {}).get("Value") == "/livox/lidar/points")
    assert cloud["Enabled"] and cloud["Color Transformer"] == "AxisColor"
    assert cloud["Axis"] == "Z" and cloud["Use Fixed Frame"]
