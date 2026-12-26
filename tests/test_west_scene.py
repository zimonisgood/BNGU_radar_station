"""默认场景必须保留西侧装配、分色场地和两台有编号的机器人。"""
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
    subprocess.run([sys.executable, str(SIM / "scenarios/rmuc2026_radar_baseline/generate.py"),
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
    field = scene.find(".//model[@name='rmuc2026_field']")
    assert len({e.text for e in field.findall(".//visual/material/diffuse")}) == 5
    for number in (3, 4):
        robot = scene.find(f".//model[@name='rmua19_red{number}']")
        textures = robot.findall(".//albedo_map")
        assert textures and all(t.text.endswith(f"small_num{number}.png") for t in textures)
        for item in textures + robot.findall(".//uri"):
            assert Path(unquote(urlparse(item.text).path)).is_file()


def test_rviz_field_colors():
    view = yaml.safe_load((SIM / "p0.rviz").read_text())["Visualization Manager"]
    assert view["Global Options"]["Fixed Frame"] == "field"
    cloud = next(d for d in view["Displays"] if d.get("Topic", {}).get("Value") == "/livox/lidar/points")
    assert cloud["Enabled"] and cloud["Color Transformer"] == "AxisColor"
    assert cloud["Axis"] == "Z" and cloud["Use Fixed Frame"]
