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
    station.write_text(json.dumps({"tf": [["world", "radar_station_link", [0.0] * 6]], "K_opencv": [[1702.9,0,961.6583],[0,1702.7,659.463],[0,0,1]], "image_size_hw": [1200,1920]}))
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
            x, -2.0 if number == 3 else 2.0, 0.324, 0.0, 0.0, 2.69]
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


def test_moving_scene_uses_wheel_drive(tmp_path):
    station = tmp_path / "station.json"
    station.write_text(json.dumps({
        "tf": [["world", "radar_station_link", [0.0] * 6]],
        "K_opencv": [[1702.9, 0, 961.6583], [0, 1702.7, 659.463], [0, 0, 1]],
        "image_size_hw": [1200, 1920]}))
    subprocess.run([sys.executable, str(SIM / "scenarios/rmuc2027_radar_baseline/generate.py"),
                    str(station), str(tmp_path), "moving"], check=True)
    route = json.loads((SIM / "routes/east_spawn_route.json").read_text())
    scene = ET.parse(tmp_path / "robots.sdf")
    moving = scene.find(".//model[@name='rmua19_red3']")
    start = list(map(float, moving.findtext("pose").split()))
    assert start[:3] == route["start"][:3] and abs(start[5] - route["start"][3]) < 1e-9
    assert moving.findtext("static") == "false"
    drive = next(p for p in moving.findall("plugin")
                 if p.get("name") == "gz::sim::systems::DiffDrive")
    joints = {item.text for item in drive if item.tag.endswith("_joint")}
    assert joints == {"front_left_wheel_joint", "front_right_wheel_joint",
                      "rear_left_wheel_joint", "rear_right_wheel_joint"}
    assert drive.findtext("topic") == "/simulation/R3/cmd_vel"
    for joint in moving.findall("joint"):
        expected = "revolute" if "wheel_joint" in joint.get("name") else "fixed"
        assert joint.get("type") == expected
    frictions = moving.findall(".//surface/friction/ode")
    assert frictions and all(item.findtext("mu") == "1.0" for item in frictions)
    plugins = {p.get("name") for p in moving.findall("plugin")}
    assert {"gz::sim::systems::PosePublisher",
            "gz::sim::systems::JointStatePublisher"} <= plugins
    static = scene.find(".//model[@name='rmua19_red4']")
    assert static.findtext("static") == "true"
    assert list(map(float, static.findtext("pose").split())) == [
        -2.0, 2.0, 0.324, 0.0, 0.0, 2.69]


def test_east_spawn_route_stays_on_east_ground():
    import math
    route = json.loads((SIM / "routes/east_spawn_route.json").read_text())
    assert route["frame"] == "field"
    waypoints = route["waypoints"]
    assert len(waypoints) >= 100 and waypoints[0] == [12.0, 2.0]
    assert all(-13.5 < x < 13.5 and -7.4 < y < 7.4 for x, y in waypoints)
    steps = [math.dist(a, b) for a, b in zip(waypoints, waypoints[1:])]
    assert max(steps) <= 0.26 and min(steps) > 0.02
    stops = route["stops"]
    indices = [item["waypoint"] for item in stops]
    assert indices == sorted(set(indices)) and indices[-1] == len(waypoints) - 1
    assert all(0 <= index < len(waypoints) and item["hold_s"] > 0
               for index, item in zip(indices, stops))
    # 2027 场地的 NE/SW 波纹连接段不在这条轮驱路线内。
    for x, y in waypoints:
        assert not (6.2 < x < 9.0 and 5.35 < y < 7.5)
        assert not (-9.0 < x < -6.2 and -7.5 < y < -5.35)
