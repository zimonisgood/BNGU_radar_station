import os
import pty
import select
import struct
import time

import rclpy
from radar_interfaces.msg import ResolvedTarget, ResolvedTargetArray

from referee_bridge.node import RefereeBridge
from referee_bridge.protocol import encode_frame, project_slots

# Computed independently with the V1.0.0 appendix lookup tables.
GOLDEN = bytes.fromhex(
    "a53000ff280503"
    "00000000 00000000 dc05b603 00000000 00000000 00000000"
    "00000000 00000000 00000000 b0048a02 00000000 00000000"
    "f39c"
)


def test_wire_layout():
    assert encode_frame({"R3": (1500, 950), "B4": (1200, 650)}, "B", 255) == GOLDEN
    poses = {f"{team}{i}": (i, y) for team, y in [("R", 1), ("B", 2)] for i in range(1, 8)}
    data = encode_frame(poses, "R", 0)[7:-2]
    assert list(struct.iter_unpack("<HH", data)) == [
        (i, y if i else 0) for y in (2, 1) for i in (1, 0, 3, 4, 0, 7)]


def test_projection():
    slots = {k: dict(x_m=x, y_m=y) for k, x, y in [
        ("R3", 1, 2), ("B2", 0, 0), ("R7", 0, 14), ("R1", 0, 15),
        ("B4", 15, -14), ("B7", float("nan"), 1)]}
    assert project_slots(slots, (14, 0, 90)) == (
        {"R3": (1200, 100), "B4": (2800, 1500)},
        {"B2": "unsupported_id", "R7": "reserved_origin",
         "R1": "outside_field", "B7": "outside_field"})


def sample(node):
    msg = ResolvedTargetArray()
    msg.header.frame_id = "field"
    msg.header.stamp = node.get_clock().now().to_msg()
    for team, robot, x, y in [("R", 3, 1.0, 2.0), ("B", 4, -2.0, -1.0)]:
        item = ResolvedTarget(team=team, robot_id=robot, identity_valid=True)
        item.target.track_id = robot
        item.target.valid = True
        item.target.header = msg.header
        item.identity_stamp = msg.header.stamp
        item.target.pose.pose.position.x = x
        item.target.pose.pose.position.y = y
        msg.targets.append(item)
    return msg


def test_serial_output(tmp_path):
    master, slave = pty.openpty()
    port = tmp_path / "referee"
    rclpy.init(args=["--ros-args", "-p", "dry_run:=false", "-p", "own_team:=B",
                      "-p", f"serial_port:={port}"])
    node = RefereeBridge()
    try:
        node.seq = 255
        node.receive(sample(node))
        node.tick()
        assert node.error and node.seq == 255
        port.symlink_to(os.ttyname(slave))
        node.retry_at = node.next_tick = 0
        node.receive(sample(node))
        node.tick()
        assert select.select([master], [], [], 0.1)[0]
        assert os.read(master, 1024) == GOLDEN
        assert node.seq == 0 and not node.error
        node.tick()
        assert not select.select([master], [], [], 0.15)[0]
        time.sleep(0.06)
        node.tick()
        assert select.select([master], [], [], 0.1)[0]
        assert os.read(master, 1024)[3] == 0
        node.latest.header.stamp.sec -= 1
        node.next_tick = 0
        node.tick()
        assert not select.select([master], [], [], 0.05)[0]
    finally:
        node.destroy_node()
        rclpy.shutdown()
        os.close(master)
        os.close(slave)


def test_preview_never_opens_serial(monkeypatch):
    def unexpected_open(*args, **kwargs):
        raise AssertionError("dry run opened a port")

    monkeypatch.setattr("referee_bridge.node.serial.Serial", unexpected_open)
    rclpy.init(args=[])
    node = RefereeBridge()
    try:
        node.receive(sample(node))
        node.tick()
        assert node.seq == 1 and node.link is None
    finally:
        node.destroy_node()
        rclpy.shutdown()
