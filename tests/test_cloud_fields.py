"""记录、建图、Gazebo 输入共享的 PointCloud2 边界条件。"""
from pathlib import Path
import struct
import sys

import numpy as np
import pytest
from sensor_msgs.msg import PointCloud2, PointField

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "scripts"))
sys.path.insert(0, str(ROOT / "simulation"))
from cloud_fields import cloud_xyz
from pointcloud_adapter import to_xyzi
from record_pcd import extract_points


def cloud():
    msg = PointCloud2(
        height=2, width=1, point_step=12, row_step=16, is_bigendian=True, is_dense=True,
        fields=[PointField(name=k, offset=i * 4, datatype=PointField.FLOAT32, count=1)
                for i, k in enumerate("xyz")],
        data=struct.pack(">fff4xfff4x", 1, 2, 3, 4, 5, float("inf")))
    msg.header.frame_id = "lidar_link"
    msg.header.stamp.nanosec = 91
    return msg


def test_padded_big_endian_keeps_source_and_stamp():
    msg = cloud()
    original = bytes(msg.data)
    converted = to_xyzi(msg)
    assert converted.header == msg.header
    assert converted.row_step == 16 and not converted.is_bigendian
    np.testing.assert_array_equal(cloud_xyz(converted), [[1, 2, 3], [4, 5, np.inf]])
    assert np.all(np.frombuffer(converted.data, "<f4")[3::4] == 0)
    points, _ = extract_points(msg, True, False, False)
    assert points["x"].tolist() == [1.0]
    assert bytes(msg.data) == original


def test_invalid_row_or_field_rejected():
    msg = cloud()
    msg.row_step = 8
    with pytest.raises(ValueError):
        to_xyzi(msg)
    msg = cloud()
    msg.fields.pop()
    with pytest.raises(ValueError):
        to_xyzi(msg)


def test_empty_cloud_preserves_shape():
    msg = cloud()
    msg.width = msg.row_step = 0
    msg.data = b""
    assert cloud_xyz(msg).shape == (0, 3)
    assert to_xyzi(msg).width == 0
