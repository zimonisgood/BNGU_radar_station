"""Measure real P0 traffic and fail if any required interface is unavailable."""
import argparse
import json
from pathlib import Path
import time

import numpy as np
import rclpy
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from tf2_ros import Buffer, TransformListener


def seconds(stamp):
    return stamp.sec + stamp.nanosec / 1e9


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("metadata", type=Path)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    meta = json.loads(args.metadata.read_text())
    rclpy.init()
    node = rclpy.create_node("p0_probe", parameter_overrides=[Parameter("use_sim_time", value=True)])
    tf = Buffer()
    listener = TransformListener(tf, node)
    topics = {
        "/livox/lidar/points": PointCloud2, "/livox/lidar": PointCloud2,
        "/preprocess/roi": PointCloud2, "/preprocess/valid": PointCloud2,
        "/camera/image_raw": Image, "/camera/camera_info": CameraInfo,
        "/camera/lidar_overlay": Image, "/clock": Clock,
    }
    stats = {topic: [] for topic in topics}
    cloud_sizes = {}
    retained = {}

    def callback(topic, msg):
        stamp = msg.clock if topic == "/clock" else msg.header.stamp
        stats[topic].append((seconds(stamp), time.monotonic()))
        if isinstance(msg, PointCloud2):
            fields = {field.name: field.offset for field in msg.fields}
            assert {"x", "y", "z"}.issubset(fields)
            assert msg.header.frame_id == "lidar_link"
            cloud_sizes.setdefault(topic, []).append(msg.width * msg.height)
            if topic in {"/livox/lidar/points", "/livox/lidar"}:
                xyz = np.column_stack([np.ndarray(
                    (msg.height, msg.width), dtype="<f4", buffer=msg.data,
                    offset=fields[axis], strides=(msg.row_step, msg.point_step)
                ).ravel() for axis in "xyz"])
                assert len(xyz) == 10000 and np.isfinite(xyz).all(axis=1).sum() > 0
                key = (topic, stamp.sec, stamp.nanosec)
                retained[key] = xyz
                if topic == "/livox/lidar":
                    assert "intensity" in fields
                    intensity = np.ndarray((msg.height, msg.width), dtype="<f4", buffer=msg.data,
                                           offset=fields["intensity"], strides=(msg.row_step, msg.point_step))
                    assert not intensity.any()
        if isinstance(msg, Image):
            assert msg.header.frame_id == "camera_optical_frame"
            assert [msg.height, msg.width] == meta["image_size_hw"] and msg.encoding == "rgb8"
            assert len(msg.data) == msg.height * msg.step
        if isinstance(msg, CameraInfo):
            assert msg.header.frame_id == "camera_optical_frame"
            assert [msg.height, msg.width] == meta["image_size_hw"]
            assert msg.distortion_model == "plumb_bob"
            np.testing.assert_allclose(np.array(msg.k).reshape(3, 3), meta["K_opencv"])
            np.testing.assert_allclose(msg.d, meta["D_plumb_bob"])

    for topic, typ in topics.items():
        qos = qos_profile_sensor_data if topic == "/clock" else 10
        node.create_subscription(typ, topic, lambda m, t=topic: callback(t, m), qos)

    warmup = time.monotonic() + 20
    while not all(stats.values()) and time.monotonic() < warmup:
        rclpy.spin_once(node, timeout_sec=.2)
    for values in (*stats.values(), *cloud_sizes.values()):
        values.clear()
    retained.clear()
    duration = 10
    deadline = time.monotonic() + duration
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=.2)

    report = {}
    for topic, samples in stats.items():
        assert len(samples) >= 10, f"{topic} received only {len(samples)} messages"
        sim = samples[-1][0] - samples[0][0]
        wall = samples[-1][1] - samples[0][1]
        assert sim >= 0 and wall > 0
        report[topic] = {"messages": len(samples), "wall_hz": round((len(samples)-1)/wall, 2),
                         "sim_hz": round((len(samples)-1)/sim, 2) if sim else None}
        if topic in cloud_sizes:
            assert min(cloud_sizes[topic]) > 0
            report[topic]["points_range"] = [min(cloud_sizes[topic]), max(cloud_sizes[topic])]

    matched = 0
    for (topic, sec, nsec), xyz in retained.items():
        other = retained.get(("/livox/lidar", sec, nsec))
        if topic == "/livox/lidar/points" and other is not None:
            np.testing.assert_array_equal(xyz, other)
            matched += 1
    assert matched > 10
    assert set(stamp for stamp, _ in stats["/preprocess/roi"]) & set(
        stamp for stamp, _ in stats["/preprocess/valid"])
    assert node.get_clock().ros_time_is_active
    clock_error = abs(node.get_clock().now().nanoseconds / 1e9 - stats["/clock"][-1][0])
    assert clock_error < .1
    transform = tf.lookup_transform("camera_optical_frame", "lidar_link", Time()).transform
    actual = np.eye(4)
    q, t = transform.rotation, transform.translation
    actual[:3, :3] = Rotation.from_quat([q.x, q.y, q.z, q.w]).as_matrix()
    actual[:3, 3] = [t.x, t.y, t.z]
    error = np.max(np.abs(actual - np.array(meta["T_camera_optical_from_lidar"])))
    assert error < 1e-8
    for frame in ("radar_station_link", "lidar_link", "camera_link", "camera_optical_frame"):
        assert tf.can_transform("world", frame, Time()), frame
    result = {"duration_wall_target_sec": duration, "topics": report,
              "matched_unchanged_xyz_frames": matched, "sim_clock_delta_sec": clock_error,
              "extrinsic_max_abs_error": float(error)}
    output = json.dumps(result, indent=2) + "\n"
    print(output, end="")
    if args.output:
        args.output.write_text(output)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
