"""Expose simulation XYZ as the existing PCL PointXYZI input."""
from pathlib import Path
import sys

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField


sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from cloud_fields import cloud_fields


def to_xyzi(msg):
    names = ["x", "y", "z", "intensity"]
    has_intensity = any(f.name == "intensity" for f in msg.fields)
    fields = cloud_fields(msg, names if has_intensity else names[:3])
    if has_intensity and all(column.dtype == np.dtype("<f4") for column in fields.values()):
        return msg
    values = np.zeros((msg.height * msg.width, 4), dtype="<f4")
    for index, column in enumerate(fields.values()):
        values[:, index] = column
    return PointCloud2(
        header=msg.header, height=msg.height, width=msg.width,
        fields=[PointField(name=name, offset=4*i, datatype=PointField.FLOAT32, count=1)
                for i, name in enumerate(names)],
        is_bigendian=False, point_step=16, row_step=16*msg.width,
        data=values.tobytes(), is_dense=msg.is_dense)


class Adapter(Node):
    def __init__(self):
        super().__init__("simulation_pointcloud_adapter")
        source = self.declare_parameter("input_topic", "/livox/lidar/points").value
        destination = self.declare_parameter("output_topic", "/livox/lidar").value
        if source == destination:
            raise ValueError("Input and output topics must differ")
        self.publisher = self.create_publisher(PointCloud2, destination, 10)
        self.subscription = self.create_subscription(PointCloud2, source, self.receive, qos_profile_sensor_data)

    def receive(self, msg):
        try:
            self.publisher.publish(to_xyzi(msg))
        except (ValueError, TypeError, AssertionError) as error:
            self.get_logger().error(f"Dropping invalid Gazebo cloud: {error}", throttle_duration_sec=2.0)


def main():
    rclpy.init()
    node = Adapter()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
