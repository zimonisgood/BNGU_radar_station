import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    """启动目标仲裁器。

    正常数据流:
      /target/fused  (LiDAR + 相机融合)
      /target/position (LiDAR)
      /target/camera (相机)
        -> /target/selected
    """
    config = os.path.join(
        get_package_share_directory("arbiter"),
        "config", "arbiter_params.yaml")
    return LaunchDescription([
        Node(
            package="arbiter",
            executable="target_arbiter_node",
            name="target_arbiter",
            output="screen",
            parameters=[config],
        ),
    ])
