import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """启动 tracker_node、track_viz_node 和 RViz。

    配合 JSONL 回放:
      ros2 launch tracking tracker_debug.launch.py
      ./scripts/cluster_replay.sh \
          --input cluster_recordings/robot_moving.jsonl --rate 10
    """
    share = get_package_share_directory("tracking")
    config = os.path.join(share, "config", "tracker_params.yaml")
    rviz_config = os.path.join(share, "config", "tracker_debug.rviz")

    flip_tf = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="livox_flip_tf",
        arguments=[
            "--x", "0", "--y", "0", "--z", "0",
            "--roll", "3.14159", "--pitch", "0", "--yaw", "0",
            "--frame-id", "base_link", "--child-frame-id", "livox_frame",
        ],
    )
    tracker = Node(
        package="tracking",
        executable="tracker_node",
        name="tracker_node",
        output="screen",
        parameters=[config],
    )
    viz = Node(
        package="tracking",
        executable="track_viz_node",
        name="track_viz_node",
        output="screen",
        parameters=[config],
    )
    rviz = Node(
        package="rviz2",
        executable="rviz2",
        name="rviz2_tracking_debug",
        arguments=["-d", rviz_config],
        output="screen",
        condition=IfCondition(LaunchConfiguration("rviz")),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "rviz", default_value="true",
            description="是否启动 RViz"),
        flip_tf,
        tracker,
        viz,
        rviz,
    ])
