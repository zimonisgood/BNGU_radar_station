import os
from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    """启动 camera_ros_node。

    测试图（默认）:
      ros2 launch camera camera_debug.launch.py

    真实 Hik 相机:
      ros2 launch camera camera_debug.launch.py \
          camera_mode:=hik infer_backend:=opencv_dnn

    ROS 图像 + CameraInfo + TF（独立相机定位）:
      ros2 launch camera camera_debug.launch.py \
          camera_mode:=ros_image image_topic:=/camera/image_raw \
          camera_info_topic:=/camera/camera_info target_frame:=field

    输出:
      /camera/detections
      /target/camera
      /camera/diagnostics
      /camera/detection_image
      /camera/detection_image/compressed

    用 Foxglove 查看标注帧:
      ros2 launch camera camera_debug.launch.py foxglove:=true
    """
    prefix = Path(get_package_prefix("camera")).resolve()
    ws_dir = next((root for root in (*prefix.parents, Path.cwd())
                   if (root / "cpp/configs/config.yaml").is_file()), Path.cwd())
    config = os.path.join(
        get_package_share_directory("camera"), "config", "camera_params.yaml")

    return LaunchDescription([
        DeclareLaunchArgument(
            "config_file",
            default_value=str(ws_dir / "cpp" / "configs" / "config.yaml"),
            description="cpp/configs/config.yaml 路径"),
        DeclareLaunchArgument(
            "project_root", default_value=str(ws_dir),
            description="cpp 配置里的项目根目录"),
        DeclareLaunchArgument(
            "camera_mode", default_value="test",
            description="test / hik / ros_image"),
        DeclareLaunchArgument(
            "infer_backend", default_value="opencv_dnn",
            description="opencv_dnn / tensorrt"),
        DeclareLaunchArgument(
            "process_rate", default_value="5.0",
            description="处理频率 Hz"),
        DeclareLaunchArgument(
            "image_topic", default_value="/camera/image_raw",
            description="ROS 图像话题（camera_mode=ros_image）"),
        DeclareLaunchArgument(
            "camera_info_topic", default_value="/camera/camera_info",
            description="CameraInfo 话题（camera_mode=ros_image）"),
        DeclareLaunchArgument(
            "target_frame", default_value="",
            description="默认 ROS 图像用 field，单应性地图用 camera_map"),
        DeclareLaunchArgument(
            "foxglove", default_value="false",
            description="是否同时启动 Foxglove WebSocket bridge"),
        DeclareLaunchArgument(
            "foxglove_port", default_value="8765",
            description="Foxglove WebSocket 端口"),
        DeclareLaunchArgument(
            "foxglove_address", default_value="127.0.0.1",
            description="Foxglove 监听地址；远程访问时设为 0.0.0.0"),
        Node(
            package="camera",
            executable="camera_ros_node",
            name="camera_ros_node",
            output="screen",
            parameters=[
                config,
                {
                    "config_file": LaunchConfiguration("config_file"),
                    "project_root": LaunchConfiguration("project_root"),
                    "camera_mode": LaunchConfiguration("camera_mode"),
                    "infer_backend": LaunchConfiguration("infer_backend"),
                    "process_rate": ParameterValue(
                        LaunchConfiguration("process_rate"), value_type=float),
                    "image_topic": LaunchConfiguration("image_topic"),
                    "camera_info_topic": LaunchConfiguration("camera_info_topic"),
                    "target_frame": ParameterValue(LaunchConfiguration("target_frame"), value_type=str),
                },
            ],
        ),
        Node(
            package="foxglove_bridge",
            executable="foxglove_bridge",
            name="foxglove_bridge",
            output="screen",
            condition=IfCondition(LaunchConfiguration("foxglove")),
            parameters=[{
                "port": ParameterValue(LaunchConfiguration("foxglove_port"), value_type=int),
                "address": LaunchConfiguration("foxglove_address"),
                "use_sim_time": False,
            }],
        ),
    ])
