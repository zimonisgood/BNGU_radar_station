import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, NotEqualsSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    """逐帧 ICP -> 背景过滤 -> 欧式聚类的离线调试 launch。

    数据流:
      bag / 驱动
        -> roi_filter
        -> invalid_removal
        -> icp              (target = 静止背景 PCD)
        -> background_filter (prior = 同一个静止背景 PCD)
        -> euclidean_cluster (输入 /registration/foreground)

    为什么 ICP:
      雷达站位每次可能有轻微变化。每帧先用静止背景做 ICP，把当前帧
      对齐到背景先验的坐标系，再做背景过滤，避免背景整体错位。

    用法:
      ros2 launch launch/icp_cluster_debug.launch.py
      ros2 launch launch/icp_cluster_debug.launch.py rviz:=false
      ros2 launch launch/icp_cluster_debug.launch.py \
          bag_path:=data/bags/robot_moving \
          prior_pcd:=data/pcd/empty_scene_merged.pcd

    实时调试（先单独启动驱动，bag_path 置空）:
      ros2 launch launch/icp_cluster_debug.launch.py bag_path:=
    """
    ws_dir = Path(__file__).resolve().parent.parent
    default_prior = str(ws_dir / "data/pcd" / "empty_scene_merged.pcd")
    default_bag = str(ws_dir / "data/bags" / "robot_moving")

    preprocess_share = get_package_share_directory("preprocess")
    registration_share = get_package_share_directory("registration")
    segment_share = get_package_share_directory("segment")

    preprocess_config = os.path.join(
        preprocess_share, "config", "preprocess_params.yaml")
    registration_config = os.path.join(
        registration_share, "config", "registration_params.yaml")
    rviz_foreground_config = os.path.join(
        registration_share, "config", "rviz_foreground.rviz")
    rviz_clusters_config = os.path.join(
        segment_share, "config", "clusters.rviz")

    bag_path = LaunchConfiguration("bag_path")
    bag_rate = LaunchConfiguration("bag_rate")

    bag_play = ExecuteProcess(
        cmd=["ros2", "bag", "play", bag_path, "--rate", bag_rate],
        output="screen",
        condition=IfCondition(NotEqualsSubstitution(bag_path, "")),
    )

    # ---- 预处理 ----
    roi_node = Node(
        package="preprocess", executable="roi_node", name="roi_filter",
        output="screen", parameters=[preprocess_config],
    )
    invalid_node = Node(
        package="preprocess", executable="invalid_removal_node",
        name="invalid_removal",
        output="screen", parameters=[preprocess_config],
    )

    # ---- ICP：输入 /preprocess/valid，输出 /registration/icp ----
    icp_node = Node(
        package="registration", executable="icp_node", name="icp",
        output="screen",
        parameters=[
            registration_config,
            {
                "map_frame": "recording_map",
                "target_file": LaunchConfiguration("prior_pcd"),
                "fitness_threshold": ParameterValue(
                    LaunchConfiguration("icp_fitness_threshold"),
                    value_type=float),
            },
        ],
    )

    # ---- 背景过滤：输入 /registration/icp，输出 /registration/foreground ----
    background_node = Node(
        package="registration", executable="background_filter_node",
        name="background_filter",
        output="screen",
        parameters=[
            registration_config,
            {
                "map_frame": "recording_map",
                "prior_file": LaunchConfiguration("prior_pcd"),
                "voxel_size": ParameterValue(
                    LaunchConfiguration("background_voxel_size"),
                    value_type=float),
                "dilation": ParameterValue(
                    LaunchConfiguration("background_dilation"),
                    value_type=int),
                "publish_background": True,
            },
        ],
    )

    # ---- 聚类：输入 /registration/foreground ----
    cluster_node = Node(
        package="segment", executable="euclidean_cluster_node",
        name="euclidean_cluster",
        output="screen",
        parameters=[{
            "input_topic": "/registration/foreground",
            "output_topic": "/segment/clusters",
            "cluster_tolerance": ParameterValue(
                LaunchConfiguration("cluster_tolerance"), value_type=float),
            "min_cluster_size": ParameterValue(
                LaunchConfiguration("min_cluster_size"), value_type=int),
            "max_cluster_size": ParameterValue(
                LaunchConfiguration("max_cluster_size"), value_type=int),
            "log_cluster_centers": True,
        }],
    )

    # 雷达倒置：base_link -> livox_frame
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

    rviz_foreground = Node(
        package="rviz2", executable="rviz2", name="rviz2_foreground_debug",
        arguments=["-d", rviz_foreground_config, "-f", "recording_map"], output="screen",
        condition=IfCondition(LaunchConfiguration("rviz")),
    )
    rviz_clusters = Node(
        package="rviz2", executable="rviz2", name="rviz2_clusters_debug",
        arguments=["-d", rviz_clusters_config, "-f", "recording_map"], output="screen",
        condition=IfCondition(LaunchConfiguration("rviz")),
    )

    return LaunchDescription([
        DeclareLaunchArgument(
            "bag_path", default_value=default_bag,
            description="离线 bag；置空则等待外部驱动"),
        DeclareLaunchArgument(
            "bag_rate", default_value="1.0",
            description="bag 播放速率"),
        DeclareLaunchArgument(
            "prior_pcd", default_value=default_prior,
            description="静止背景 PCD，ICP target 和背景先验共用"),
        DeclareLaunchArgument(
            "rviz", default_value="true",
            description="是否启动 foreground/clusters 两个 RViz 窗口"),
        DeclareLaunchArgument(
            "icp_fitness_threshold", default_value="0.05",
            description="ICP fitness 阈值（平均平方距离）"),
        DeclareLaunchArgument(
            "background_voxel_size", default_value="0.1",
            description="背景占据栅格体素（米）"),
        DeclareLaunchArgument(
            "background_dilation", default_value="1",
            description="背景占据栅格膨胀格数"),
        DeclareLaunchArgument(
            "cluster_tolerance", default_value="0.4",
            description="欧式聚类距离阈值（米）"),
        DeclareLaunchArgument(
            "min_cluster_size", default_value="20",
            description="最小聚类点数"),
        DeclareLaunchArgument(
            "max_cluster_size", default_value="5000",
            description="最大聚类点数"),
        flip_tf,
        roi_node,
        invalid_node,
        icp_node,
        background_node,
        cluster_node,
        rviz_foreground,
        rviz_clusters,
        TimerAction(period=2.0, actions=[bag_play]),
    ])
