import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    """Livox MID-70 驱动 + 点云预处理流水线 + RViz2。

    /livox/lidar
        -> roi_filter           (ROI 立方体裁剪)      -> /preprocess/roi
        -> invalid_removal      (去除 NaN/Inf 无效点) -> /preprocess/valid
        -> statistical_outlier  (统计离群点去除)       -> /preprocess/output
    """
    pkg_share = get_package_share_directory('preprocess')
    preprocess = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg_share, 'launch', 'preprocess.launch.py'))
    )

    # 1) 启动 Livox MID-70 驱动(xfer_format=0 -> /livox/lidar 发布 PointCloud2)
    livox_launch_dir = os.path.join(
        get_package_share_directory('livox_ros2_driver'), 'launch')
    livox_driver = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(livox_launch_dir, 'livox_lidar_launch.py')))

    # 雷达倒置:绕 X 轴翻转 180°,base_link 为转正后的坐标系
    flip_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='livox_flip_tf',
        arguments=[
            '--x', '0', '--y', '0', '--z', '0',
            '--roll', '3.14159', '--pitch', '0', '--yaw', '0',
            '--frame-id', 'base_link', '--child-frame-id', 'livox_frame',
        ],
    )

    return LaunchDescription([livox_driver, preprocess, flip_tf])
