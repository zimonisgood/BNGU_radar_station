"""Start the existing radar field and the Task03–06 simulation nodes together."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def configure(context):
    repo = Path(__file__).resolve().parents[1]

    def get(name):
        return LaunchConfiguration(name).perform(context)

    mode = get("mode")
    if mode == "hardware":
        return [IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(repo / "launch/radar_station.launch.py")))]
    if mode != "sim":
        raise ValueError("mode must be sim or hardware")

    domain = get("ros_domain_id")
    node_env = {"ROS_DOMAIN_ID": domain}
    fixture = get("fault_test_inputs") == "true"

    def remap(*topics):
        return [(topic, "/task06/raw" + topic) for topic in topics] if fixture else []

    tracking = repo / "src/tracking/config"
    arbiter = repo / "src/arbiter/config"
    camera = repo / "src/camera/config"
    fusion = repo / "src/fusion/config"
    cfg = get("camera_config") or str(repo / "cpp/configs/config.yaml")

    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(repo / "launch/simulation.launch.py")),
            launch_arguments={
                "field_scenario": "rmuc2026_field", "field_generate": "false",
                "field_targets": "false", "field_registration": "true",
                "field_camera": "false", "ros_domain_id": domain,
                "gz_partition": get("gz_partition"), "gui": get("gui"), "rviz": get("rviz"),
                "gazebo_workspace": get("gazebo_workspace"),
            }.items()),
        Node(package="segment", executable="euclidean_cluster_node", name="task03_cluster",
             parameters=[str(tracking / "tracker_cluster_sim_params.yaml")],
             additional_env=node_env, output="screen"),
        Node(package="tracking", executable="tracker_node",
             parameters=[str(tracking / "tracker_fusion_sim_params.yaml")],
             remappings=remap("/tracking/tracks", "/target/position"),
             additional_env=node_env, output="screen"),
        Node(package="camera", executable="camera_ros_node",
             parameters=[str(camera / "camera_sim_params.yaml"), {
                 "config_file": cfg, "project_root": str(repo), "use_sim_time": True,
                 "infer_backend": get("camera_backend"), "color_target_fallback": False,
                 "image_qos_reliability": get("camera_image_qos"),
             }], remappings=remap("/camera/detections", "/target/camera"),
             additional_env=node_env, output="screen"),
        Node(package="fusion", executable="fusion_node",
             parameters=[str(fusion / "fusion_sim_params.yaml")],
             additional_env=node_env, output="screen"),
        Node(package="arbiter", executable="target_arbiter_node",
             parameters=[str(arbiter / "arbiter_sim_params.yaml")],
             additional_env=node_env, output="screen"),
    ]


def generate_launch_description():
    defaults = {
        "mode": "sim",
        "ros_domain_id": "116",
        "gz_partition": "bngu_task06",
        "gazebo_workspace": "~/Documents/gazebo_ws",
        "gui": "false",
        "rviz": "false",
        "camera_backend": "opencv_dnn",
        "camera_config": "",
        "fault_test_inputs": "false",
    }
    return LaunchDescription([
        *(DeclareLaunchArgument(name, default_value=value) for name, value in defaults.items()),
        DeclareLaunchArgument(
            "camera_image_qos", default_value="best_effort",
            choices=["best_effort", "reliable"],
            description="Reliability of the simulation camera image subscriber",
        ),
        OpaqueFunction(function=configure),
    ])
