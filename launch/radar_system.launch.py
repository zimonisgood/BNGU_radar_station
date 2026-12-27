"""雷达站总入口。实机桌面地图没有场地外参，默认仅使用激光目标。"""
import os
from pathlib import Path

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
    OpaqueFunction, SetEnvironmentVariable, TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

ROOT = Path(__file__).resolve().parents[1]


def configure(context):
    def get(name):
        return LaunchConfiguration(name).perform(context)

    sim = get("mode") == "sim"
    replay = get("mode") == "replay"
    frame = {"sim": "field", "hardware": "desk_south", "replay": "recording_map"}[get("mode")]
    domain = get("ros_domain_id") or os.environ.get("ROS_DOMAIN_ID", "87" if sim else "0")
    actions = [SetEnvironmentVariable("ROS_DOMAIN_ID", domain)]
    if sim:
        entry = "simulation"
        args = {key: get(key) for key in ("gz_partition", "gui", "rviz", "gazebo_workspace",
                                          "field_targets", "start_gazebo")}
        args.update(field_scenario="rmuc2027_field", field_generate="false",
                    field_registration="true", field_camera="false", ros_domain_id=domain)
    else:
        entry = "radar_station"
        args = {"rviz_" + view: get("rviz") for view in ("clusters", "foreground")}
        args.update(map_frame=frame, start_driver="false" if replay else get("start_driver"),
                    device_time=get("device_time"),
                    rviz_roi="false", rviz_output="false", rviz_icp="false")
        if replay:
            args["map_pcd"] = str(ROOT / "data/pcd/empty_scene_merged.pcd")
            actions.append(TimerAction(period=2.0, actions=[ExecuteProcess(
                cmd=["ros2", "bag", "play", str(ROOT / "data/bags/robot_moving")],
                output="screen")]))
    actions.append(IncludeLaunchDescription(
        PythonLaunchDescriptionSource(str(ROOT / "launch" / f"{entry}.launch.py")),
        launch_arguments=args.items()))

    def config(package, filename):
        return str(ROOT / "src" / package / "config" / (filename + ".yaml"))

    def remap(*topics):
        if sim and get("fault_test_inputs") == "true":
            return [(topic, "/task06/raw" + topic) for topic in topics]
        return []

    tracker = "tracker_fusion_sim_params" if sim else "tracker_params"
    arbiter = "arbiter_sim_params" if sim else "arbiter_params"
    actions.extend([
        Node(package="tracking", executable="tracker_node", output="screen",
             parameters=[config("tracking", tracker), {"expected_frame": frame, "target_roi_enabled": sim or replay}],
             remappings=remap("/tracking/tracks", "/target/position")),
        Node(package="arbiter", executable="target_arbiter_node", output="screen",
             parameters=[config("arbiter", arbiter), {"expected_frame": frame}]),
    ])
    if sim:
        actions.extend([
            Node(package="camera", executable="camera_ros_node", output="screen",
                 parameters=[config("camera", "camera_sim_params"), {
                     "config_file": get("camera_config") or str(ROOT / "cpp/configs/config.yaml"),
                     "project_root": str(ROOT), "use_sim_time": True,
                     "terrain_mesh": str(ROOT / "simulation/scenarios/rmuc2027_field/meshes/field_collision.stl"),
                     # 双车位于中央高地，地面投影需使用台面高度。
                     "ground_plane_z": 0.248 if get("field_targets") == "robots" else 0.0,
                     "infer_backend": get("camera_backend"),
                     "color_target_fallback": get("color_target_fallback") == "true",
                 }], remappings=remap("/camera/detections", "/target/camera")),
            Node(package="fusion", executable="fusion_node", output="screen",
                 parameters=[config("fusion", "fusion_sim_params")]),
        ])
    if sim:
        actions.append(ExecuteProcess(
            cmd=["/usr/bin/python3", str(ROOT / "simulation/pipeline_view.py"),
                 "--ros-args", "-p", "use_sim_time:=true"], output="screen"))
    if get("foxglove") == "true":
        actions.append(Node(
            package="foxglove_bridge", executable="foxglove_bridge", name="foxglove_bridge",
            output="screen",
            parameters=[{
                "port": int(get("foxglove_port")),
                "address": get("foxglove_address"),
                "use_sim_time": sim,
            }]))
    return actions


def generate_launch_description():
    defaults = {
        "ros_domain_id": "", "gz_partition": "bngu_radar", "gazebo_workspace": "~/Documents/gazebo_ws",
        "field_targets": "robots", "camera_backend": "opencv_dnn", "camera_config": "",
        "foxglove_port": "8765", "foxglove_address": "127.0.0.1",
    }
    switches = {"start_driver": "true", "device_time": "true",
                "gui": "false", "rviz": "false", "start_gazebo": "true",
                "fault_test_inputs": "false", "color_target_fallback": "false",
                "foxglove": "true"}
    return LaunchDescription([
        DeclareLaunchArgument("mode", default_value="sim", choices=["sim", "hardware", "replay"]),
        *(DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()),
        *(DeclareLaunchArgument(k, default_value=v, choices=["true", "false"]) for k, v in switches.items()),
        OpaqueFunction(function=configure),
    ])
