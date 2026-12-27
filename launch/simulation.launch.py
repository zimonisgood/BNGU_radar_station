"""Independent P0 entry point for the Gazebo assembly and production inputs."""
import json
import math
import os
import subprocess
from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def configure(context):
    repo = Path(__file__).resolve().parents[1]
    get = lambda name: LaunchConfiguration(name).perform(context)
    field_scenario = get("field_scenario").strip()
    targets = get("field_targets").strip().lower()
    west = field_scenario and targets in ("robots", "moving", "west_empty")
    env = {
        "ROS_DOMAIN_ID": get("ros_domain_id"),
        "ASSEMBLY_ROS_DOMAIN_ID": get("ros_domain_id"),
        "ASSEMBLY_GZ_PARTITION": get("gz_partition"),
        "GZ_PARTITION": get("gz_partition"),
        "ASSEMBLY_RUNTIME": str(repo / "build/sim-p0/assembly" / get("ros_domain_id")),
    }
    bridge = Node(
        package="ros_gz_bridge", executable="parameter_bridge", additional_env=env,
        arguments=["/livox/lidar/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked",
                   "/station/camera/pinhole@sensor_msgs/msg/Image[gz.msgs.Image",
                   "/world/radar_station_assembly/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock"],
        remappings=[("/world/radar_station_assembly/clock", "/clock")], output="screen")
    adapter = ExecuteProcess(
        cmd=["/usr/bin/python3", str(repo/"simulation/pointcloud_adapter.py"),
             "--ros-args", "-p", "use_sim_time:=true"],
        additional_env=env, output="screen")
    preprocess_config = repo / "src/preprocess/config" / (
        "preprocess_sim_params.yaml" if field_scenario else "preprocess_params.yaml")
    roi_limits = {"y_min": -7.5, "y_max": 7.5} if west else {}
    roi, valid = [
        Node(package="preprocess", executable=exe, name=name, output="screen",
             parameters=[str(preprocess_config), {"use_sim_time": True,
                                                  **(roi_limits if name == "roi_filter" else {})}],
             additional_env=env)
        for exe, name in [("roi_node", "roi_filter"), ("invalid_removal_node", "invalid_removal")]
    ]
    nodes = [adapter, roi, valid]
    field_camera = get("field_camera") == "true"
    if not field_scenario:
        # Old assembly world: keep the lightweight input check only.
        nodes.append(Node(
            package="camera", executable="camera_ros_node", output="screen",
            cwd=str(repo / "cpp"),
            parameters=[{"config_file": str(repo / "cpp/configs/config.yaml"),
                         "camera_mode": "ros_image", "input_only": True,
                         "image_topic": "/camera/image_raw", "use_sim_time": True}],
            additional_env=env))
    elif field_camera:
        # Task 04: station_assembly/fusion.py republishes the distorted
        # Gazebo image as /camera/image_raw and its CameraInfo as
        # /camera/camera_info, then the node runs detection + ground projection.
        sim_camera_config = repo / "src/camera/config/camera_sim_params.yaml"
        nodes.append(Node(
            package="camera", executable="camera_ros_node", output="screen",
            cwd=str(repo / "cpp"),
            parameters=[str(sim_camera_config), {
                "config_file": str(repo / "cpp/configs/config.yaml"),
                "project_root": str(repo),
                "use_sim_time": True,
            }],
            additional_env=env))
    if get("rviz") == "true":
        nodes.append(Node(package="rviz2", executable="rviz2", output="screen",
                          arguments=["-d", str(repo/"simulation/p0.rviz"), "-f", "field" if field_scenario else "world"],
                          parameters=[{"use_sim_time": True}], additional_env=env))

    if field_scenario:
        scenario = (repo / "simulation/scenarios" / field_scenario).resolve()
        if not scenario.is_dir() or not (scenario / "layout.json").is_file():
            raise RuntimeError(f"Field scenario unavailable: {scenario}")
        script = Path(get("gazebo_workspace")).expanduser() / "start-radar-assembly.sh"
        if get("start_gazebo") == "true" and not os.access(script, os.X_OK):
            raise RuntimeError(f"Gazebo assembly launcher unavailable: {script}")
        gazebo_workspace = Path(get("gazebo_workspace")).expanduser().resolve()
        if get("start_gazebo") == "true" or get("field_generate") == "true":
            subprocess.run([str(script), "--generate"], env={**os.environ, **env}, check=True)
        if not west and get("field_generate") == "true":
            subprocess.run(
                ["/usr/bin/python3", str(scenario / "build_scene.py")],
                env={**os.environ, **env}, check=True)
        runtime = Path(env["ASSEMBLY_RUNTIME"])
        if west:
            if get("start_gazebo") == "true":
                generator = (scenario.parent /
                             scenario.name.replace("_field", "_radar_baseline") / "generate.py")
                if not generator.is_file():
                    raise RuntimeError(f"Field placement generator unavailable: {generator}")
                subprocess.run(["/usr/bin/python3", str(generator), str(runtime / "station.json"),
                                str(runtime), targets], check=True)
            world_name = "robots" if targets in ("robots", "moving") else "west"
        elif targets in ("single", "1"):
            world_name = "field_single_target"
        elif targets in ("camera", "color", "near"):
            world_name = "field_camera_target"
        elif targets in ("true", "two", "2"):
            world_name = "field_with_targets"
        elif targets in ("false", "none", "0"):
            world_name = "field_static"
        else:
            raise ValueError(f"Unknown field_targets: {targets}")
        world = (runtime if west else scenario / "worlds") / f"{world_name}.sdf"
        if get("start_gazebo") == "true" and not world.is_file():
            raise RuntimeError(f"Field world unavailable: {world}")

        resource_path = os.pathsep.join(filter(None, [
            str(gazebo_workspace / "models"),
            os.environ.get("GZ_SIM_RESOURCE_PATH", ""),
        ]))
        plugin_path = os.pathsep.join(filter(None, [
            str(gazebo_workspace / "build/mid70"),
            os.environ.get("GZ_SIM_SYSTEM_PLUGIN_PATH", ""),
        ]))
        gz_env = {**env,
                  "GZ_SIM_RESOURCE_PATH": resource_path,
                  "GZ_SIM_SYSTEM_PLUGIN_PATH": plugin_path}
        gz_cmd = ["gz", "sim", "-r", "-v", "3"]
        if get("gui") == "false":
            # Server-only rendering.  Do not add --headless-rendering here: on this
            # host the EGL/DRI2 path stalls before the sensors publish; the plain
            # server-only path matches the existing P0 headless baseline.
            gz_cmd += ["-s"]
        elif west:
            gz_cmd.extend(["--gui-config", str(repo / "simulation/field.config")])
        gz_cmd.append(str(world))
        gazebo = ExecuteProcess(cmd=gz_cmd, additional_env=gz_env, output="screen")
        fusion_cmd = (["/usr/bin/python3", str(gazebo_workspace / "station_assembly/fusion.py"),
                       str(runtime / "west.json")] if west else [str(script), "--fusion"])
        fusion = ExecuteProcess(cmd=fusion_cmd,
                                additional_env=env, output="screen")
        if get("field_registration") != "false":
            prefix = "west" if west else scenario.name
            map_pcd = Path(get("field_map")).expanduser().resolve() if get("field_map") \
                else (repo / f"simulation/maps/{prefix}.reference.pcd").resolve()
            map_manifest = Path(get("field_manifest")).expanduser().resolve() \
                if get("field_manifest") \
                else (repo / f"simulation/maps/{prefix}.manifest.json").resolve()
            if not map_pcd.is_file() or not map_manifest.is_file():
                raise RuntimeError(
                    f"Field registration map/manifest unavailable: {map_pcd}, {map_manifest}")
            manifest = json.loads(map_manifest.read_text())
            transform = manifest["transforms"]["T_field_from_lidar"]
            # The manifest stores field<-lidar; pass translation + RPY as the
            # fallback initial guess.  The node prefers the live TF when present.
            roll = math.atan2(transform[2][1], transform[2][2])
            pitch = math.asin(max(-1.0, min(1.0, -transform[2][0])))
            yaw = math.atan2(transform[1][0], transform[0][0])
            initial_pose = [transform[0][3], transform[1][3], transform[2][3],
                            roll, pitch, yaw]
            registration_sim = repo / "src/registration/config/registration_sim_params.yaml"
            segment_sim = repo / "src/segment/config/segment_sim_params.yaml"
            icp = Node(
                package="registration", executable="icp_node", name="icp",
                output="screen", additional_env=env,
                parameters=[str(registration_sim), {
                    "target_file": str(map_pcd),
                    **({"max_iterations": 6, "source_leaf_size": 0.2,
                        "max_correspondence_distance": 0.2} if west else {}),
                    "target_metadata": str(map_manifest),
                    "initial_pose": initial_pose,
                    "use_sim_time": True,
                }])
            background = Node(
                package="registration", executable="background_filter_node",
                name="background_filter", output="screen", additional_env=env,
                parameters=[str(registration_sim), {
                    "prior_file": str(map_pcd),
                    "prior_metadata": str(map_manifest),
                    "use_sim_time": True,
                }])
            statistical_outlier = Node(
                package="preprocess", executable="statistical_outlier_node",
                name="statistical_outlier", output="screen", additional_env=env,
                parameters=[str(preprocess_config), {"use_sim_time": True}])
            cluster = Node(
                package="segment", executable="euclidean_cluster_node",
                name="euclidean_cluster", output="screen", additional_env=env,
                parameters=[str(segment_sim), {"use_sim_time": True}])
            nodes = [icp, background, statistical_outlier, cluster, *nodes]
        processes = [gazebo, bridge, fusion] if get("start_gazebo") == "true" else []
        # west.json 已包含 world → field，不能再发布旧场地的变换。
        if not west:
            layout = json.loads((scenario / "layout.json").read_text())
            pose = layout["world_from_field"]["pose_world"].split()
            field_tf = Node(
                package="tf2_ros", executable="static_transform_publisher", output="screen",
                arguments=["--x", pose[0], "--y", pose[1], "--z", pose[2],
                           "--roll", pose[3], "--pitch", pose[4], "--yaw", pose[5],
                           "--frame-id", "world", "--child-frame-id", "field"],
                parameters=[{"use_sim_time": True}], additional_env=env)
            processes.append(field_tf)
        if targets == "moving" and get("start_gazebo") == "true":
            processes.append(ExecuteProcess(cmd=["/usr/bin/python3", str(repo / "simulation/wheel_route.py")],
                                            additional_env=gz_env, output="screen"))
        return [*processes, *nodes]

    if get("start_gazebo") == "true":
        script = Path(get("gazebo_workspace")).expanduser() / "start-radar-assembly.sh"
        if not os.access(script, os.X_OK):
            raise RuntimeError(f"Gazebo assembly launcher unavailable: {script}")
        commands = [("-r", "-v", "3"), ("--fusion",)]
        if get("gui") == "false":
            commands[0] += ("-s",)
        gazebo, fusion = [
            ExecuteProcess(cmd=[str(script), *args], additional_env=env, output="screen")
            for args in commands]
        # The assembly metadata must exist before the fusion node starts.
        # Generate synchronously so there is no timing dependency on Gazebo rendering.
        subprocess.run([str(script), "--generate"], env={**os.environ, **env}, check=True)
        nodes = [gazebo, bridge, fusion, *nodes]
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("gazebo_workspace", default_value="~/Documents/gazebo_ws"),
        DeclareLaunchArgument("ros_domain_id", default_value="59"),
        DeclareLaunchArgument("gz_partition", default_value="bngu_radar_p0"),
        DeclareLaunchArgument("start_gazebo", default_value="true"),
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument(
            "field_scenario", default_value="",
            description="Scenario name under simulation/scenarios; empty keeps the old assembly world"),
        DeclareLaunchArgument(
            "field_targets", default_value="false",
            description="robots=west R3/R4, west_empty=west map, false/none=static, single=one test target, true/two=two test targets, camera=near target"),
        DeclareLaunchArgument(
            "field_registration", default_value="true",
            description="Run ICP, background filter, SOR and clustering in the field branch"),
        DeclareLaunchArgument(
            "field_map", default_value="",
            description="Static map PCD; empty uses simulation/maps/<scenario>.reference.pcd (west scene uses west.reference.pcd)"),
        DeclareLaunchArgument(
            "field_manifest", default_value="",
            description="Static map manifest; empty uses simulation/maps/<scenario>.manifest.json (west scene uses west.manifest.json)"),
        DeclareLaunchArgument(
            "field_camera", default_value="false",
            description="Start the camera consumer node in the field branch (requires a rebuilt camera package)"),
        DeclareLaunchArgument(
            "field_generate", default_value="true",
            description="Rebuild the field mesh/world from scenario.yaml before launch"),
        OpaqueFunction(function=configure),
    ])
