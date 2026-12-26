#!/usr/bin/env bash
set -eo pipefail
repo="${TASK11_REPO:?set TASK11_REPO}"
assets="${TASK11_ASSETS:?set TASK11_ASSETS}"
trt="$assets"/task04-tensorrt
fused="$assets"/task05-fusion
source /opt/ros/jazzy/setup.bash
source "$repo/install/setup.bash"
source "$repo/build/task02/install/local_setup.bash"
source "$repo/build/task04/install/local_setup.bash"
source "$trt/install/local_setup.bash"
source "$fused/install/local_setup.bash"
source "$assets/task06-arbiter/install/local_setup.bash"
source "$assets/task08/install-jazzy/local_setup.bash"
export LD_LIBRARY_PATH="$trt/tensorrt-10.13.3/usr/lib/x86_64-linux-gnu:/usr/local/cuda/lib64${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
export ROS_DOMAIN_ID="${TASK06_ROS_DOMAIN_ID:-116}"
export GZ_PARTITION="${TASK06_GZ_PARTITION:-bngu_task06}"
for package in fusion arbiter radar_interfaces; do
    ros2 pkg prefix "$package" | grep -F /task08/install-jazzy/
done
if [[ ${TASK11_CPP_PROFILE:-0} == 1 ]]; then
    export AMENT_PREFIX_PATH="${TASK11_OUTPUT_ROOT:?set TASK11_OUTPUT_ROOT}/timed-overlay:$AMENT_PREFIX_PATH"
fi
exec ros2 launch "$repo/launch/radar_system.launch.py" ros_domain_id:="$ROS_DOMAIN_ID" \
    gz_partition:="$GZ_PARTITION" camera_backend:=tensorrt \
    camera_config:="$trt/camera-config.yaml" "$@"
