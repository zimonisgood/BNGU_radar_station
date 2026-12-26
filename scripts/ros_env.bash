# 优先使用调用者已激活的工作空间，避免旧 install 覆盖新消息类型。
export PATH=/usr/bin:$PATH
if [[ -z ${ROS_DISTRO:-} ]]; then
    source /opt/ros/jazzy/setup.bash
fi
if ! ros2 pkg prefix radar_interfaces >/dev/null 2>&1 && [[ -f "$here/../install/local_setup.bash" ]]; then
    source "$here/../install/local_setup.bash"
fi
