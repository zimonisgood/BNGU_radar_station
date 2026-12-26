#!/usr/bin/env bash
# 本机常用操作。每次调用都在自己的进程中加载 ROS 环境。
set -e
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
export PATH=/usr/bin:$PATH

case "${1:-}" in
    sim|check|replay) export ROS_DOMAIN_ID=87 ;;
    hardware|rate|target) export ROS_DOMAIN_ID=0 ;;
    *) echo '用法：radar.sh sim（仿真）| check（检查仿真）| replay（回放）| hardware（实机）| rate（雷达频率）| target（目标位置）'; exit 2 ;;
esac

if [[ ! -f build/verify/install/local_setup.bash ]]; then
    echo "请先编译：$PWD/scripts/verify.sh" >&2
    exit 1
fi
source /opt/ros/jazzy/setup.bash
if [[ $1 == hardware && -f install/local_setup.bash ]]; then
    source install/local_setup.bash
fi
source build/verify/install/local_setup.bash

case "$1" in
    sim)
        echo '正在打开 Gazebo 场地和 RViz 雷达画面。按 Ctrl+C 关闭。'
        exec ros2 launch launch/radar_system.launch.py mode:=sim gui:=true rviz:=true
        ;;
    check)
        echo '正在核对 R3、R4 的车号、位置和融合结果，请等待约 20 秒。'
        /usr/bin/python3 simulation/check_pipeline.py --duration 20
        echo '通过：相机识别出 R3、R4，雷达跟踪和双车融合均通过检查。'
        ;;
    replay)
        echo '正在播放约 20 秒的历史雷达数据。播放完后按 Ctrl+C 关闭。'
        exec ros2 launch launch/radar_system.launch.py mode:=replay rviz:=true
        ;;
    hardware)
        if ! ros2 pkg prefix livox_ros2_driver >/dev/null 2>&1; then
            echo '未找到 Livox 驱动，请先加载已安装驱动的工作空间。' >&2
            exit 1
        fi
        echo '正在启动 MID-70 驱动和雷达跟踪。按 Ctrl+C 关闭。'
        exec ros2 launch launch/radar_system.launch.py mode:=hardware rviz:=true
        ;;
    rate)
        echo '等待雷达数据。正常约为每秒 10 帧，按 Ctrl+C 停止测速。'
        exec ros2 topic hz /livox/lidar
        ;;
    target)
        echo '请让机器人在雷达前移动。每条消息中 valid 为 true 时，查看 track_id 和 pose.pose.position。按 Ctrl+C 停止查看。'
        exec ros2 topic echo /target/selected --no-arr
        ;;
esac
