#!/usr/bin/env bash
# 本机常用操作。每次调用都在自己的进程中加载 ROS 环境。
set -e
cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.."
export PATH=/usr/bin:$PATH

usage() {
    cat <<'EOF'
用法: radar.sh <命令> [选项]

命令:
  sim       启动无界面 Gazebo 仿真和雷达/相机流水线，默认只开 Foxglove
  check     检查仿真是否识别出 R3、R4 并完成跟踪和融合
  replay    回放历史雷达数据，默认只开 Foxglove
  hardware  启动真实 MID-70 雷达，默认只开 Foxglove
  rate      查看雷达话题频率
  target    查看最终主目标

sim/replay/hardware 选项（默认：Foxglove 开，RViz 和 Gazebo 窗口关）:
  --moving                     从东侧出生区进行轮驱路线仿真（仅 sim）
  --foxglove / --no-foxglove    打开或关闭 Foxglove bridge
  --rviz / --no-rviz            打开或关闭 RViz
  --gazebo / --no-gazebo        打开或关闭 Gazebo 窗口（仅 sim）
  --foxglove-port <端口>        Foxglove 端口，默认 8765
  --foxglove-address <地址>     监听地址，默认 127.0.0.1
EOF
}

mode="${1:-}"
case "$mode" in
    sim|check|replay) export ROS_DOMAIN_ID=87 ;;
    hardware|rate|target) export ROS_DOMAIN_ID=0 ;;
    -h|--help) usage; exit 0 ;;
    *) usage >&2; exit 2 ;;
esac
shift || true

if [[ ! -f build/verify/install/local_setup.bash ]]; then
    echo "请先编译：$PWD/scripts/verify.sh" >&2
    exit 1
fi
source /opt/ros/jazzy/setup.bash
if [[ $mode == hardware && -f install/local_setup.bash ]]; then
    source install/local_setup.bash
fi
source build/verify/install/local_setup.bash

use_foxglove=1
use_rviz=0
use_gazebo=0
foxglove_port=''
foxglove_address=''
field_targets='robots'

if [[ $mode == sim || $mode == replay || $mode == hardware ]]; then
    while [[ $# -gt 0 ]]; do
        case "$1" in
            --moving)
                if [[ $mode != sim ]]; then echo '--moving 仅用于 sim' >&2; exit 2; fi
                field_targets=moving
                ;;
            --foxglove) use_foxglove=1 ;;
            --no-foxglove) use_foxglove=0 ;;
            --rviz) use_rviz=1 ;;
            --no-rviz) use_rviz=0 ;;
            --gazebo|--gui)
                if [[ $mode != sim ]]; then
                    echo '--gazebo 只用于 sim 模式' >&2
                    exit 2
                fi
                use_gazebo=1
                ;;
            --no-gazebo|--no-gui)
                if [[ $mode != sim ]]; then
                    echo '--no-gazebo 只用于 sim 模式' >&2
                    exit 2
                fi
                use_gazebo=0
                ;;
            --foxglove-port)
                if [[ $# -lt 2 ]]; then
                    echo '--foxglove-port 需要一个端口' >&2
                    exit 2
                fi
                foxglove_port="$2"
                shift
                ;;
            --foxglove-address)
                if [[ $# -lt 2 ]]; then
                    echo '--foxglove-address 需要一个地址' >&2
                    exit 2
                fi
                foxglove_address="$2"
                shift
                ;;
            -h|--help) usage; exit 0 ;;
            *) echo "未知选项：$1" >&2; exit 2 ;;
        esac
        shift
    done
fi

if [[ $use_foxglove -eq 1 ]] && ! ros2 pkg prefix foxglove_bridge >/dev/null 2>&1; then
    echo '未找到 foxglove_bridge，已跳过 Foxglove（可安装 ros-jazzy-foxglove-bridge）。' >&2
    use_foxglove=0
fi

as_bool() {
    if [[ $1 -eq 1 ]]; then echo true; else echo false; fi
}

launch_args=("mode:=$mode" "rviz:=$(as_bool "$use_rviz")" "foxglove:=$(as_bool "$use_foxglove")")
if [[ $mode == sim ]]; then
    launch_args+=("gui:=$(as_bool "$use_gazebo")" "field_targets:=$field_targets")
fi
if [[ -n $foxglove_port ]]; then
    launch_args+=("foxglove_port:=$foxglove_port")
fi
if [[ -n $foxglove_address ]]; then
    launch_args+=("foxglove_address:=$foxglove_address")
fi

print_foxglove_hint() {
    if [[ $use_foxglove -eq 1 ]]; then
        local port="${foxglove_port:-8765}"
        local address="${foxglove_address:-127.0.0.1}"
        echo "Foxglove 已开启：ws://${address}:${port}，导入 docs/foxglove_pipeline_layout.json 看相机、雷达和融合结果。"
    fi
}

case "$mode" in
    sim)
        if [[ $use_gazebo -eq 1 ]]; then
            echo '正在启动 Gazebo 仿真和雷达/相机流水线。按 Ctrl+C 关闭。'
        else
            echo '正在启动无界面 Gazebo 仿真和雷达/相机流水线（加 --gazebo 打开 Gazebo 窗口，加 --rviz 打开 RViz）。按 Ctrl+C 关闭。'
        fi
        print_foxglove_hint
        exec ros2 launch launch/radar_system.launch.py "${launch_args[@]}"
        ;;
    check)
        echo '正在核对 R3、R4 的车号、位置和融合结果，请等待约 20 秒。'
        /usr/bin/python3 simulation/check_pipeline.py --duration 20
        echo '通过：相机识别出 R3、R4，雷达跟踪和双车融合均通过检查。'
        ;;
    replay)
        echo '正在播放约 20 秒的历史雷达数据。播放完后按 Ctrl+C 关闭。'
        print_foxglove_hint
        exec ros2 launch launch/radar_system.launch.py "${launch_args[@]}"
        ;;
    hardware)
        if ! ros2 pkg prefix livox_ros2_driver >/dev/null 2>&1; then
            echo '未找到 Livox 驱动，请先加载已安装驱动的工作空间。' >&2
            exit 1
        fi
        echo '正在启动 MID-70 驱动和雷达跟踪。按 Ctrl+C 关闭。'
        print_foxglove_hint
        exec ros2 launch launch/radar_system.launch.py "${launch_args[@]}"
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
